/*
 * Copyright (c) 2013-2015 TRUSTONIC LIMITED
 * All Rights Reserved.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include <linux/platform_device.h>
#include <linux/mod_devicetable.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/cdev.h>
#include <linux/debugfs.h>

#include "public/mc_user.h"
#include "public/mc_admin.h"	/* MC_ADMIN_DEVNODE */

#include "main.h"
#include "fastcall.h"
#include "mmu.h"
#include "scheduler.h"
#include "logging.h"
#include "admin.h"
#include "user.h"
#include "mcp.h"
#include "client.h"

#include "build_tag.h"

struct mc_device_ctx g_ctx;

static struct main_ctx {
	/* TEE start mutex */
	struct mutex start_mutex;
	/* TEE start return code */
	int start_ret;

	/* Devices */
	dev_t device;
	struct class *class;
	/* Admin device */
	struct cdev admin_cdev;
	/* User device */
	dev_t user_dev;
	struct cdev user_cdev;
	/* Debug counters */
	struct mutex struct_counters_buf_mutex;
	char struct_counters_buf[256];
	int struct_counters_buf_len;
} main_ctx;

static int mobicore_start(void);

int kasnprintf(struct kasnprintf_buf *buf, const char *fmt, ...)
{
	va_list args;
	int max_size = buf->size - buf->off;
	int i;

	va_start(args, fmt);
	i = vsnprintf(buf->buf + buf->off, max_size, fmt, args);
	if (i >= max_size) {
		int new_size = PAGE_ALIGN(buf->size + i + 1);
		char *new_buf = krealloc(buf->buf, new_size, buf->gfp);

		if (!new_buf) {
			i = -ENOMEM;
		} else {
			buf->buf = new_buf;
			buf->size = new_size;
			max_size = buf->size - buf->off;
			i = vsnprintf(buf->buf + buf->off, max_size, fmt, args);
		}
	}

	if (i > 0)
		buf->off += i;

	va_end(args);
	return i;
}

static inline void kasnprintf_buf_reset(struct kasnprintf_buf *buf)
{
	kfree(buf->buf);
	buf->buf = NULL;
	buf->size = 0;
	buf->off = 0;
}

ssize_t debug_generic_read(struct file *file, char __user *user_buf,
							size_t count, loff_t *ppos,
							int (*function)(struct kasnprintf_buf *buf))
{
	struct kasnprintf_buf *buf = file->private_data;
	int ret = 0;

	mutex_lock(&buf->mutex);
	/* Add/update buffer */
	if (!*ppos) {
		kasnprintf_buf_reset(buf);
		ret = function(buf);
	    if (ret < 0) {
			kasnprintf_buf_reset(buf);
			goto end;
		}
	}

	ret = simple_read_from_buffer(user_buf, count, ppos, buf->buf,
									buf->off);
	
	end:
		mutex_unlock(&buf->mutex);
		return ret;
}

int debug_generic_open(struct inode *inode, struct file *file)
{
	struct kasnprintf_buf *buf;

	file->private_data = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!file->private_data)
		return -ENOMEM;

	buf = file->private_data;
	mutex_init(&buf->mutex);
	buf->gfp = GFP_KERNEL;
	return 0;
}

int debug_generic_release(struct inode *inode, struct file *file)
{
	struct kasnprintf_buf *buf = file->private_data;

	if (!buf)
		return 0;

	kasnprintf_buf_reset(buf);
	kfree(buf);
	return 0;
}

static ssize_t debug_structs_read(struct file *file, char __user *user_buf,
				  size_t count, loff_t *ppos)
{
	return debug_generic_read(file, user_buf, count, ppos,
				  clients_debug_structs);
}

static const struct file_operations mc_debug_structs_ops = {
	.read = debug_structs_read,
	.llseek = default_llseek,
	.open = debug_generic_open,
	.release = debug_generic_release,
};

static ssize_t debug_struct_counters_read(struct file *file,
					  char __user *user_buf,
					  size_t count, loff_t *ppos)
{
	if (!*ppos) {
		int ret;

		mutex_lock(&main_ctx.struct_counters_buf_mutex);
		ret = snprintf(main_ctx.struct_counters_buf,
			       sizeof(main_ctx.struct_counters_buf),
			       "clients:  %d\n"
			       "cbufs:    %d\n"
			       "sessions: %d\n"
			       "wsms:     %d\n"
			       "mmus:     %d\n"
			       "maps:     %d\n",
			       atomic_read(&g_ctx.c_clients),
			       atomic_read(&g_ctx.c_cbufs),
			       atomic_read(&g_ctx.c_sessions),
			       atomic_read(&g_ctx.c_wsms),
			       atomic_read(&g_ctx.c_mmus),
			       atomic_read(&g_ctx.c_maps));
		mutex_unlock(&main_ctx.struct_counters_buf_mutex);
		if (ret > 0)
			main_ctx.struct_counters_buf_len = ret;
	}

	return simple_read_from_buffer(user_buf, count, ppos,
				       main_ctx.struct_counters_buf,
				       main_ctx.struct_counters_buf_len);
}

static const struct file_operations mc_debug_struct_counters_ops = {
	.read = debug_struct_counters_read,
	.llseek = default_llseek,
};

static inline int device_user_init(void)
{
	struct device *dev;
	int ret = 0;

	main_ctx.user_dev = MKDEV(MAJOR(main_ctx.device), 1);
	/* Create the user node */
	mc_user_init(&main_ctx.user_cdev);
	ret = cdev_add(&main_ctx.user_cdev, main_ctx.user_dev, 1);
	if (ret) {
		mc_dev_err("user cdev_add failed\n");
		return ret;
	}

	main_ctx.user_cdev.owner = THIS_MODULE;
	dev = device_create(main_ctx.class, NULL, main_ctx.user_dev, NULL,
			    MC_USER_DEVNODE);
	if (IS_ERR(dev)) {
		cdev_del(&main_ctx.user_cdev);
		mc_dev_err("user device_create failed\n");
		return PTR_ERR(dev);
	}

	/* Create debugfs structs entry */
	debugfs_create_file("structs", 0400, g_ctx.debug_dir, NULL,
			    &mc_debug_structs_ops);

	return 0;
}

static inline void device_user_exit(void)
{
	device_destroy(main_ctx.class, main_ctx.user_dev);
	cdev_del(&main_ctx.user_cdev);
}

static int mobicore_start(void)
{
	struct mc_version_info version_info;
	bool dynamic_lpae = false;
	int ret;

	mutex_lock(&main_ctx.start_mutex);
	if (TEE_START_NOT_TRIGGERED != main_ctx.start_ret)
		goto got_ret;

	ret = mc_logging_start();
	if (ret) {
		mc_dev_err("Log start failed\n");
		goto err_log;
	}

	ret = mcp_start();
	if (ret) {
		mc_dev_err("TEE start failed\n");
		goto err_mcp;
	}

	ret = mc_scheduler_start();
	if (ret) {
		mc_dev_err("Scheduler start failed\n");
		goto err_sched;
	}

	/* Must be called before creating the user device node to avoid race */
	ret = mcp_get_version(&version_info);
	if (ret)
		goto err_mcp_cmd;

	/* CMP version is meaningless in this case and is thus not printed */
	mc_dev_info("\n"
		    "    product_id        = %s\n"
		    "    version_mci       = 0x%08x\n"
		    "    version_so        = 0x%08x\n"
		    "    version_mclf      = 0x%08x\n"
		    "    version_container = 0x%08x\n"
		    "    version_mc_config = 0x%08x\n"
		    "    version_tl_api    = 0x%08x\n"
		    "    version_dr_api    = 0x%08x\n"
		    "    version_nwd       = 0x%08x\n",
		    version_info.product_id,
		    version_info.version_mci,
		    version_info.version_so,
		    version_info.version_mclf,
		    version_info.version_container,
		    version_info.version_mc_config,
		    version_info.version_tl_api,
		    version_info.version_dr_api,
		    version_info.version_nwd);

	if (MC_VERSION_MAJOR(version_info.version_mci) > 1) {
		mc_dev_err("MCI too recent for this driver\n");
		ret = -EINVAL;
		goto err_mcp_cmd;
	}

	if ((MC_VERSION_MAJOR(version_info.version_mci) == 0) &&
	    (MC_VERSION_MINOR(version_info.version_mci) < 6)) {
		mc_dev_err("MCI too old for this driver\n");
		ret = -EINVAL;
		goto err_mcp_cmd;
	}

	/* Determine which features are supported */
	switch (version_info.version_mci) {
	case MC_VERSION(1, 4):	/* 310 */
		dynamic_lpae = true;
		fallthrough;
	case MC_VERSION(1, 3):
		g_ctx.f_time = true;
		fallthrough;
	case MC_VERSION(1, 2):
		g_ctx.f_client_login = true;
		fallthrough;
	case MC_VERSION(1, 1):
		g_ctx.f_multimap = true;
		fallthrough;
	case MC_VERSION(1, 0):	/* 302 */
		g_ctx.f_mem_ext = true;
		g_ctx.f_ta_auth = true;
		fallthrough;
	case MC_VERSION(0, 7):
		g_ctx.f_timeout = true;
		fallthrough;
	case MC_VERSION(0, 6):	/* 301 */
		break;
	}

	if (!dynamic_lpae)
		g_ctx.f_lpae = true;
	mc_dev_info("SWd uses %sLPAE MMU table format\n",
		    g_ctx.f_lpae ? "" : "non-");

	ret = device_user_init();
	if (ret)
		goto err_mcp_cmd;

	main_ctx.start_ret = 0;
	goto got_ret;

err_mcp_cmd:
	mc_scheduler_stop();
err_sched:
	mcp_stop();
err_mcp:
	mc_logging_stop();
err_log:
	main_ctx.start_ret = ret;
got_ret:
	mutex_unlock(&main_ctx.start_mutex);
	return main_ctx.start_ret;
}

static ssize_t debug_sessions_read(struct file *file, char __user *user_buf,
				   size_t count, loff_t *ppos)
{
	return debug_generic_read(file, user_buf, count, ppos,
				  mcp_debug_sessions);
}

static const struct file_operations mc_debug_sessions_ops = {
	.read = debug_sessions_read,
	.llseek = default_llseek,
	.open = debug_generic_open,
	.release = debug_generic_release,
};

static ssize_t debug_mcpcmds_read(struct file *file, char __user *user_buf,
				  size_t count, loff_t *ppos)
{
	return debug_generic_read(file, user_buf, count, ppos,
				  mcp_debug_mcpcmds);
}

static const struct file_operations mc_debug_mcpcmds_ops = {
	.read = debug_mcpcmds_read,
	.llseek = default_llseek,
	.open = debug_generic_open,
	.release = debug_generic_release,
};

static inline int device_admin_init(void)
{
	struct device *dev;
	int ret = 0;

	ret = alloc_chrdev_region(&main_ctx.device, 0, 2, "trustonic_tee");
	if (ret) {
		mc_dev_err("alloc_chrdev_region failed\n");
		return ret;
	}

	main_ctx.class = class_create("trustonic_tee");
	if (IS_ERR(main_ctx.class)) {
		mc_dev_err("class_create failed\n");
		ret = PTR_ERR(main_ctx.class);
		goto err_class;
	}

	/* Create the ADMIN node */
	ret = mc_admin_init(&main_ctx.admin_cdev, mobicore_start);
	if (ret)
		goto err_init;

	ret = cdev_add(&main_ctx.admin_cdev, main_ctx.device, 1);
	if (ret) {
		mc_dev_err("admin cdev_add failed\n");
		goto err_cdev;
	}

	main_ctx.admin_cdev.owner = THIS_MODULE;
	dev = device_create(main_ctx.class, NULL, main_ctx.device, NULL,
			    MC_ADMIN_DEVNODE);
	if (IS_ERR(dev)) {
		mc_dev_err("admin device_create failed\n");
		ret = PTR_ERR(dev);
		goto err_device;
	}

	/* Create debugfs sessions and MCP commands entries */
	debugfs_create_file("sessions", 0400, g_ctx.debug_dir, NULL,
			    &mc_debug_sessions_ops);
	debugfs_create_file("last_mcp_commands", 0400, g_ctx.debug_dir, NULL,
			    &mc_debug_mcpcmds_ops);
	return 0;

err_device:
	cdev_del(&main_ctx.admin_cdev);
err_cdev:
err_init:
	class_destroy(main_ctx.class);
err_class:
	unregister_chrdev_region(main_ctx.device, 2);
	return ret;
}

static inline void device_admin_exit(void)
{
	device_destroy(main_ctx.class, main_ctx.device);
	cdev_del(&main_ctx.admin_cdev);
	class_destroy(main_ctx.class);
	unregister_chrdev_region(main_ctx.device, 2);
}

/*
 * The secure world keeps using the memory that it gets here, and it takes the
 * INIT call only once after a boot.  So there is no way back: no remove(), and
 * no module exit.
 */
static int mobicore_probe(struct platform_device *pdev)
{
	int err;

	g_ctx.mcd = &pdev->dev;
	g_ctx.irq = platform_get_irq(pdev, 0);
	if (g_ctx.irq < 0)
		return g_ctx.irq;

	mc_dev_info("MobiCore %s\n", MOBICORE_COMPONENT_BUILD_TAG);

	/* Make sure we can create debugfs entries */
	g_ctx.debug_dir = debugfs_create_dir("trustonic_tee", NULL);

	main_ctx.start_ret = TEE_START_NOT_TRIGGERED;
	mutex_init(&main_ctx.start_mutex);
	mutex_init(&main_ctx.struct_counters_buf_mutex);
	/* Create debugfs info entry */
	debugfs_create_file("structs_counters", 0400, g_ctx.debug_dir, NULL,
			    &mc_debug_struct_counters_ops);

	/* Initialize common API layer */
	client_init();

	/* Initialize plenty of nice features */
	err = mc_fastcall_init();
	if (err) {
		mc_dev_err("Fastcall support init failed!\n");
		goto fail_fastcall_init;
	}

	err = mcp_init();
	if (err) {
		mc_dev_err("MCP init failed!\n");
		goto fail_mcp_init;
	}

	err = mc_logging_init();
	if (err) {
		mc_dev_err("Log init failed!\n");
		goto fail_log_init;
	}

	mc_scheduler_init();

	/*
	 * Create admin dev so that daemon can already communicate with
	 * the driver
	 */
	err = device_admin_init();
	if (err)
		goto fail_admin_init;

	err = mobicore_start();
	if (err)
		goto fail_start;

	return 0;

fail_start:
	device_admin_exit();
fail_admin_init:
	mc_logging_exit();
fail_log_init:
	mcp_exit();
fail_mcp_init:
	mc_fastcall_exit();
fail_fastcall_init:
	debugfs_remove_recursive(g_ctx.debug_dir);
	return err;
}

static const struct of_device_id of_match_table[] = {
	{ .compatible = "samsung,exynos-tee" },
	{ }
};
MODULE_DEVICE_TABLE(of, of_match_table);

static struct platform_driver mc_plat_driver = {
	.probe = mobicore_probe,
	.driver = {
		.name = "mcd",
		.of_match_table = of_match_table,
		.suppress_bind_attrs = true,
		/* the start waits up to 10 s for an answer, do not hold up the boot */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	}
};
builtin_platform_driver(mc_plat_driver);

MODULE_AUTHOR("Trustonic Limited");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MobiCore driver");
