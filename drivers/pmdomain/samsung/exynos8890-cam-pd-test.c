// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: test hook for the four camera power domains (CAM1, CAM0, ISP1,
 * ISP0). For bringing the domains up before a camera driver exists; to be
 * removed with its device tree node once the camera works.
 *
 * /sys/kernel/debug/exynos8890-cam-pd/ (root only):
 *
 *   summary                  the PMU registers of each domain, what this
 *                            hook holds, and the devices of the camera blocks
 *   cam1, cam0, isp1, isp0   write "on": take a runtime PM reference on the
 *                            domain (genpd switches it and its parents on);
 *                            write "off": drop it again (genpd switches the
 *                            domain off if nothing else uses it);
 *                            read: what the hook holds
 *
 * The hook writes no register. Whether a domain is switched at all is decided
 * by exynos_pm_domains.<domain>_keep and clk_exynos8890.<domain>_hold.
 */

#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>

/* Registers of one domain in the PMU, relative to CONFIGURATION */
#define PD_STATUS	0x4
#define PD_OPTION	0x8

struct cam_pd_test;

struct cam_pd_test_domain {
	struct cam_pd_test *test;
	const char *name;
	/* CONFIGURATION register in the PMU: read only here */
	phys_addr_t pmu;
	void __iomem *reg;
	/* The virtual device genpd gives a consumer of several domains */
	struct device *virt;
	bool held;
};

struct cam_pd_test {
	struct device *dev;
	struct mutex lock;
	struct dentry *dir;
	struct cam_pd_test_domain dom[4];
};

static const struct {
	const char *name;
	phys_addr_t pmu;
} cam_pd_test_domains[] = {
	{ "cam1", 0x105c40a0 },
	{ "cam0", 0x105c4020 },
	{ "isp1", 0x105c4160 },
	{ "isp0", 0x105c4140 },
};

/* The devices inside the camera domains, for the summary */
static const char * const cam_pd_test_devices[] = {
	"145d0000.clock-controller",	/* CMU_CAM1 */
	"141f0000.clock-controller",	/* CMU_CAM1_LOCAL */
	"144d0000.clock-controller",	/* CMU_CAM0 */
	"140f0000.clock-controller",	/* CMU_CAM0_LOCAL */
	"147d0000.clock-controller",	/* CMU_ISP1 */
	"142f0000.clock-controller",	/* CMU_ISP1_LOCAL */
	"146d0000.clock-controller",	/* CMU_ISP0 */
	"14290000.clock-controller",	/* CMU_ISP0_LOCAL */
	"141b0000.sysmmu",		/* CAM1: scaler */
	"141c0000.sysmmu",		/* CAM1: VRA */
	"141d0000.sysmmu",		/* CAM1: ISP processor */
	"141e0000.sysmmu",		/* CAM1: IS_B */
	"140e0000.sysmmu",		/* CAM0: IS_A */
	"14280000.sysmmu",		/* ISP0: IS_C */
};

static const char *cam_pd_test_rpm(struct device *dev)
{
	if (!pm_runtime_enabled(dev))
		return "runtime PM off";
	if (pm_runtime_active(dev))
		return "active";
	if (pm_runtime_status_suspended(dev))
		return "suspended";

	return "in transition";
}

/* Attach on first use: a domain marked untouched refuses */
static int cam_pd_test_attach(struct cam_pd_test_domain *dom)
{
	struct device *virt;

	if (dom->virt)
		return 0;

	virt = dev_pm_domain_attach_by_name(dom->test->dev, dom->name);
	if (virt == ERR_PTR(-EPROBE_DEFER))
		return -EBUSY;	/* nothing user space knows by name */
	if (IS_ERR(virt))
		return PTR_ERR(virt);
	if (!virt)
		return -ENODEV;

	dom->virt = virt;

	return 0;
}

static int cam_pd_test_summary_show(struct seq_file *s, void *unused)
{
	struct cam_pd_test *test = s->private;
	unsigned int i;

	mutex_lock(&test->lock);
	for (i = 0; i < ARRAY_SIZE(test->dom); i++) {
		struct cam_pd_test_domain *dom = &test->dom[i];

		seq_printf(s, "%s: CONFIGURATION %#x STATUS %#x OPTION %#x, hook: %s%s%s\n",
			   dom->name, readl(dom->reg),
			   readl(dom->reg + PD_STATUS),
			   readl(dom->reg + PD_OPTION),
			   dom->virt ? "attached, " : "not attached",
			   dom->virt ? cam_pd_test_rpm(dom->virt) : "",
			   dom->held ? ", holds the domain on" : "");
	}
	mutex_unlock(&test->lock);

	for (i = 0; i < ARRAY_SIZE(cam_pd_test_devices); i++) {
		struct device *dev;

		dev = bus_find_device_by_name(&platform_bus_type, NULL,
					      cam_pd_test_devices[i]);
		if (!dev) {
			seq_printf(s, "%s: no such device\n",
				   cam_pd_test_devices[i]);
			continue;
		}

		seq_printf(s, "%s: %s%s, %s\n", cam_pd_test_devices[i],
			   dev->driver ? "bound to " : "no driver bound (waiting)",
			   dev->driver ? dev->driver->name : "",
			   cam_pd_test_rpm(dev));
		put_device(dev);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(cam_pd_test_summary);

static int cam_pd_test_domain_show(struct seq_file *s, void *unused)
{
	struct cam_pd_test_domain *dom = s->private;

	mutex_lock(&dom->test->lock);
	seq_printf(s, "%s: STATUS %#x, hook: %s%s%s\n", dom->name,
		   readl(dom->reg + PD_STATUS),
		   dom->virt ? "attached, " : "not attached",
		   dom->virt ? cam_pd_test_rpm(dom->virt) : "",
		   dom->held ? ", holds the domain on" : "");
	mutex_unlock(&dom->test->lock);

	return 0;
}

static int cam_pd_test_domain_open(struct inode *inode, struct file *file)
{
	return single_open(file, cam_pd_test_domain_show, inode->i_private);
}

static ssize_t cam_pd_test_domain_write(struct file *file,
					const char __user *ubuf, size_t count,
					loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct cam_pd_test_domain *dom = s->private;
	struct device *dev = dom->test->dev;
	char buf[8] = {};
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;

	mutex_lock(&dom->test->lock);
	if (sysfs_streq(buf, "on")) {
		ret = cam_pd_test_attach(dom);
		if (ret) {
			dev_info(dev, "%s: on: not attached (%d)%s\n",
				 dom->name, ret, ret == -EBUSY ?
				 ": the domain is marked untouched" : "");
		} else if (dom->held) {
			ret = 0;
		} else {
			dev_info(dev, "%s: on: taking a reference\n",
				 dom->name);
			ret = pm_runtime_resume_and_get(dom->virt);
			dom->held = !ret;
			dev_info(dev, "%s: on: done (%d), STATUS %#x\n",
				 dom->name, ret, readl(dom->reg + PD_STATUS));
		}
	} else if (sysfs_streq(buf, "off")) {
		if (dom->held) {
			dev_info(dev, "%s: off: dropping the reference\n",
				 dom->name);
			ret = pm_runtime_put_sync(dom->virt);
			dom->held = false;
			dev_info(dev, "%s: off: done (%d), STATUS %#x\n",
				 dom->name, ret, readl(dom->reg + PD_STATUS));
			/* 1: was not the last user; errors: the domain stayed on */
			ret = 0;
		} else {
			ret = 0;
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&dom->test->lock);

	return ret ? ret : count;
}

static const struct file_operations cam_pd_test_domain_fops = {
	.owner = THIS_MODULE,
	.open = cam_pd_test_domain_open,
	.read = seq_read,
	.write = cam_pd_test_domain_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int cam_pd_test_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cam_pd_test *test;
	unsigned int i;

	test = devm_kzalloc(dev, sizeof(*test), GFP_KERNEL);
	if (!test)
		return -ENOMEM;

	test->dev = dev;
	mutex_init(&test->lock);
	for (i = 0; i < ARRAY_SIZE(test->dom); i++) {
		struct cam_pd_test_domain *dom = &test->dom[i];

		dom->test = test;
		dom->name = cam_pd_test_domains[i].name;
		dom->pmu = cam_pd_test_domains[i].pmu;
		dom->reg = devm_ioremap(dev, dom->pmu, 0x20);
		if (!dom->reg)
			return -ENOMEM;
	}

	platform_set_drvdata(pdev, test);

	test->dir = debugfs_create_dir("exynos8890-cam-pd", NULL);
	debugfs_create_file("summary", 0400, test->dir, test,
			    &cam_pd_test_summary_fops);
	for (i = 0; i < ARRAY_SIZE(test->dom); i++)
		debugfs_create_file(test->dom[i].name, 0600, test->dir,
				    &test->dom[i], &cam_pd_test_domain_fops);

	dev_info(dev, "camera power domain test hook in debugfs (exynos8890-cam-pd)\n");

	return 0;
}

static void cam_pd_test_remove(struct platform_device *pdev)
{
	struct cam_pd_test *test = platform_get_drvdata(pdev);
	unsigned int i;

	debugfs_remove_recursive(test->dir);

	for (i = 0; i < ARRAY_SIZE(test->dom); i++) {
		struct cam_pd_test_domain *dom = &test->dom[i];

		if (!dom->virt)
			continue;
		if (dom->held)
			pm_runtime_put_sync(dom->virt);
		dev_pm_domain_detach(dom->virt, false);
	}
}

static const struct of_device_id cam_pd_test_of_match[] = {
	{ .compatible = "hero2,exynos8890-cam-pd-test" },
	{ }
};
MODULE_DEVICE_TABLE(of, cam_pd_test_of_match);

static struct platform_driver cam_pd_test_driver = {
	.probe = cam_pd_test_probe,
	.remove = cam_pd_test_remove,
	.driver = {
		.name = "exynos8890-cam-pd-test",
		.of_match_table = cam_pd_test_of_match,
	},
};
module_platform_driver(cam_pd_test_driver);

MODULE_DESCRIPTION("Exynos 8890 camera power domains: debugfs test hook");
MODULE_LICENSE("GPL");
