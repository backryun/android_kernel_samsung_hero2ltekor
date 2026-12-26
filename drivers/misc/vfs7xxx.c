// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics (Validity) "Viper2" fingerprint sensor of the Galaxy S7 edge
 *
 * The sensor hangs on an SPI bus that belongs to the secure world: a trustlet
 * and a secure driver of Samsung set up the pins, the controller and its DMA,
 * and talk to the sensor.  They have no access to the clock controller.  What
 * is left for Linux is the supply, the reset line, the interrupt and the
 * clocks.  Samsung's HAL asks for them through /dev/vfsspi.
 *
 * This driver must never touch the registers of the SPI controller or of the
 * pin bank with the bus: from the first use on they answer only to the secure
 * world, and an access from here ends in an external abort.
 *
 * The interface is that of Samsung's drivers/fingerprint/vfs7xxx.c and
 * fingerprint_sysfs.c (SM-G935 3.18 kernel).
 *
 * Copyright (C) 2011-2013 Validity Sensors, Inc.
 * Copyright (C) 2013 Samsung Electronics. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/rcupdate.h>
#include <linux/sched/signal.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/units.h>
#include <linux/workqueue.h>

/* The sizes in the numbers are Samsung's, not those of the arguments */
#define VFS_IOC_RESET		_IO('k', 2)
#define VFS_IOC_SPI_CLK_ON	_IOW('k', 3, unsigned int)	/* u16 */
#define VFS_IOC_DRDY_SIGNAL	_IOW('k', 5, unsigned int)	/* struct */
#define VFS_IOC_DRDY_INT	_IOW('k', 8, unsigned int)	/* u16 */
#define VFS_IOC_SUSPEND		_IO('k', 9)
#define VFS_IOC_POWER_ON	_IO('k', 13)
#define VFS_IOC_POWER_OFF	_IO('k', 14)
#define VFS_IOC_SPI_CLK_OFF	_IO('k', 15)
#define VFS_IOC_ORIENT		_IOR('k', 18, unsigned int)
#define VFS_IOC_CPU_SPEEDUP	_IOW('k', 19, unsigned int)
#define VFS_IOC_SENSOR_TYPE	_IOW('k', 20, unsigned int)
#define VFS_IOC_LOCKSCREEN	_IOW('k', 22, unsigned int)
#define VFS_IOC_POWER_CONTROL	_IOW('k', 23, unsigned int)

struct vfs_drdy_signal {
	int pid;
	int signal;
};

/* Values of type_check, the HAL writes and reads them */
#define VFS_TYPE_UNKNOWN	(-1)
#define VFS_TYPE_MAX		4

/* The controller divides by two: 13 MHz on the bus, the only rate in use */
#define VFS_SCLK_RATE		(26 * HZ_PER_MHZ)

/* What the secure world may still need after the HAL has died */
#define VFS_CLK_OFF_DELAY	(2 * HZ)

enum { VFS_CLK_PINS, VFS_CLK_BUS, VFS_CLK_SPI, VFS_NUM_CLKS };

struct vfs7xxx {
	struct device *dev;
	struct miscdevice misc;
	struct gpio_desc *ldo;
	struct gpio_desc *reset;
	struct gpio_desc *drdy;
	struct clk_bulk_data clks[VFS_NUM_CLKS];
	struct wakeup_source *spi_ws;
	struct wakeup_source *drdy_ws;
	struct delayed_work clk_off_work;

	struct mutex lock;		/* everything up to sensor_type */
	bool opened;
	bool powered;
	bool power_at_resume;
	bool wakes;
	bool clks_on;
	int sensor_type;

	int irq;
	spinlock_t irq_lock;		/* everything below */
	bool irq_on;
	struct pid *pid;
	int signal;
};

static void vfs7xxx_power(struct vfs7xxx *vfs, bool on)
{
	/* also when it is off already: the HAL may have released the line since */
	if (!on)
		gpiod_set_value_cansleep(vfs->reset, 1);
	if (on == vfs->powered)
		return;

	gpiod_set_value_cansleep(vfs->ldo, on);
	vfs->powered = on;
}

/*
 * The third clock is that of the pin bank.  The pin controller driver owns
 * it too, and switches it off after each of its own accesses.
 */
static int vfs7xxx_clks_on(struct vfs7xxx *vfs)
{
	struct clk *sclk = vfs->clks[VFS_CLK_SPI].clk;
	unsigned long rate;
	int ret;

	if (vfs->clks_on)
		return 0;

	ret = clk_set_rate(sclk, VFS_SCLK_RATE);
	if (ret)
		return ret;
	rate = clk_get_rate(sclk);
	if (!rate || rate > VFS_SCLK_RATE) {
		dev_err(vfs->dev, "SPI clock is %lu Hz, not switched on\n", rate);
		return -ERANGE;
	}

	ret = clk_bulk_prepare_enable(VFS_NUM_CLKS, vfs->clks);
	if (ret)
		return ret;

	dev_info_once(vfs->dev, "SPI clock %lu Hz\n", rate);
	__pm_stay_awake(vfs->spi_ws);
	vfs->clks_on = true;
	return 0;
}

static void vfs7xxx_clks_off(struct vfs7xxx *vfs)
{
	if (!vfs->clks_on)
		return;

	clk_bulk_disable_unprepare(VFS_NUM_CLKS, vfs->clks);
	__pm_relax(vfs->spi_ws);
	vfs->clks_on = false;
}

static void vfs7xxx_clk_off_work(struct work_struct *work)
{
	struct vfs7xxx *vfs = container_of(to_delayed_work(work),
					   struct vfs7xxx, clk_off_work);

	guard(mutex)(&vfs->lock);
	if (!vfs->opened)
		vfs7xxx_clks_off(vfs);
}

/*
 * One signal for one "interrupt on": the sensor keeps the line high until the
 * secure world has read it, and the HAL switches the interrupt on again when
 * it wants to know about the next event.
 *
 * An edge that came while the interrupt was off is replayed when it goes on.
 * So look at the line, an old edge is not an event.
 */
static bool vfs7xxx_drdy(struct vfs7xxx *vfs)
{
	struct task_struct *task;

	guard(spinlock_irqsave)(&vfs->irq_lock);
	if (!vfs->irq_on || !gpiod_get_value(vfs->drdy))
		return false;

	disable_irq_nosync(vfs->irq);
	vfs->irq_on = false;

	/* to the main thread, where the HAL expects it */
	guard(rcu)();
	task = pid_task(vfs->pid, PIDTYPE_PID);
	if (task)
		send_sig(vfs->signal, task, 1);
	return true;
}

static irqreturn_t vfs7xxx_irq(int irq, void *data)
{
	struct vfs7xxx *vfs = data;

	if (vfs7xxx_drdy(vfs))
		__pm_wakeup_event(vfs->drdy_ws, 3 * MSEC_PER_SEC);
	return IRQ_HANDLED;
}

static void vfs7xxx_irq_enable(struct vfs7xxx *vfs, bool on)
{
	scoped_guard(spinlock_irqsave, &vfs->irq_lock) {
		if (on == vfs->irq_on)
			return;
		vfs->irq_on = on;
		if (on)
			enable_irq(vfs->irq);
		else
			disable_irq_nosync(vfs->irq);
	}

	/* no edge will come when the line is high already */
	if (on)
		vfs7xxx_drdy(vfs);
}

static void vfs7xxx_set_signal(struct vfs7xxx *vfs, struct pid *pid, int signal)
{
	scoped_guard(spinlock_irqsave, &vfs->irq_lock) {
		swap(vfs->pid, pid);
		vfs->signal = signal;
	}
	put_pid(pid);
}

static int vfs7xxx_register_signal(struct vfs7xxx *vfs, void __user *arg)
{
	struct vfs_drdy_signal req;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (req.pid != task_tgid_vnr(current) || !req.signal ||
	    !valid_signal(req.signal))
		return -EINVAL;

	vfs7xxx_set_signal(vfs, get_pid(task_tgid(current)), req.signal);
	return 0;
}

static long vfs7xxx_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	struct vfs7xxx *vfs = container_of(filp->private_data, struct vfs7xxx,
					   misc);
	void __user *argp = (void __user *)arg;
	u16 val;
	int type;

	guard(mutex)(&vfs->lock);

	switch (cmd) {
	case VFS_IOC_RESET:
		gpiod_set_value_cansleep(vfs->reset, 1);
		usleep_range(1000, 1100);
		gpiod_set_value_cansleep(vfs->reset, 0);
		usleep_range(5000, 5500);
		return 0;

	case VFS_IOC_SUSPEND:
		gpiod_set_value_cansleep(vfs->reset, 1);
		return 0;

	case VFS_IOC_POWER_ON:
	case VFS_IOC_POWER_OFF:
		vfs7xxx_power(vfs, cmd == VFS_IOC_POWER_ON);
		return 0;

	case VFS_IOC_SPI_CLK_ON:
		/* the argument is a rate in kHz, which Samsung ignores too */
		return vfs7xxx_clks_on(vfs);

	case VFS_IOC_SPI_CLK_OFF:
		vfs7xxx_clks_off(vfs);
		return 0;

	case VFS_IOC_DRDY_SIGNAL:
		return vfs7xxx_register_signal(vfs, argp);

	case VFS_IOC_DRDY_INT:
		if (copy_from_user(&val, argp, sizeof(val)))
			return -EFAULT;
		vfs7xxx_irq_enable(vfs, val);
		return 0;

	case VFS_IOC_SENSOR_TYPE:
		if (get_user(type, (int __user *)argp))
			return -EFAULT;
		if (type < VFS_TYPE_UNKNOWN || type > VFS_TYPE_MAX)
			type = VFS_TYPE_UNKNOWN;
		WRITE_ONCE(vfs->sensor_type, type);
		return 0;

	case VFS_IOC_ORIENT:
		return put_user(0, (int __user *)argp);

	/* the HAL wants a yes, there is nothing to do */
	case VFS_IOC_CPU_SPEEDUP:
	case VFS_IOC_LOCKSCREEN:
	case VFS_IOC_POWER_CONTROL:
		return 0;
	}

	return -ENOTTY;
}

static int vfs7xxx_open(struct inode *inode, struct file *filp)
{
	struct vfs7xxx *vfs = container_of(filp->private_data, struct vfs7xxx,
					   misc);

	guard(mutex)(&vfs->lock);
	if (vfs->opened)
		return -EBUSY;

	vfs->opened = true;
	vfs7xxx_power(vfs, true);
	msleep(100);
	return nonseekable_open(inode, filp);
}

static int vfs7xxx_release(struct inode *inode, struct file *filp)
{
	struct vfs7xxx *vfs = container_of(filp->private_data, struct vfs7xxx,
					   misc);

	guard(mutex)(&vfs->lock);
	vfs7xxx_irq_enable(vfs, false);
	vfs7xxx_set_signal(vfs, NULL, 0);
	vfs7xxx_power(vfs, false);
	vfs->opened = false;

	/*
	 * The HAL switches the clocks off before it closes the device.  When
	 * they are on it has died, maybe in the middle of a transfer, and its
	 * session in the secure world ends only after this file is closed.
	 */
	if (vfs->clks_on)
		mod_delayed_work(system_percpu_wq, &vfs->clk_off_work,
				 VFS_CLK_OFF_DELAY);
	return 0;
}

static const struct file_operations vfs7xxx_fops = {
	.owner = THIS_MODULE,
	.open = vfs7xxx_open,
	.release = vfs7xxx_release,
	.unlocked_ioctl = vfs7xxx_ioctl,
};

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "VIPER\n");
}
static DEVICE_ATTR_RO(name);

static ssize_t vendor_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "SYNAPTICS\n");
}
static DEVICE_ATTR_RO(vendor);

static ssize_t type_check_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct vfs7xxx *vfs = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(vfs->sensor_type));
}
static DEVICE_ATTR_RO(type_check);

/* "always on detect mode", for boards that keep the sensor on in sleep */
static ssize_t adm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	return sysfs_emit(buf, "0\n");
}
static DEVICE_ATTR_RO(adm);

static struct attribute *fingerprint_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_vendor.attr,
	&dev_attr_type_check.attr,
	&dev_attr_adm.attr,
	NULL
};
ATTRIBUTE_GROUPS(fingerprint);

static const struct class fingerprint_class = {
	.name = "fingerprint",
};

static void vfs7xxx_class_unregister(void *unused)
{
	class_unregister(&fingerprint_class);
}

static void vfs7xxx_device_unregister(void *dev)
{
	device_unregister(dev);
}

static void vfs7xxx_ws_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static struct wakeup_source *vfs7xxx_ws(struct device *dev, const char *name)
{
	struct wakeup_source *ws = wakeup_source_register(dev, name);
	int ret;

	if (!ws)
		return ERR_PTR(-ENOMEM);
	ret = devm_add_action_or_reset(dev, vfs7xxx_ws_unregister, ws);
	return ret ? ERR_PTR(ret) : ws;
}

/*
 * The phone was built with sensors of two makers.  With the supply on, a
 * strap reads low for this one and high for the other (Egis ET320).
 */
static int vfs7xxx_check_vendor(struct vfs7xxx *vfs)
{
	struct gpio_desc *strap;
	int other;

	strap = gpiod_get(vfs->dev, "vendor", GPIOD_IN);
	if (IS_ERR(strap))
		return dev_err_probe(vfs->dev, PTR_ERR(strap), "no strap\n");

	vfs7xxx_power(vfs, true);
	msleep(20);
	other = gpiod_get_value_cansleep(strap);
	vfs7xxx_power(vfs, false);
	gpiod_put(strap);

	if (other < 0)
		return other;
	if (other)
		return dev_err_probe(vfs->dev, -ENODEV,
				     "the strap says this is no Synaptics sensor\n");
	return 0;
}

static int vfs7xxx_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *fp;
	struct vfs7xxx *vfs;
	int ret;

	vfs = devm_kzalloc(dev, sizeof(*vfs), GFP_KERNEL);
	if (!vfs)
		return -ENOMEM;

	vfs->dev = dev;
	vfs->sensor_type = VFS_TYPE_UNKNOWN;
	spin_lock_init(&vfs->irq_lock);
	INIT_DELAYED_WORK(&vfs->clk_off_work, vfs7xxx_clk_off_work);
	ret = devm_mutex_init(dev, &vfs->lock);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, vfs);

	vfs->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(vfs->reset))
		return dev_err_probe(dev, PTR_ERR(vfs->reset), "no reset\n");
	vfs->ldo = devm_gpiod_get(dev, "ldo", GPIOD_OUT_LOW);
	if (IS_ERR(vfs->ldo))
		return dev_err_probe(dev, PTR_ERR(vfs->ldo), "no LDO\n");
	vfs->drdy = devm_gpiod_get(dev, "data-ready", GPIOD_IN);
	if (IS_ERR(vfs->drdy))
		return dev_err_probe(dev, PTR_ERR(vfs->drdy), "no DRDY\n");
	if (gpiod_cansleep(vfs->drdy))
		return dev_err_probe(dev, -EINVAL, "DRDY needs a fast GPIO\n");

	vfs->clks[VFS_CLK_PINS].id = "pins";
	vfs->clks[VFS_CLK_BUS].id = "bus";
	vfs->clks[VFS_CLK_SPI].id = "spi";
	ret = devm_clk_bulk_get(dev, VFS_NUM_CLKS, vfs->clks);
	if (ret)
		return dev_err_probe(dev, ret, "no clocks\n");

	ret = vfs7xxx_check_vendor(vfs);
	if (ret)
		return ret;

	vfs->spi_ws = vfs7xxx_ws(dev, "vfsspi_wake_lock");
	if (IS_ERR(vfs->spi_ws))
		return PTR_ERR(vfs->spi_ws);
	vfs->drdy_ws = vfs7xxx_ws(dev, "vfsspi_sigwake_lock");
	if (IS_ERR(vfs->drdy_ws))
		return PTR_ERR(vfs->drdy_ws);

	vfs->irq = platform_get_irq(pdev, 0);
	if (vfs->irq < 0)
		return vfs->irq;
	ret = devm_request_irq(dev, vfs->irq, vfs7xxx_irq, IRQF_NO_AUTOEN,
			       "vfs7xxx", vfs);
	if (ret)
		return ret;

	ret = class_register(&fingerprint_class);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, vfs7xxx_class_unregister, NULL);
	if (ret)
		return ret;
	fp = device_create_with_groups(&fingerprint_class, dev, MKDEV(0, 0),
				       vfs, fingerprint_groups, "fingerprint");
	if (IS_ERR(fp))
		return PTR_ERR(fp);
	ret = devm_add_action_or_reset(dev, vfs7xxx_device_unregister, fp);
	if (ret)
		return ret;

	vfs->misc.minor = MISC_DYNAMIC_MINOR;
	vfs->misc.name = "vfsspi";
	vfs->misc.fops = &vfs7xxx_fops;
	vfs->misc.parent = dev;
	return misc_register(&vfs->misc);
}

/* Only with the device closed: the module is in use and cannot be unbound */
static void vfs7xxx_remove(struct platform_device *pdev)
{
	struct vfs7xxx *vfs = platform_get_drvdata(pdev);

	misc_deregister(&vfs->misc);
	cancel_delayed_work_sync(&vfs->clk_off_work);
	vfs7xxx_clks_off(vfs);
}

/*
 * With the interrupt on the HAL waits for a finger.  Then the sensor stays on,
 * and a finger wakes the phone.  Android waits with the screen off only when
 * the user has asked for that in the settings.  Samsung's kernel switches the
 * sensor of this board off in any case.
 *
 * Samsung also calls the secure monitor here (0x83000021 and 0x83000022).
 * That is for a sleep in which the blocks lose their registers.  This phone
 * sleeps in s2idle, where they keep them, and what the calls do is not known.
 */
static int vfs7xxx_suspend(struct device *dev)
{
	struct vfs7xxx *vfs = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&vfs->lock);
	if (vfs->clks_on)
		return -EBUSY;

	if (vfs->powered && READ_ONCE(vfs->irq_on)) {
		ret = enable_irq_wake(vfs->irq);
		vfs->wakes = !ret;
		return ret;
	}

	vfs->power_at_resume = vfs->powered;
	vfs7xxx_power(vfs, false);
	return 0;
}

static int vfs7xxx_resume(struct device *dev)
{
	struct vfs7xxx *vfs = dev_get_drvdata(dev);

	guard(mutex)(&vfs->lock);
	if (vfs->wakes) {
		disable_irq_wake(vfs->irq);
		vfs->wakes = false;
		return 0;
	}

	vfs7xxx_power(vfs, vfs->power_at_resume);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vfs7xxx_pm_ops, vfs7xxx_suspend,
				vfs7xxx_resume);

static const struct of_device_id vfs7xxx_of_match[] = {
	{ .compatible = "synaptics,vfs7xxx" },
	{ }
};
MODULE_DEVICE_TABLE(of, vfs7xxx_of_match);

static struct platform_driver vfs7xxx_driver = {
	.probe = vfs7xxx_probe,
	.remove = vfs7xxx_remove,
	.driver = {
		.name = "vfs7xxx",
		.of_match_table = vfs7xxx_of_match,
		.pm = pm_sleep_ptr(&vfs7xxx_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(vfs7xxx_driver);

MODULE_DESCRIPTION("Synaptics Viper2 fingerprint sensor behind the secure world");
MODULE_LICENSE("GPL");
