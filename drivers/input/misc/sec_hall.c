// SPDX-License-Identifier: GPL-2.0
/*
 * Hall sensors of Samsung phones: "hall" (flip cover) and "certify_hall"
 * (cover with authentication chip), one GPIO each.
 *
 * Follows Samsung's drivers/input/hall.c and certify_hall.c (SM-G935, Linux
 * 3.18): one input device per sensor, named as the driver, with one switch,
 * and the state as text in /sys/class/sec/sec_key.  gpio-keys could report
 * the switches but not provide those files.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/sec_class.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

/*
 * Samsung's kernels report these as switch codes 0x15 and 0x1b, which lie
 * beyond mainline's SW_MAX.  Use the standard codes; user space that wants
 * Samsung's numbers has to be adapted, not the input ABI.
 */
#define SEC_SW_FLIP		SW_LID			/* set = flip cover closed */
#define SEC_SW_CERTIFYHALL	SW_MACHINE_COVER	/* set = certified cover attached */

struct sec_hall_variant {
	const char *name;
	const char *attr_name;
	unsigned int code;
	bool set_when_low;
};

struct sec_hall {
	struct device *dev;
	const struct sec_hall_variant *variant;
	struct input_dev *input;
	struct gpio_desc *gpio;
	struct delayed_work work;
	struct device_attribute attr;
	unsigned int code;
	int irq;
	bool high;
};

/* /sys/class/sec/sec_key is shared by the sensors and never removed. */
static DEFINE_MUTEX(sec_key_lock);
static struct device *sec_key_dev;

static struct device *sec_key_get(void)
{
	guard(mutex)(&sec_key_lock);

	if (!sec_key_dev) {
		struct device *dev = sec_device_create(NULL, "sec_key");

		if (IS_ERR(dev))
			return dev;

		sec_key_dev = dev;
	}

	return sec_key_dev;
}

static void sec_hall_work(struct work_struct *work)
{
	struct sec_hall *hall = container_of(work, struct sec_hall, work.work);

	hall->high = gpiod_get_value_cansleep(hall->gpio);

	dev_dbg(hall->dev, "%s\n", hall->high ? "open" : "close");

	input_report_switch(hall->input, hall->code,
			    hall->high != hall->variant->set_when_low);
	input_sync(hall->input);
}

static irqreturn_t sec_hall_irq(int irq, void *data)
{
	struct sec_hall *hall = data;

	/* As Samsung: opening is debounced for 10 ms, closing is not. */
	if (gpiod_get_value_cansleep(hall->gpio)) {
		pm_wakeup_event(hall->dev, 50);
		mod_delayed_work(system_wq, &hall->work, msecs_to_jiffies(10));
	} else {
		mod_delayed_work(system_wq, &hall->work, 0);
	}

	return IRQ_HANDLED;
}

static ssize_t sec_hall_detect_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct sec_hall *hall = container_of(attr, struct sec_hall, attr);

	return sysfs_emit(buf, "%s\n", hall->high ? "OPEN" : "CLOSE");
}

static void sec_hall_cancel_work(void *data)
{
	struct sec_hall *hall = data;

	cancel_delayed_work_sync(&hall->work);
}

static void sec_hall_remove_attr(void *data)
{
	struct sec_hall *hall = data;

	device_remove_file(sec_key_dev, &hall->attr);
}

/*
 * The sensor sits on the sub board.  Without that board the line floats;
 * Samsung's driver then pulls it down (sub-det reads high when the board is
 * missing).
 */
static int sec_hall_check_sub_det(struct sec_hall *hall)
{
	struct device *dev = hall->dev;
	struct gpio_desc *sub_det;
	struct pinctrl_state *state;
	struct pinctrl *pinctrl;

	sub_det = devm_gpiod_get_optional(dev, "sub-det", GPIOD_IN |
					  GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(sub_det))
		return dev_err_probe(dev, PTR_ERR(sub_det), "sub-det\n");
	if (!sub_det || !gpiod_get_value_cansleep(sub_det))
		return 0;

	dev_info(dev, "sub board not attached, pulling the line down\n");

	pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pinctrl))
		return dev_err_probe(dev, PTR_ERR(pinctrl), "pinctrl\n");

	state = pinctrl_lookup_state(pinctrl, "pulldown");
	if (IS_ERR(state))
		return dev_err_probe(dev, PTR_ERR(state), "pulldown state\n");

	return pinctrl_select_state(pinctrl, state);
}

static int sec_hall_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *sec_key;
	struct sec_hall *hall;
	int ret;

	hall = devm_kzalloc(dev, sizeof(*hall), GFP_KERNEL);
	if (!hall)
		return -ENOMEM;

	hall->dev = dev;
	hall->variant = device_get_match_data(dev);
	platform_set_drvdata(pdev, hall);

	hall->code = hall->variant->code;
	device_property_read_u32(dev, "linux,code", &hall->code);
	if (hall->code > SW_MAX)
		return dev_err_probe(dev, -EINVAL, "switch code %#x\n",
				     hall->code);

	hall->gpio = devm_gpiod_get(dev, NULL, GPIOD_IN);
	if (IS_ERR(hall->gpio))
		return dev_err_probe(dev, PTR_ERR(hall->gpio), "gpio\n");

	ret = sec_hall_check_sub_det(hall);
	if (ret)
		return ret;

	hall->irq = gpiod_to_irq(hall->gpio);
	if (hall->irq < 0)
		return dev_err_probe(dev, hall->irq, "interrupt\n");

	hall->input = devm_input_allocate_device(dev);
	if (!hall->input)
		return -ENOMEM;

	hall->input->name = hall->variant->name;
	hall->input->phys = hall->variant->name;
	input_set_capability(hall->input, EV_SW, hall->code);

	/* The first report is the state the phone booted in. */
	hall->high = gpiod_get_value_cansleep(hall->gpio);
	input_report_switch(hall->input, hall->code,
			    hall->high != hall->variant->set_when_low);

	ret = input_register_device(hall->input);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&hall->work, sec_hall_work);
	ret = devm_add_action_or_reset(dev, sec_hall_cancel_work, hall);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, hall->irq, NULL, sec_hall_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					hall->variant->name, hall);
	if (ret)
		return dev_err_probe(dev, ret, "interrupt\n");

	sec_key = sec_key_get();
	if (IS_ERR(sec_key))
		return dev_err_probe(dev, PTR_ERR(sec_key),
				     "/sys/class/sec/sec_key\n");

	sysfs_attr_init(&hall->attr.attr);
	hall->attr.attr.name = hall->variant->attr_name;
	hall->attr.attr.mode = 0444;
	hall->attr.show = sec_hall_detect_show;

	ret = device_create_file(sec_key, &hall->attr);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, sec_hall_remove_attr, hall);
	if (ret)
		return ret;

	dev_info(dev, "%s\n", hall->high ? "open" : "close");

	return devm_device_init_wakeup(dev);
}

static int sec_hall_suspend(struct device *dev)
{
	struct sec_hall *hall = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(hall->irq);

	return 0;
}

static int sec_hall_resume(struct device *dev)
{
	struct sec_hall *hall = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(hall->irq);

	/* Whatever happened while the interrupt could not be served. */
	mod_delayed_work(system_wq, &hall->work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sec_hall_pm_ops, sec_hall_suspend,
				sec_hall_resume);

static const struct sec_hall_variant sec_hall_flip = {
	.name = "hall",
	.attr_name = "hall_detect",
	.code = SEC_SW_FLIP,
	.set_when_low = true,	/* the line is high while the cover is open */
};

static const struct sec_hall_variant sec_hall_certify = {
	.name = "certify_hall",
	.attr_name = "certify_hall_detect",
	.code = SEC_SW_CERTIFYHALL,
	.set_when_low = true,
};

static const struct of_device_id sec_hall_of_match[] = {
	{ .compatible = "samsung,sec-hall", .data = &sec_hall_flip },
	{ .compatible = "samsung,sec-certify-hall", .data = &sec_hall_certify },
	{ }
};
MODULE_DEVICE_TABLE(of, sec_hall_of_match);

static struct platform_driver sec_hall_driver = {
	.driver = {
		.name = "sec_hall",
		.of_match_table = sec_hall_of_match,
		.pm = pm_sleep_ptr(&sec_hall_pm_ops),
	},
	.probe = sec_hall_probe,
};
module_platform_driver(sec_hall_driver);

MODULE_DESCRIPTION("Samsung hall sensors (flip cover, certified cover)");
MODULE_LICENSE("GPL");
