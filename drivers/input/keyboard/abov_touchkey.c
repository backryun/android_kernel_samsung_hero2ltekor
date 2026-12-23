// SPDX-License-Identifier: GPL-2.0
/*
 * ABOV MC96FT16xx capacitive touch keys (recent, back) of the Galaxy S7 and
 * S7 edge, with the key LEDs that the same controller drives.
 *
 * Registers from Samsung's drivers/input/keyboard/abov_touchkey.c (SM-G935,
 * Linux 3.18).  Left out on purpose: the firmware check and update of
 * Samsung's probe and its sysfs files, flip/keyboard modes, raw data.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/sec_class.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

#define ABOV_BTNSTATUS		0x00	/* read: keys, write: LED command */
#define ABOV_FW_VER		0x01
#define ABOV_GLOVE		0x13
#define ABOV_MODEL_NUMBER	0x14
#define ABOV_CMD_GLOVE_OFF	0x10
#define ABOV_CMD_GLOVE_ON	0x20

#define ABOV_CMD_LED_ON		0x10
#define ABOV_CMD_LED_OFF	0x20

/* After the rail comes up the controller needs this long. */
#define ABOV_RESET_DELAY_MS	150

/*
 * Samsung's KEY_RECENT.  Mainline has no name for 254; the ROM's
 * sec_touchkey.kl maps it to APP_SWITCH.
 */
#define ABOV_KEY_RECENT		254

struct abov_tk {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *vdd;
	struct device *sec_dev;

	struct mutex io_lock;	/* a register read is two transfers */
	struct mutex lock;	/* everything below */

	bool enabled;		/* what user space asked for */
	bool interactive;	/* display power, independent of key preference */
	bool suspended;
	bool running;
	bool vdd_held;
	bool led_on;
	bool no_glove_mode;
	bool glove_mode;
	bool led_restore_failed;
	bool glove_restore_failed;
	u8 fw_ver;
};

static int abov_tk_read(struct abov_tk *tk, u8 reg, u8 *val)
{
	int retry;
	int ret;

	guard(mutex)(&tk->io_lock);

	/* Register number and data in two transfers, as Samsung's driver. */
	for (retry = 0; retry < 3; retry++) {
		ret = i2c_master_send(tk->client, &reg, 1);
		if (ret == 1)
			ret = i2c_master_recv(tk->client, val, 1);
		if (ret == 1)
			return 0;

		msleep(10);
	}

	return ret < 0 ? ret : -EIO;
}

static int abov_tk_write(struct abov_tk *tk, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int retry;
	int ret;

	guard(mutex)(&tk->io_lock);

	for (retry = 0; retry < 3; retry++) {
		ret = i2c_master_send(tk->client, buf, sizeof(buf));
		if (ret == sizeof(buf))
			return 0;

		msleep(10);
	}

	return ret < 0 ? ret : -EIO;
}

static irqreturn_t abov_tk_irq(int irq, void *data)
{
	struct abov_tk *tk = data;
	unsigned int recent, back;
	u8 status;
	int ret;

	ret = abov_tk_read(tk, ABOV_BTNSTATUS, &status);
	if (ret) {
		dev_err_ratelimited(&tk->client->dev,
				    "key status read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	/* Two bits a key: 0 nothing new, even pressed, odd released. */
	recent = status & 0x3;
	back = (status >> 2) & 0x3;

	if (recent)
		input_report_key(tk->input, ABOV_KEY_RECENT, !(recent & 1));
	if (back)
		input_report_key(tk->input, KEY_BACK, !(back & 1));

	input_sync(tk->input);

	return IRQ_HANDLED;
}

/* tk->lock held.  Returns 1 when the rail was off before. */
static int abov_tk_power_on(struct abov_tk *tk)
{
	int was_on;
	int ret;

	if (!tk->vdd || tk->vdd_held)
		return 0;

	was_on = regulator_is_enabled(tk->vdd);

	ret = regulator_enable(tk->vdd);
	if (ret)
		return ret;
	tk->vdd_held = true;

	if (was_on > 0)
		return 0;

	msleep(ABOV_RESET_DELAY_MS);

	return 1;
}

static void abov_tk_power_off(struct abov_tk *tk)
{
	int ret;

	if (!tk->vdd_held)
		return;

	ret = regulator_disable(tk->vdd);
	if (ret)
		dev_err(&tk->client->dev, "rail disable failed: %d\n", ret);
	else
		tk->vdd_held = false;
}

static int abov_tk_set_led(struct abov_tk *tk, bool on)
{
	int ret;

	ret = abov_tk_write(tk, ABOV_BTNSTATUS,
			    on ? ABOV_CMD_LED_ON : ABOV_CMD_LED_OFF);
	if (!ret)
		msleep(20);
	return ret;
}

static int abov_tk_set_glove(struct abov_tk *tk, bool on)
{
	return abov_tk_write(tk, ABOV_GLOVE,
			     on ? ABOV_CMD_GLOVE_ON : ABOV_CMD_GLOVE_OFF);
}

/* tk->lock held */
static int abov_tk_start(struct abov_tk *tk)
{
	int ret;

	if (tk->running)
		return 0;

	ret = abov_tk_power_on(tk);
	if (ret < 0) {
		dev_err(&tk->client->dev, "rail: %d\n", ret);
		return ret;
	}

	/* A retained supply may still have the previous glove setting. */
	tk->glove_restore_failed = (tk->glove_mode || !ret) &&
				   abov_tk_set_glove(tk, tk->glove_mode);
	if (tk->glove_restore_failed)
		dev_err(&tk->client->dev, "failed to restore glove mode\n");
	tk->led_restore_failed = abov_tk_set_led(tk, tk->led_on);
	if (tk->led_restore_failed)
		dev_err(&tk->client->dev, "failed to restore key LEDs\n");

	tk->running = true;
	enable_irq(tk->client->irq);

	return 0;
}

/* tk->lock held */
static void abov_tk_stop(struct abov_tk *tk)
{
	if (!tk->running)
		return;

	disable_irq(tk->client->irq);
	tk->running = false;

	input_report_key(tk->input, ABOV_KEY_RECENT, 0);
	input_report_key(tk->input, KEY_BACK, 0);
	input_sync(tk->input);

	if (abov_tk_set_led(tk, false))
		dev_err(&tk->client->dev, "failed to turn off key LEDs\n");
	abov_tk_power_off(tk);
}

/* tk->lock held */
static int abov_tk_update(struct abov_tk *tk)
{
	if (tk->suspended || !tk->interactive || !tk->enabled) {
		abov_tk_stop(tk);
		return 0;
	}

	return abov_tk_start(tk);
}

static int abov_tk_set_enabled(struct input_dev *input, bool on)
{
	struct abov_tk *tk = input_get_drvdata(input);
	int ret;

	guard(mutex)(&tk->lock);
	tk->enabled = on;
	ret = abov_tk_update(tk);
	if (ret)
		tk->enabled = false;
	return ret;
}

static ssize_t interactive_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	guard(mutex)(&tk->lock);
	return sysfs_emit(buf, "%u\n", tk->interactive);
}

static ssize_t interactive_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct abov_tk *tk = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	guard(mutex)(&tk->lock);
	tk->interactive = on;
	ret = abov_tk_update(tk);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(interactive);

static ssize_t brightness_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	guard(mutex)(&tk->lock);

	if (tk->running && tk->led_restore_failed)
		return -EIO;
	return sysfs_emit(buf, "%u\n", tk->running && tk->led_on);
}

static ssize_t brightness_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct abov_tk *tk = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 10, &val);
	if (ret || val > 1)
		return -EINVAL;

	guard(mutex)(&tk->lock);

	if (tk->running) {
		ret = abov_tk_set_led(tk, val);
		if (ret)
			return ret;
	}
	tk->led_restore_failed = false;
	tk->led_on = val;
	return count;
}
static DEVICE_ATTR_RW(brightness);

static ssize_t glove_mode_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	guard(mutex)(&tk->lock);

	if (tk->running && tk->glove_restore_failed)
		return -EIO;
	return sysfs_emit(buf, "%u\n", tk->glove_mode);
}

static ssize_t glove_mode_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct abov_tk *tk = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	guard(mutex)(&tk->lock);

	if (tk->running) {
		ret = abov_tk_set_glove(tk, val);
		if (ret)
			return ret;
	}
	tk->glove_restore_failed = false;
	tk->glove_mode = val;
	return count;
}
static DEVICE_ATTR_RW(glove_mode);

static ssize_t touchkey_firm_version_panel_show(struct device *dev,
						struct device_attribute *attr,
						char *buf)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%02x\n", tk->fw_ver);
}
static DEVICE_ATTR_RO(touchkey_firm_version_panel);

static struct attribute *abov_tk_sec_attrs[] = {
	&dev_attr_interactive.attr,
	&dev_attr_brightness.attr,
	&dev_attr_glove_mode.attr,
	&dev_attr_touchkey_firm_version_panel.attr,
	NULL
};

static umode_t abov_tk_attr_is_visible(struct kobject *kobj,
				       struct attribute *attr, int index)
{
	struct abov_tk *tk = dev_get_drvdata(kobj_to_dev(kobj));

	if (attr == &dev_attr_glove_mode.attr && tk->no_glove_mode)
		return 0;

	return attr->mode;
}

static const struct attribute_group abov_tk_sec_group = {
	.attrs = abov_tk_sec_attrs,
	.is_visible = abov_tk_attr_is_visible,
};

static void abov_tk_sec_remove(void *data)
{
	struct abov_tk *tk = data;

	sysfs_remove_link(&tk->sec_dev->kobj, "input");
	sysfs_remove_group(&tk->sec_dev->kobj, &abov_tk_sec_group);
	sec_device_destroy(tk->sec_dev);
}

static int abov_tk_sec_add(struct abov_tk *tk)
{
	int ret;

	tk->sec_dev = sec_device_create(tk, "sec_touchkey");
	if (IS_ERR(tk->sec_dev))
		return PTR_ERR(tk->sec_dev);

	ret = sysfs_create_group(&tk->sec_dev->kobj, &abov_tk_sec_group);
	if (ret) {
		sec_device_destroy(tk->sec_dev);
		return ret;
	}

	ret = sysfs_create_link(&tk->sec_dev->kobj, &tk->input->dev.kobj,
				"input");
	if (ret) {
		sysfs_remove_group(&tk->sec_dev->kobj, &abov_tk_sec_group);
		sec_device_destroy(tk->sec_dev);
		return ret;
	}

	return devm_add_action_or_reset(&tk->client->dev, abov_tk_sec_remove,
					tk);
}

static void abov_tk_off(void *data)
{
	struct abov_tk *tk = data;

	guard(mutex)(&tk->lock);

	abov_tk_stop(tk);
}

static int abov_tk_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *sub_det;
	struct abov_tk *tk;
	u8 model;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	tk = devm_kzalloc(dev, sizeof(*tk), GFP_KERNEL);
	if (!tk)
		return -ENOMEM;

	tk->client = client;
	tk->enabled = true;
	tk->interactive = true;
	mutex_init(&tk->io_lock);
	mutex_init(&tk->lock);
	i2c_set_clientdata(client, tk);

	/* High when the sub board with the keys is not plugged in. */
	sub_det = devm_gpiod_get_optional(dev, "sub-det", GPIOD_IN |
					  GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(sub_det))
		return dev_err_probe(dev, PTR_ERR(sub_det), "sub-det\n");
	if (sub_det && gpiod_get_value_cansleep(sub_det))
		return dev_err_probe(dev, -ENODEV, "sub board not attached\n");

	/*
	 * Without vdd-supply the driver switches no rail and takes the
	 * controller as it is.  With it the rail is switched on here and
	 * off whenever the keys are disabled or the system sleeps.
	 */
	tk->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(tk->vdd)) {
		if (PTR_ERR(tk->vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(tk->vdd), "vdd\n");
		tk->vdd = NULL;
	}

	ret = abov_tk_power_on(tk);
	if (ret < 0)
		return dev_err_probe(dev, ret, "rail\n");

	dev_info(dev, "rail %s\n", !tk->vdd ? "not described, left alone" :
		 ret ? "switched on" : "was on");

	ret = abov_tk_read(tk, ABOV_FW_VER, &tk->fw_ver);
	if (!ret)
		ret = abov_tk_read(tk, ABOV_MODEL_NUMBER, &model);
	if (ret) {
		abov_tk_power_off(tk);
		return dev_err_probe(dev, ret,
				     "no answer from the controller\n");
	}

	dev_info(dev, "firmware %#04x, model %#04x\n", tk->fw_ver, model);
	/*
	 * On the hero2 controller the glove command doubles as mobile
	 * keyboard mode and freezes the LED outputs. Keep these keys in
	 * normal mode even if their supply survived a warm reboot.
	 */
	tk->no_glove_mode = model == 0x9c && tk->fw_ver == 0x0f;
	if (tk->no_glove_mode && abov_tk_set_glove(tk, false))
		dev_warn(dev, "failed to reset touchkey glove mode\n");

	tk->led_restore_failed = abov_tk_set_led(tk, false);
	if (tk->led_restore_failed)
		dev_err(dev, "initial LED off failed\n");

	/* From here on the rail goes off through abov_tk_stop(). */
	tk->running = true;

	tk->input = devm_input_allocate_device(dev);
	if (!tk->input) {
		abov_tk_power_off(tk);
		return -ENOMEM;
	}

	tk->input->name = "sec_touchkey";
	tk->input->phys = "sec_touchkey/input0";
	tk->input->id.bustype = BUS_I2C;
	input_set_drvdata(tk->input, tk);
	input_set_capability(tk->input, EV_KEY, ABOV_KEY_RECENT);
	input_set_capability(tk->input, EV_KEY, KEY_BACK);

	ret = input_register_device(tk->input);
	if (ret) {
		abov_tk_power_off(tk);
		return ret;
	}

	/* The trigger type comes from the device tree (falling edge). */
	ret = devm_request_threaded_irq(dev, client->irq, NULL, abov_tk_irq,
					IRQF_ONESHOT, "abov_touchkey", tk);
	if (ret) {
		abov_tk_power_off(tk);
		return dev_err_probe(dev, ret, "interrupt\n");
	}

	ret = devm_add_action_or_reset(dev, abov_tk_off, tk);
	if (ret)
		return ret;

	ret = abov_tk_sec_add(tk);
	if (ret)
		return dev_err_probe(dev, ret, "/sys/class/sec/sec_touchkey\n");

	return devm_sec_input_enabled_add(dev, tk->input, abov_tk_set_enabled);
}

static int abov_tk_suspend(struct device *dev)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	guard(mutex)(&tk->lock);

	tk->suspended = true;
	abov_tk_stop(tk);

	return 0;
}

static int abov_tk_resume(struct device *dev)
{
	struct abov_tk *tk = dev_get_drvdata(dev);

	guard(mutex)(&tk->lock);

	tk->suspended = false;
	return abov_tk_update(tk);
}

static DEFINE_SIMPLE_DEV_PM_OPS(abov_tk_pm_ops, abov_tk_suspend,
				abov_tk_resume);

static const struct of_device_id abov_tk_of_match[] = {
	{ .compatible = "abov,mc96ft16xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, abov_tk_of_match);

static const struct i2c_device_id abov_tk_id[] = {
	{ "mc96ft16xx" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, abov_tk_id);

static struct i2c_driver abov_tk_driver = {
	.driver = {
		.name = "abov_touchkey",
		.of_match_table = abov_tk_of_match,
		.pm = pm_sleep_ptr(&abov_tk_pm_ops),
	},
	.probe = abov_tk_probe,
	.id_table = abov_tk_id,
};
module_i2c_driver(abov_tk_driver);

MODULE_DESCRIPTION("ABOV MC96FT16xx touch keys (Galaxy S7)");
MODULE_LICENSE("GPL");
