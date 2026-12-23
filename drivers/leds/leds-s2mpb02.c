// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Flash LED of the Samsung S2MPB02 sub-PMIC (rear camera flash of the
 * Galaxy S7 family).
 *
 * The ISP firmware fires the pre-flash and the capture flash through the
 * chip's two flash pins (GPC0[2] and GPC0[3] in their ISP function); this
 * driver only sets the currents and the flash timer that the pins use, and
 * switches the torch on and off over I2C for the camera HAL, through
 * Samsung's /sys/class/camera/flash/{rear_flash,rear_torch_flash}.
 *
 * Register layout and the sysfs protocol are taken from Samsung's
 * leds-s2mpb02 driver (Copyright (C) 2014 Samsung Electronics).  The
 * registers belong to the regmap of the parent regulator driver.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define S2MPB02_REG_FLED_CTRL1		0x12
#define S2MPB02_REG_FLED_CUR1		0x14
#define S2MPB02_REG_FLED_TIME1		0x15
#define S2MPB02_REG_FLED_IRD2		0x1b

/* FLED_CTRL1: 00 = the flash pins control the LED, 11 = torch over I2C */
#define S2MPB02_FLED_MODE_MASK		GENMASK(7, 6)
#define S2MPB02_FLED_MODE_TORCH		0xc0
#define S2MPB02_FLED_LV_EN		BIT(3)
/* FLED_CUR1: flash current 100 mA steps, torch current 20 mA steps */
#define S2MPB02_FLASH_CUR_MASK		GENMASK(7, 4)
#define S2MPB02_TORCH_CUR_MASK		GENMASK(3, 0)
#define S2MPB02_FLASH_CUR_STEP		100000
#define S2MPB02_TORCH_CUR_STEP		20000
/* FLED_TIME1: flash timer (code + 1) * 62.5 ms, torch timer (code + 1) s */
#define S2MPB02_FLASH_TIME_MASK		GENMASK(7, 4)
#define S2MPB02_TORCH_TIME_MASK		GENMASK(3, 0)
#define S2MPB02_FLASH_TIME_STEP		62500
/* FLED_IRD2: active discharge, against a faint glow of the LED when off */
#define S2MPB02_FLED_ACTIVE_DSCHG	BIT(1)

#define S2MPB02_CODE_MAX		15
/* Samsung's torch timer for the flash pins: 16 s */
#define S2MPB02_TORCH_TIME		15
/* Samsung's current for the HAL's "1": 60 mA */
#define S2MPB02_HAL_TORCH_CUR		3
/* "1001".."1010": torch at 20..200 mA */
#define S2MPB02_HAL_STEP_BASE		1000
#define S2MPB02_HAL_STEP_MAX		10

/* Created by the FIMC-IS2 driver, which owns the other camera devices. */
extern struct class *camera_class;

struct s2mpb02_led {
	struct regmap *regmap;
	/* torch on/off: current and mode are two writes */
	struct mutex lock;
	/* torch current of the flash pins (pre-flash), FLED_CUR1[3:0] */
	u8 pin_torch_cur;
};

/*
 * cur 0 hands the LED back to the flash pins with the pre-flash current;
 * any other code switches the torch on with it.
 */
static int s2mpb02_led_torch(struct s2mpb02_led *led, u8 cur)
{
	int ret;

	guard(mutex)(&led->lock);

	if (!cur) {
		ret = regmap_update_bits(led->regmap, S2MPB02_REG_FLED_CTRL1,
					 S2MPB02_FLED_MODE_MASK, 0);
		if (ret)
			return ret;
		return regmap_update_bits(led->regmap, S2MPB02_REG_FLED_CUR1,
					  S2MPB02_TORCH_CUR_MASK,
					  led->pin_torch_cur);
	}

	ret = regmap_update_bits(led->regmap, S2MPB02_REG_FLED_CUR1,
				 S2MPB02_TORCH_CUR_MASK, cur);
	if (ret)
		return ret;
	return regmap_update_bits(led->regmap, S2MPB02_REG_FLED_CTRL1,
				  S2MPB02_FLED_MODE_MASK,
				  S2MPB02_FLED_MODE_TORCH);
}

/* Both files do the same, as on Samsung's kernel: the HAL uses either. */
static ssize_t flash_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct s2mpb02_led *led = dev_get_drvdata(dev);
	unsigned int val;
	u8 cur;
	int ret;

	ret = kstrtouint(buf, 10, &val);
	if (ret)
		return ret;

	if (val == 0)
		cur = 0;
	else if (val == 1)
		cur = S2MPB02_HAL_TORCH_CUR;
	else if (val > S2MPB02_HAL_STEP_BASE &&
		 val <= S2MPB02_HAL_STEP_BASE + S2MPB02_HAL_STEP_MAX)
		cur = val - S2MPB02_HAL_STEP_BASE;
	else
		return -EINVAL;

	ret = s2mpb02_led_torch(led, cur);
	if (ret)
		return ret;

	dev_info(dev, "%s %u: torch %u mA\n", attr->attr.name, val,
		 cur * S2MPB02_TORCH_CUR_STEP / 1000);
	return count;
}

/* Samsung's kernel answers the highest torch current code. */
static ssize_t flash_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sysfs_emit(buf, "%d\n", S2MPB02_CODE_MAX);
}

static struct device_attribute dev_attr_rear_flash =
	__ATTR(rear_flash, 0664, flash_show, flash_store);
static struct device_attribute dev_attr_rear_torch_flash =
	__ATTR(rear_torch_flash, 0664, flash_show, flash_store);

static struct attribute *s2mpb02_flash_attrs[] = {
	&dev_attr_rear_flash.attr,
	&dev_attr_rear_torch_flash.attr,
	NULL
};
ATTRIBUTE_GROUPS(s2mpb02_flash);

/* A property in whole steps of the chip, 1 to max steps */
static int s2mpb02_led_steps(struct device *dev, const char *prop, u32 step,
			     u32 max_steps, u8 *steps)
{
	u32 val;
	int ret;

	ret = device_property_read_u32(dev, prop, &val);
	if (ret)
		return dev_err_probe(dev, ret, "no %s\n", prop);

	val /= step;
	if (val < 1 || val > max_steps)
		return dev_err_probe(dev, -EINVAL, "%s out of range\n", prop);

	*steps = val;
	return 0;
}

static void s2mpb02_led_off(void *data)
{
	s2mpb02_led_torch(data, 0);
}

static void s2mpb02_flash_dev_remove(void *data)
{
	device_unregister(data);
}

static int s2mpb02_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *flash_dev;
	struct s2mpb02_led *led;
	u8 flash_cur, flash_time;
	unsigned int cur1, time1;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->regmap = dev_get_regmap(dev->parent, NULL);
	if (!led->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = s2mpb02_led_steps(dev, "flash-max-microamp",
				S2MPB02_FLASH_CUR_STEP, S2MPB02_CODE_MAX, &flash_cur);
	if (ret)
		return ret;
	ret = s2mpb02_led_steps(dev, "led-max-microamp", S2MPB02_TORCH_CUR_STEP,
				S2MPB02_CODE_MAX, &led->pin_torch_cur);
	if (ret)
		return ret;
	ret = s2mpb02_led_steps(dev, "flash-max-timeout-us",
				S2MPB02_FLASH_TIME_STEP, S2MPB02_CODE_MAX + 1,
				&flash_time);
	if (ret)
		return ret;
	/* the timer code counts from 0 */
	flash_time--;

	if (!camera_class)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "no /sys/class/camera yet\n");

	ret = devm_mutex_init(dev, &led->lock);
	if (ret)
		return ret;

	/* torch off, flash pins in control, no low-voltage mode */
	ret = regmap_update_bits(led->regmap, S2MPB02_REG_FLED_CTRL1,
				 S2MPB02_FLED_MODE_MASK | S2MPB02_FLED_LV_EN, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to write FLED_CTRL1\n");

	cur1 = FIELD_PREP(S2MPB02_FLASH_CUR_MASK, flash_cur) |
	       FIELD_PREP(S2MPB02_TORCH_CUR_MASK, led->pin_torch_cur);
	time1 = FIELD_PREP(S2MPB02_FLASH_TIME_MASK, flash_time) |
		FIELD_PREP(S2MPB02_TORCH_TIME_MASK, S2MPB02_TORCH_TIME);

	ret = regmap_write(led->regmap, S2MPB02_REG_FLED_CUR1, cur1);
	if (!ret)
		ret = regmap_write(led->regmap, S2MPB02_REG_FLED_TIME1, time1);
	if (!ret)
		ret = regmap_update_bits(led->regmap, S2MPB02_REG_FLED_IRD2,
					 S2MPB02_FLED_ACTIVE_DSCHG,
					 S2MPB02_FLED_ACTIVE_DSCHG);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the flash\n");

	ret = devm_add_action_or_reset(dev, s2mpb02_led_off, led);
	if (ret)
		return ret;

	flash_dev = device_create_with_groups(camera_class, NULL, 0, led,
					      s2mpb02_flash_groups, "flash");
	if (IS_ERR(flash_dev))
		return dev_err_probe(dev, PTR_ERR(flash_dev),
				     "failed to create camera/flash\n");

	ret = devm_add_action_or_reset(dev, s2mpb02_flash_dev_remove,
				       flash_dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, led);

	dev_info(dev, "flash %u mA %u ms, pin torch %u mA (CUR1 %#04x TIME1 %#04x)\n",
		 flash_cur * S2MPB02_FLASH_CUR_STEP / 1000,
		 (flash_time + 1) * S2MPB02_FLASH_TIME_STEP / 1000,
		 led->pin_torch_cur * S2MPB02_TORCH_CUR_STEP / 1000, cur1, time1);
	return 0;
}

/* Torch off at power-off; suspend leaves it as it is, as on stock. */
static void s2mpb02_led_shutdown(struct platform_device *pdev)
{
	struct s2mpb02_led *led = platform_get_drvdata(pdev);

	if (led)
		s2mpb02_led_torch(led, 0);
}

static const struct of_device_id s2mpb02_led_of_match[] = {
	{ .compatible = "samsung,s2mpb02-flash-led" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s2mpb02_led_of_match);

static struct platform_driver s2mpb02_led_driver = {
	.driver = {
		.name = "s2mpb02-flash-led",
		.of_match_table = s2mpb02_led_of_match,
	},
	.probe = s2mpb02_led_probe,
	.shutdown = s2mpb02_led_shutdown,
};
module_platform_driver(s2mpb02_led_driver);

MODULE_DESCRIPTION("Samsung S2MPB02 flash LED driver");
MODULE_LICENSE("GPL");
