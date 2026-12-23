// SPDX-License-Identifier: GPL-2.0
/*
 * Maxim MAX77854: RGB notification LED (four current sinks)
 *
 * Registers and LED order from Samsung's drivers/leds/leds-max77854-rgb.c
 * (SM-G935 3.18 kernel).  Nothing is written until user space sets a
 * brightness: the LED stays as the boot loader left it.
 *
 * Samsung's driver never drives the sinks anywhere near full scale: its
 * "normal power mode" current is 10 steps, scaled per colour by ratios from
 * the device tree (red 100 %, green 40 %, blue 210 %).  The same full-scale
 * values are used here, so brightness 255 is what the stock software shows
 * and nothing beyond it can be requested.
 */

#include <linux/leds.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define MAX77854_NUM_LEDS	4

struct max77854_led {
	struct led_classdev cdev;
	struct regmap *map;
	unsigned int index;
	unsigned int full_scale;
};

static const struct {
	const char *name;
	unsigned int full_scale;	/* LEDxBRT value for brightness 255 */
} max77854_leds[MAX77854_NUM_LEDS] = {
	{ "led_w", 10 },
	{ "led_r", 10 },
	{ "led_g", 4 },
	{ "led_b", 21 },
};

static int max77854_led_set(struct led_classdev *cdev,
			    enum led_brightness brightness)
{
	struct max77854_led *led = container_of(cdev, struct max77854_led, cdev);
	unsigned int shift = 2 * led->index;
	int ret;

	if (brightness == LED_OFF)
		return regmap_update_bits(led->map, MAX77854_PMIC_REG_LEDEN,
					  MAX77854_LEDEN_MASK << shift,
					  MAX77854_LEDEN_OFF << shift);

	ret = regmap_write(led->map, MAX77854_PMIC_REG_LED0BRT + led->index,
			   DIV_ROUND_UP(brightness * led->full_scale, LED_FULL));
	if (ret)
		return ret;

	return regmap_update_bits(led->map, MAX77854_PMIC_REG_LEDEN,
				  MAX77854_LEDEN_MASK << shift,
				  MAX77854_LEDEN_ON << shift);
}

static int max77854_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct max77854_led *leds;
	struct regmap *map;
	unsigned int i;
	int ret;

	map = dev_get_regmap(dev->parent, NULL);
	if (!map)
		return -ENODEV;

	leds = devm_kcalloc(dev, MAX77854_NUM_LEDS, sizeof(*leds), GFP_KERNEL);
	if (!leds)
		return -ENOMEM;

	for (i = 0; i < MAX77854_NUM_LEDS; i++) {
		struct max77854_led *led = &leds[i];

		led->map = map;
		led->index = i;
		led->full_scale = max77854_leds[i].full_scale;
		led->cdev.name = max77854_leds[i].name;
		led->cdev.max_brightness = LED_FULL;
		led->cdev.brightness_set_blocking = max77854_led_set;

		ret = devm_led_classdev_register(dev, &led->cdev);
		if (ret)
			return dev_err_probe(dev, ret, "cannot register %s\n",
					     led->cdev.name);
	}

	return 0;
}

static const struct of_device_id max77854_led_of_match[] = {
	{ .compatible = "maxim,max77854-rgb" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_led_of_match);

static struct platform_driver max77854_led_driver = {
	.driver = {
		.name = "max77854-rgb",
		.of_match_table = max77854_led_of_match,
	},
	.probe = max77854_led_probe,
};
module_platform_driver(max77854_led_driver);

MODULE_DESCRIPTION("Maxim MAX77854 RGB LED");
MODULE_LICENSE("GPL");
