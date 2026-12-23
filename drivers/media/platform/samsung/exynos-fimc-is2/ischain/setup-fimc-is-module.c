/* linux/arch/arm/mach-exynos/setup-fimc-sensor.c
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * FIMC-IS gpio and clock configuration
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/kernel.h>
#include <linux/types.h>
#include <linux/gpio.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/regulator/consumer.h>
#include <linux/delay.h>
#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#ifdef CONFIG_OF
#include <linux/of_gpio.h>
#endif

#include <linux/pinctrl/consumer.h>

#include <exynos-fimc-is-module.h>
#include "fimc-is-config.h"
#include "fimc-is-supply.h"

static int exynos_fimc_is_module_pin_control(struct device *dev,
	struct pinctrl *pinctrl, struct exynos_sensor_pin *pin_ctrls)
{
	char* name = pin_ctrls->name;
	ulong pin = pin_ctrls->pin;
	u32 delay = pin_ctrls->delay;
	u32 value = pin_ctrls->value;
	u32 voltage = pin_ctrls->voltage;
	enum pin_act act = pin_ctrls->act;
	int ret = 0;

	switch (act) {
	case PIN_NONE:
		usleep_range(delay, delay);
		break;
	case PIN_OUTPUT:
		if (gpio_is_valid(pin)) {
			if (value)
				gpio_request_one(pin, GPIOF_OUT_INIT_HIGH, "CAM_GPIO_OUTPUT_HIGH");
			else
				gpio_request_one(pin, GPIOF_OUT_INIT_LOW, "CAM_GPIO_OUTPUT_LOW");
			usleep_range(delay, delay);
			gpio_free(pin);
		}
		break;
	case PIN_INPUT:
		if (gpio_is_valid(pin)) {
			gpio_request_one(pin, GPIOF_IN, "CAM_GPIO_INPUT");
			gpio_free(pin);
		}
		break;
	case PIN_RESET:
		if (gpio_is_valid(pin)) {
			gpio_request_one(pin, GPIOF_OUT_INIT_HIGH, "CAM_GPIO_RESET");
			usleep_range(1000, 1000);
			gpio_set_value(pin, 0);
			usleep_range(1000, 1000);
			gpio_set_value(pin, 1);
			usleep_range(1000, 1000);
			gpio_free(pin);
		}
		break;
	case PIN_FUNCTION:
		{
			struct pinctrl_state *s = (struct pinctrl_state *)pin;

			ret = pinctrl_select_state(pinctrl, s);
			if (ret < 0) {
				pr_err("pinctrl_select_state(%s) is fail(%d)\n", name, ret);
				return ret;
			}
			usleep_range(delay, delay);
		}
		break;
	case PIN_REGULATOR:
		/*
		 * HERO2: see fimc-is-supply.c. The voltage, where a sequence
		 * has one, is Samsung's (SET_PIN_VOLTAGE in the module files).
		 */
		ret = fimc_is_supply_ctrl(dev, name, value, value ? voltage : 0);
		if (ret)
			return ret;

		usleep_range(delay, delay + 100);
		break;
	default:
		pr_err("unknown act for pin\n");
		break;
	}

	return ret;
}

/*
 * HERO2: the power sequences this kernel runs: the module's normal on and
 * off, the ROM read, and the OIS one (Samsung's OIS_FACTORY: the
 * stabiliser's supplies, its clock and the sensor reset, for reading the
 * stabiliser's status and versions; its factory tests stay refused, see
 * camera_ois_power_store()). The others are not used here (vision mode),
 * or would leave a rail on after the camera is closed (the companion's
 * standby and the sensor retention keep VDDD_RET_1.0V_COMP on at 0.7 V;
 * the vendor code no longer asks for them, see
 * fimc_is_vender_preprocessor_gpio_off_sel()).
 */
static bool exynos_fimc_is_module_sequence_used(u32 scenario, u32 enable)
{
	if (scenario != SENSOR_SCENARIO_NORMAL &&
	    scenario != SENSOR_SCENARIO_READ_ROM &&
	    scenario != SENSOR_SCENARIO_OIS_FACTORY)
		return false;

	return enable == GPIO_SCENARIO_ON || enable == GPIO_SCENARIO_OFF;
}

/*
 * HERO2: every supply a sequence switches on must be one of the camera
 * module rails, at one of Samsung's voltages for it (fimc-is-supply.c).
 * Checked for the whole sequence before its first step, so that a refused
 * sequence switches nothing.
 */
static int exynos_fimc_is_module_sequence_check(struct device *dev,
	u32 scenario, u32 enable, struct exynos_sensor_pin *pins, u32 count)
{
	u32 idx;

	for (idx = 0; idx < count; idx++) {
		if (pins[idx].act != PIN_REGULATOR || !pins[idx].value)
			continue;
		if (fimc_is_supply_check(pins[idx].name, pins[idx].voltage)) {
			pr_err("[@] power sequence %u/%u of %s refused before its first step: step %u (%s, %u uV)\n",
			       scenario, enable, dev_name(dev), idx,
			       pins[idx].name, pins[idx].voltage);
			return -EPERM;
		}
	}

	return 0;
}

static int exynos_fimc_is_module_sequence_run(struct device *dev,
	struct pinctrl *pinctrl, u32 scenario, u32 enable,
	struct exynos_sensor_pin *pins, u32 count)
{
	int ret, first = 0;
	u32 idx;

	/* print configs */
	for (idx = 0; idx < count; ++idx) {
		printk(KERN_DEBUG "[@] pin_ctrl(act(%d), pin(%ld), val(%d), nm(%s)\n",
			pins[idx].act,
			(pins[idx].act == PIN_FUNCTION) ? 0 : pins[idx].pin,
			pins[idx].value,
			pins[idx].name);
	}

	/* do configs */
	for (idx = 0; idx < count; ++idx) {
		ret = exynos_fimc_is_module_pin_control(dev, pinctrl, &pins[idx]);
		if (!ret)
			continue;

		pr_err("[@] exynos_fimc_is_sensor_gpio(%d) is fail(%d)", idx, ret);
		/*
		 * HERO2: an off sequence goes on and switches off all it
		 * can; an on sequence stops here.
		 */
		if (enable != GPIO_SCENARIO_OFF)
			return ret;
		if (!first)
			first = ret;
	}

	return first;
}

int exynos_fimc_is_module_pins_cfg(struct device *dev,
	u32 scenario,
	u32 enable)
{
	int ret = 0;
	u32 idx_max;
	struct pinctrl *pinctrl;
	struct exynos_sensor_pin (*pin_ctrls)[GPIO_SCENARIO_MAX][GPIO_CTRL_MAX];
	struct exynos_platform_fimc_is_module *pdata;

	if (WARN_ON(!dev || !dev->platform_data))
		return -EINVAL;
	if (WARN_ON(enable >= GPIO_SCENARIO_MAX || scenario >= SENSOR_SCENARIO_MAX))
		return -EINVAL;

	if (!exynos_fimc_is_module_sequence_used(scenario, enable)) {
		pr_info("[@] power sequence %u/%u of %s refused: not used on this kernel\n",
			scenario, enable, dev_name(dev));
		return -ENODEV;
	}

	pdata = dev_get_platdata(dev);
	pinctrl = pdata->pinctrl;
	pin_ctrls = pdata->pin_ctrls;
	idx_max = pdata->pinctrl_index[scenario][enable];

	ret = exynos_fimc_is_module_sequence_check(dev, scenario, enable,
						   pin_ctrls[scenario][enable], idx_max);
	if (ret)
		return ret;

	pr_info("[@] power sequence %u/%u of %s: %u steps\n",
		scenario, enable, dev_name(dev), idx_max);

	ret = exynos_fimc_is_module_sequence_run(dev, pinctrl, scenario, enable,
						 pin_ctrls[scenario][enable], idx_max);
	if (!ret) {
		pr_info("[@] power sequence %u/%u of %s: done\n",
			scenario, enable, dev_name(dev));
		return 0;
	}

	pr_err("[@] power sequence %u/%u of %s failed (%d)\n",
	       scenario, enable, dev_name(dev), ret);

	/*
	 * HERO2: a failed on sequence may have switched on part of the
	 * rails, and Samsung's callers then consider the module off and
	 * never run the off sequence: run it here, so that nothing stays on.
	 */
	if (enable == GPIO_SCENARIO_ON) {
		u32 off_max = pdata->pinctrl_index[scenario][GPIO_SCENARIO_OFF];

		pr_err("[@] power sequence %u/%u of %s: running the off sequence\n",
		       scenario, enable, dev_name(dev));
		exynos_fimc_is_module_sequence_run(dev, pinctrl, scenario,
						   GPIO_SCENARIO_OFF,
						   pin_ctrls[scenario][GPIO_SCENARIO_OFF],
						   off_max);
	}

	return ret;
}

static int exynos_fimc_is_module_pin_debug(struct device *dev,
	struct pinctrl *pinctrl, struct exynos_sensor_pin *pin_ctrls)
{
	int ret = 0;
	ulong pin = pin_ctrls->pin;
	char* name = pin_ctrls->name;
	enum pin_act act = pin_ctrls->act;

	switch (act) {
	case PIN_NONE:
		break;
	case PIN_OUTPUT:
	case PIN_INPUT:
	case PIN_RESET:
		if (gpio_is_valid(pin))
			pr_info("[@] pin %s : %d\n", name, gpio_get_value(pin));
		break;
	case PIN_FUNCTION:
		break;
	case PIN_REGULATOR:
		pr_info("[@] %s LDO : %d\n", name, fimc_is_supply_get_voltage(dev, name));
		break;
	default:
		pr_err("unknown act for pin\n");
		break;
	}

	return ret;
}

int exynos_fimc_is_module_pins_dbg(struct device *dev,
	u32 scenario,
	u32 enable)
{
	int ret = 0;
	u32 idx_max, idx;
	struct pinctrl *pinctrl;
	struct exynos_sensor_pin (*pin_ctrls)[GPIO_SCENARIO_MAX][GPIO_CTRL_MAX];
	struct exynos_platform_fimc_is_module *pdata;

	if (WARN_ON(!dev || !dev->platform_data))
		return -EINVAL;
	if (WARN_ON(enable > 1 || scenario >= SENSOR_SCENARIO_MAX))
		return -EINVAL;

	pdata = dev_get_platdata(dev);
	pinctrl = pdata->pinctrl;
	pin_ctrls = pdata->pin_ctrls;
	idx_max = pdata->pinctrl_index[scenario][enable];

	/* print configs */
	for (idx = 0; idx < idx_max; ++idx) {
		printk(KERN_DEBUG "[@] pin_ctrl(act(%d), pin(%ld), val(%d), nm(%s)\n",
			pin_ctrls[scenario][enable][idx].act,
			(pin_ctrls[scenario][enable][idx].act == PIN_FUNCTION) ? 0 : pin_ctrls[scenario][enable][idx].pin,
			pin_ctrls[scenario][enable][idx].value,
			pin_ctrls[scenario][enable][idx].name);
	}

	/* do configs */
	for (idx = 0; idx < idx_max; ++idx) {
		ret = exynos_fimc_is_module_pin_debug(dev, pinctrl, &pin_ctrls[scenario][enable][idx]);
		if (ret) {
			pr_err("[@] exynos_fimc_is_sensor_gpio(%d) is fail(%d)", idx, ret);
			goto p_err;
		}
	}

p_err:
	return ret;
}
