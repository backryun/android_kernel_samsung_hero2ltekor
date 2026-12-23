/*
 * Samsung Exynos SoC series FIMC-IS2 driver
 *
 * exynos fimc-is2 video functions
 *
 * Copyright (c) 2015 Samsung Electronics Co., Ltd
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/module.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#include "fimc-is-config.h"
#include "fimc-is-type.h"
#include "fimc-is-regs.h"
#include "fimc-is-device-sensor.h"
#include "fimc-is-device-ischain.h"

#define PMU_CAM0_REG_OFFSET 0x4020
#define PMU_CAM1_REG_OFFSET 0x40A0
#define PMU_ISP0_REG_OFFSET 0x4140
#define PMU_ISP1_REG_OFFSET 0x4160
#define PMU_ARM_REG_OFFSET 0x2580	/* A7IS_CONFIGURATION, the ISP core */

/* A7IS_CONFIGURATION / _STATUS bit 0: power; A7IS_OPTION bit 15: enable */
#define PMU_ARM_STATUS		(PMU_ARM_REG_OFFSET + 0x4)
#define PMU_ARM_OPTION		(PMU_ARM_REG_OFFSET + 0x8)
#define PMU_ARM_OPTION_ENABLE	BIT(15)

/*
 * HERO2: the four camera power domains (CAM0, CAM1, ISP0, ISP1) are switched
 * by the power domain driver through the "power-domains" of the devices and
 * runtime PM. Samsung's own switching of them (PMU CONFIGURATION and OPTION
 * registers, the !CONFIG_PM branches) is removed; what is left here reads
 * the STATUS registers to check what the power domain driver did, and
 * switches the ISP core (A5) itself. The PMU is the syscon of the mainline
 * device tree; exynos_get_pmu_regmap() has no Exynos 8890 entry.
 */
static struct regmap *fimc_is_pmu_regmap(void)
{
	static struct regmap *pmu;
	struct regmap *map;

	if (pmu)
		return pmu;

	map = syscon_regmap_lookup_by_compatible("samsung,exynos8890-pmu");
	if (IS_ERR(map)) {
		pr_err("[@]no PMU regmap (%ld), power state is not checked\n", PTR_ERR(map));
		return NULL;
	}

	pmu = map;

	return pmu;
}

/* A7IS_OPTION as it was before this driver set the enable bit */
static u32 fimc_is_a5_option;
static bool fimc_is_a5_option_saved;

void fimc_is_ischain_a5_state(const char *when)
{
	struct regmap *pmu = fimc_is_pmu_regmap();
	unsigned int conf = 0, state = 0, option = 0;

	if (!pmu)
		return;

	regmap_read(pmu, PMU_ARM_REG_OFFSET, &conf);
	regmap_read(pmu, PMU_ARM_STATUS, &state);
	regmap_read(pmu, PMU_ARM_OPTION, &option);
	info("A5 %s: CONFIGURATION %#x STATUS %#x OPTION %#x\n", when, conf,
	     state, option);
}

/* HERO2: a PMU register, for the test hooks; 0 or an error */
int fimc_is_pmu_read(unsigned int offset, unsigned int *val)
{
	struct regmap *pmu = fimc_is_pmu_regmap();

	*val = 0;
	if (!pmu)
		return -ENODEV;

	return regmap_read(pmu, offset, val);
}

/* 1: the state was read, 0: it cannot be read */
static int fimc_is_pmu_domain_state(unsigned int offset, unsigned int *state)
{
	struct regmap *pmu = fimc_is_pmu_regmap();

	*state = 0;
	if (!pmu || regmap_read(pmu, offset + 0x4, state))
		return 0;

	return 1;
}

static int fimc_is_pmu_domain_wait(unsigned int offset, bool on, const char *name)
{
	unsigned int state;
	u32 timeout = 1000;

	do {
		if (!fimc_is_pmu_domain_state(offset, &state))
			return 0;

		if ((state & 0xF) == (on ? 0xF : 0x0))
			return 0;

		usleep_range(1000, 1100);
	} while (--timeout);

	err("%s power %s fail(0x%08x)", name, on ? "up" : "down", state);

	return -ETIME;
}

int fimc_is_sensor_runtime_suspend_pre(struct device *dev)
{
	int ret = 0;
	struct platform_device *pdev = to_platform_device(dev);
	struct fimc_is_device_sensor *device;
	unsigned int state;

	device = (struct fimc_is_device_sensor *)platform_get_drvdata(pdev);
	if (!device) {
		err("device is NULL");
		goto p_err;
	}

	if (device->instance == 0) {
		if (!fimc_is_pmu_domain_state(PMU_CAM0_REG_OFFSET, &state)) {
			warn("Couldn't get CAM0 PMU STATE register\n");
		} else if ((state & 0xF) != 0xF) {
			err("CAM0 power is not on(0x%08x)\n", state);
			ret = -EINVAL;
			goto p_err;
		}
	} else {
		if (!fimc_is_pmu_domain_state(PMU_CAM1_REG_OFFSET, &state)) {
			warn("Couldn't get CAM1 PMU STATE register\n");
		} else if ((state & 0xF) != 0xF) {
			err("CAM1 power is not on(0x%08x)\n", state);
			ret = -EINVAL;
			goto p_err;
		}
	}

p_err:
	return ret;
}

int fimc_is_sensor_runtime_resume_pre(struct device *dev)
{
	struct platform_device *pdev = to_platform_device(dev);

	if (!platform_get_drvdata(pdev))
		err("device is NULL");

	return 0;
}

int fimc_is_ischain_runtime_suspend_post(struct device *dev)
{
	return 0;
}

int fimc_is_ischain_runtime_resume_pre(struct device *dev)
{
	int ret;

	ret = fimc_is_pmu_domain_wait(PMU_CAM1_REG_OFFSET, true, "CAM1");
	if (ret)
		return ret;

	ret = fimc_is_pmu_domain_wait(PMU_ISP0_REG_OFFSET, true, "ISP0");
	if (ret)
		return ret;

	return fimc_is_pmu_domain_wait(PMU_ISP1_REG_OFFSET, true, "ISP1");
}

/*
 * Power on the ISP core ("A5"): PMU A7IS_CONFIGURATION (0x2580) bit 0,
 * A7IS_OPTION (0x2588) bit 15 "enable", status in A7IS_STATUS (0x2584)
 * bit 0. Samsung's sequence; called from fimc_is_ischain_power() only.
 */
int fimc_is_ischain_runtime_resume_post(struct device *dev)
{
	int ret = 0;
	u32 timeout;
	unsigned int state, option;
	struct regmap *pmu;

	pmu = fimc_is_pmu_regmap();
	if (!pmu)
		return -ENODEV;

	fimc_is_ischain_a5_state("before power on");
	if (!fimc_is_a5_option_saved && !regmap_read(pmu, PMU_ARM_OPTION, &option)) {
		fimc_is_a5_option = option;
		fimc_is_a5_option_saved = true;
	}

	/* check power off */
	timeout = 1000;
	do {
		regmap_read(pmu, PMU_ARM_STATUS, &state);
		if (state & 0x1) {
			warn("A5 is not power off");
			regmap_update_bits(pmu, PMU_ARM_REG_OFFSET, 0x1, 0x0);
			udelay(1);
		} else {
			break;
		}
	} while (--timeout);

	if (!timeout) {
		err("A5 power off failed");
		ret = -EINVAL;
		goto p_err;
	}

	/* A5 power on*/
	regmap_update_bits(pmu, PMU_ARM_REG_OFFSET, 0x1, 0x1);

	/* A5 Enable */
	regmap_update_bits(pmu, PMU_ARM_OPTION, PMU_ARM_OPTION_ENABLE,
			   PMU_ARM_OPTION_ENABLE);

	/* check power on */
	timeout = 1000;
	do {
		regmap_read(pmu, PMU_ARM_STATUS, &state);
		if ((state & 0x1) == 0x1)
			break;

		udelay(1);
	} while (--timeout);

	if (!timeout) {
		err("A5 power on failed(0x%08x)", state);
		ret = -EINVAL;
		goto p_err;
	}

	info("A5 power on (0x%08x)\n", state);

p_err:
	return ret;
}

/*
 * HERO2: power the ISP core off again: A7IS_CONFIGURATION bit 0 cleared and
 * A7IS_STATUS polled, as Samsung's fimc_is_ischain_runtime_resume_post()
 * does with a core it finds on, then the enable bit of A7IS_OPTION put back
 * as it was before the power on (Samsung's pwrcal clears it, bits 17..15,
 * before the CAM1 domain goes off: cam1_prev() in S5E8890-pmu.c). The
 * firmware is in WFI after HIC_POWER_DOWN; the PMU waits for that.
 */
int fimc_is_ischain_a5_power_off(struct device *dev)
{
	struct regmap *pmu = fimc_is_pmu_regmap();
	unsigned int state = 0;
	u32 timeout;

	if (!pmu)
		return -ENODEV;

	regmap_read(pmu, PMU_ARM_STATUS, &state);
	if (state & 0x1) {
		regmap_update_bits(pmu, PMU_ARM_REG_OFFSET, 0x1, 0x0);

		timeout = 10000;
		do {
			regmap_read(pmu, PMU_ARM_STATUS, &state);
			if (!(state & 0x1))
				break;

			udelay(1);
		} while (--timeout);

		if (!timeout) {
			err("A5 power off failed(0x%08x): A7IS_OPTION left as it is", state);
			fimc_is_ischain_a5_state("after the failed power off");
			return -ETIMEDOUT;
		}
	}

	if (fimc_is_a5_option_saved) {
		regmap_update_bits(pmu, PMU_ARM_OPTION, PMU_ARM_OPTION_ENABLE,
				   fimc_is_a5_option & PMU_ARM_OPTION_ENABLE);
		fimc_is_a5_option_saved = false;
	}

	fimc_is_ischain_a5_state("power off");

	return 0;
}

/*
 * After the last camera resource is put. Samsung waits up to a second for
 * each of the four domains to be off, because its pwrcal switches them off
 * with the last runtime PM reference. Here genpd decides, and it keeps
 * them on while anything else in them is in use or while the power domain
 * driver is told to keep them on (exynos_pm_domains.<dom>_keep). Their
 * state is only reported.
 */
int fimc_is_runtime_suspend_post(struct device *dev)
{
	unsigned int cam0, cam1, isp0, isp1;

	if (!fimc_is_pmu_domain_state(PMU_CAM0_REG_OFFSET, &cam0) ||
	    !fimc_is_pmu_domain_state(PMU_CAM1_REG_OFFSET, &cam1) ||
	    !fimc_is_pmu_domain_state(PMU_ISP0_REG_OFFSET, &isp0) ||
	    !fimc_is_pmu_domain_state(PMU_ISP1_REG_OFFSET, &isp1))
		return 0;

	info("power domains now: CAM0 %#x CAM1 %#x ISP0 %#x ISP1 %#x (STATUS)\n",
	     cam0, cam1, isp0, isp1);

	return 0;
}
