// SPDX-License-Identifier: GPL-2.0
/*
 * Supplies of the camera modules.
 *
 * Samsung's power sequences switch a supply with regulator_get(),
 * regulator_enable() and regulator_put(), and switch it off later through a
 * second regulator_get(): on their kernel the enable count belongs to the
 * regulator. On this kernel it belongs to the consumer handle, a handle must
 * not be put while it holds an enable, and a fresh handle cannot disable
 * what another one enabled. So one handle per supply name is kept here for
 * the life of the driver, with the state this driver gave it; all code of
 * the driver that switches a supply goes through it, whatever device it
 * passes. The names are the regulators' names (regulator-name), as in
 * Samsung's device tree: the regulator core finds a regulator by its name
 * when the device has no "<name>-supply" property.
 *
 * Every switch is logged with one line. No voltage is chosen here: the
 * callers pass what Samsung's sequences contain, and only the rails and
 * voltages of the table below are accepted.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "fimc-is-config.h"
#include "fimc-is-supply.h"
#include "exynos-fimc-is.h"

struct fimc_is_supply {
	struct list_head list;
	const char *name;
	struct regulator *regulator;
	bool on;
};

static LIST_HEAD(fimc_is_supplies);
static DEFINE_MUTEX(fimc_is_supply_lock);

/*
 * The supplies this driver may switch on: the rails of the camera modules
 * on the S2MPB02, by their regulator names, and the voltages it may set on
 * them. Approved by the user on 2026-12-08 at Samsung's values, switched on
 * only while a camera module is powered.
 *
 * A rail without voltages here has the fixed voltage of Samsung's board
 * device tree (revision 9, s2mpb02_pmic@59), which the board gives as well;
 * nothing sets it. The voltages of the others are those of Samsung's code
 * as built here: the power sequences of the module files (SET_PIN_VOLTAGE,
 * fimc-is-module-imx260.c, -4e6-c2.c) and, for the companion core, the
 * default and the power bin table (fimc-is-companion.h
 * COMP_DEFAULT_VOUT_VAL, fimc-is-pmic.c vout_tables for the C3). The S5K2L1
 * module's 2.95 V on VDDA_2.9V_CAM is not here: this unit has an IMX260,
 * and a sequence asking for it is refused before its first step.
 */
struct fimc_is_supply_rail {
	const char *name;
	const char *regulator;
	int uV[6];		/* 0-terminated; none: fixed by the board */
};

static const struct fimc_is_supply_rail fimc_is_supply_rails[] = {
	{ "VDDD_CORE_0.8V_COMP",  "buck2",
	  { 700000, 725000, 750000, 775000, 800000, 825000 } },
	{ "VDDD_NORET_0.9V_COMP", "ldo1" },
	{ "VDDD_CORE_1.0V_COMP",  "ldo2" },
	{ "VDDD_1.2V_CAM",        "ldo3", { 1050000 } },
	{ "VDDD_RET_1.0V_COMP",   "ldo4", { 700000, 1000000, 1050000 } },
	{ "VDDD_1.2V_VT",         "ldo5" },
	{ "VDDIO_1.8V_VT",        "ldo6" },
	{ "VDDIO_1.8V_CAM",       "ldo7" },
	{ "VDDIO_1.8V_COMP",      "ldo8" },
	{ "VDDA_1.8V_COMP",       "ldo9" },
	{ "VDDA_1.8V_CAM",        "ldo10" },
	{ "VDDA_2.9V_CAM",        "ldo11", { 1200000, 2875000 } },
	{ "VDDAF_2.8V_CAM",       "ldo12" },
	{ "VDDA_2.9V_VT",         "ldo13" },
	{ "OIS_VM_2.8V",          "ldo14" },
	{ "OIS_VDD_2.8V",         "ldo15" },
	{ "OIS_VDD_1.8V",         "ldo17" },
};

static const struct fimc_is_supply_rail *fimc_is_supply_rail_find(const char *name)
{
	int i;

	if (!name)
		return NULL;

	for (i = 0; i < ARRAY_SIZE(fimc_is_supply_rails); i++)
		if (!strcmp(fimc_is_supply_rails[i].name, name))
			return &fimc_is_supply_rails[i];

	return NULL;
}

/**
 * fimc_is_supply_check - whether a supply may be switched on, or set
 * @name: the name of the regulator
 * @uV: the voltage asked for, 0 for none
 *
 * Returns 0 when @name is one of the camera module rails and @uV is 0 or
 * one of its voltages, -EPERM otherwise (with one line saying why).
 */
int fimc_is_supply_check(const char *name, int uV)
{
	const struct fimc_is_supply_rail *rail = fimc_is_supply_rail_find(name);
	int i;

	if (!rail) {
		pr_err("[@][SUPPLY] %s: not a camera module rail\n",
		       name ? name : "(null)");
		return -EPERM;
	}

	if (uV <= 0)
		return 0;

	for (i = 0; i < ARRAY_SIZE(rail->uV) && rail->uV[i]; i++)
		if (rail->uV[i] == uV)
			return 0;

	pr_err("[@][SUPPLY] %s: %d uV is not one of Samsung's values for it\n",
	       name, uV);
	return -EPERM;
}

/* the camera module rails, for the module power test */
int fimc_is_supply_rails_count(void)
{
	return ARRAY_SIZE(fimc_is_supply_rails);
}

const char *fimc_is_supply_rail_name(int i, const char **regulator)
{
	if (i < 0 || i >= ARRAY_SIZE(fimc_is_supply_rails))
		return NULL;
	if (regulator)
		*regulator = fimc_is_supply_rails[i].regulator;
	return fimc_is_supply_rails[i].name;
}

/* fimc_is_supply_lock is held */
static struct fimc_is_supply *fimc_is_supply_find(struct device *dev, const char *name)
{
	struct fimc_is_supply *supply;
	struct regulator *regulator;

	if (!name)
		return ERR_PTR(-EINVAL);

	list_for_each_entry(supply, &fimc_is_supplies, list)
		if (!strcmp(supply->name, name))
			return supply;

	/* Samsung's companion code asks without a device */
	regulator = regulator_get(dev ? dev : fimc_is_dev, name);
	if (IS_ERR(regulator))
		return ERR_CAST(regulator);

	supply = kzalloc(sizeof(*supply), GFP_KERNEL);
	if (supply)
		supply->name = kstrdup(name, GFP_KERNEL);
	if (!supply || !supply->name) {
		kfree(supply);
		regulator_put(regulator);
		return ERR_PTR(-ENOMEM);
	}

	supply->regulator = regulator;
	list_add_tail(&supply->list, &fimc_is_supplies);

	return supply;
}

/**
 * fimc_is_supply_ctrl - switch a supply of a camera module
 * @dev: the device the request is made for
 * @name: the name of the regulator
 * @on: on or off
 * @uV: the voltage to set before switching on, 0 to leave it as it is
 *
 * A supply that this driver already switched on is not switched on again,
 * and one that it did not switch on is not switched off, as in Samsung's
 * sequences. When the voltage cannot be set the supply is not switched on.
 */
int fimc_is_supply_ctrl(struct device *dev, const char *name, bool on, int uV)
{
	struct fimc_is_supply *supply;
	int ret = 0;

	if (on && fimc_is_supply_check(name, uV)) {
		pr_err("[@][SUPPLY] %s: not switched on\n",
		       name ? name : "(null)");
		return -EPERM;
	}

	mutex_lock(&fimc_is_supply_lock);

	supply = fimc_is_supply_find(dev, name);
	if (IS_ERR(supply)) {
		ret = PTR_ERR(supply);
		pr_err("[@][SUPPLY] %s: regulator_get fail(%d)\n", name ? name : "(null)", ret);
		goto out;
	}

	if (on) {
		if (uV > 0) {
			ret = regulator_set_voltage(supply->regulator, uV, uV);
			if (ret) {
				pr_err("[@][SUPPLY] %s: regulator_set_voltage(%d uV) fail(%d), not switched on\n",
				       name, uV, ret);
				goto out;
			}
		}

		if (supply->on) {
			if (uV > 0)
				pr_info("[@][SUPPLY] %s: already on, now %d uV\n", name,
					regulator_get_voltage(supply->regulator));
			else
				pr_info("[@][SUPPLY] %s: already on\n", name);
			goto out;
		}

		ret = regulator_enable(supply->regulator);
		if (ret) {
			pr_err("[@][SUPPLY] %s: regulator_enable fail(%d)\n", name, ret);
			goto out;
		}

		supply->on = true;
		pr_info("[@][SUPPLY] %s: on, %d uV\n", name,
			regulator_get_voltage(supply->regulator));
	} else {
		if (!supply->on) {
			pr_info("[@][SUPPLY] %s: already off\n", name);
			goto out;
		}

		ret = regulator_disable(supply->regulator);
		if (ret) {
			pr_err("[@][SUPPLY] %s: regulator_disable fail(%d)\n", name, ret);
			goto out;
		}

		supply->on = false;
		pr_info("[@][SUPPLY] %s: off\n", name);
	}

out:
	mutex_unlock(&fimc_is_supply_lock);

	return ret;
}

/* sets the voltage of a supply without switching it */
int fimc_is_supply_set_voltage(struct device *dev, const char *name, int uV)
{
	struct fimc_is_supply *supply;
	int ret;

	if (uV <= 0)
		return -EINVAL;

	if (fimc_is_supply_check(name, uV)) {
		pr_err("[@][SUPPLY] %s: voltage not set\n", name ? name : "(null)");
		return -EPERM;
	}

	mutex_lock(&fimc_is_supply_lock);

	supply = fimc_is_supply_find(dev, name);
	if (IS_ERR(supply)) {
		ret = PTR_ERR(supply);
		pr_err("[@][SUPPLY] %s: regulator_get fail(%d)\n", name ? name : "(null)", ret);
		goto out;
	}

	ret = regulator_set_voltage(supply->regulator, uV, uV);
	if (ret)
		pr_err("[@][SUPPLY] %s: regulator_set_voltage(%d uV) fail(%d)\n", name, uV, ret);
	else
		pr_info("[@][SUPPLY] %s: %d uV\n", name, uV);

out:
	mutex_unlock(&fimc_is_supply_lock);

	return ret;
}

/*
 * Whether the regulator is on, for whatever reason: 1, 0 or an error. As in
 * Samsung's code this is the state of the regulator, not of this driver's
 * request.
 */
int fimc_is_supply_is_enabled(struct device *dev, const char *name)
{
	struct fimc_is_supply *supply;
	int ret;

	mutex_lock(&fimc_is_supply_lock);

	supply = fimc_is_supply_find(dev, name);
	if (IS_ERR(supply))
		ret = PTR_ERR(supply);
	else
		ret = regulator_is_enabled(supply->regulator);

	mutex_unlock(&fimc_is_supply_lock);

	return ret;
}

/* the voltage of a supply that is on, 0 when it is off, or an error */
int fimc_is_supply_get_voltage(struct device *dev, const char *name)
{
	struct fimc_is_supply *supply;
	int ret;

	mutex_lock(&fimc_is_supply_lock);

	supply = fimc_is_supply_find(dev, name);
	if (IS_ERR(supply))
		ret = PTR_ERR(supply);
	else if (regulator_is_enabled(supply->regulator) > 0)
		ret = regulator_get_voltage(supply->regulator);
	else
		ret = 0;

	mutex_unlock(&fimc_is_supply_lock);

	return ret;
}

/* the voltage the regulator is set to, on or off, or an error */
int fimc_is_supply_get_uV(struct device *dev, const char *name)
{
	struct fimc_is_supply *supply;
	int ret;

	mutex_lock(&fimc_is_supply_lock);

	supply = fimc_is_supply_find(dev, name);
	if (IS_ERR(supply))
		ret = PTR_ERR(supply);
	else
		ret = regulator_get_voltage(supply->regulator);

	mutex_unlock(&fimc_is_supply_lock);

	return ret;
}
