// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Regulator driver for the Samsung S2MPB02 sub-PMIC (camera and touch key
 * rails on the Galaxy S7 family).
 *
 * Register layout and voltage tables are taken from Samsung's s2mpb02 MFD
 * and regulator drivers (Copyright (C) 2014 Samsung Electronics).  The flash
 * LED is a child node with its own driver (leds-s2mpb02) on this regmap.  The
 * interrupt of the chip is not handled.
 */

#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#define S2MPB02_REG_ID			0x00
#define S2MPB02_REG_INT1		0x01
#define S2MPB02_REG_INT1M		0x02
#define S2MPB02_REG_ST1			0x03
#define S2MPB02_REG_CTRL		0x04
#define S2MPB02_REG_BBEN_DBT		0x09
#define S2MPB02_REG_B1CTRL1		0x0b
#define S2MPB02_REG_B1CTRL2		0x0c
#define S2MPB02_REG_B2CTRL1		0x0d
#define S2MPB02_REG_B2CTRL2		0x0e
#define S2MPB02_REG_BB1CTRL1		0x0f
#define S2MPB02_REG_BB1CTRL2		0x10
#define S2MPB02_REG_BUCK_RAMP		0x11
/* 0x12 - 0x1d: flash LED and boost control, leds-s2mpb02 */
#define S2MPB02_REG_BST_CTRL2		0x1d
#define S2MPB02_REG_L1CTRL		0x1e
#define S2MPB02_REG_LDO_DSCH3		0x32

#define S2MPB02_LDO_VSEL_MASK		0x7f
#define S2MPB02_LDO_ENABLE_MASK		0x80
#define S2MPB02_BUCK_VSEL_MASK		0xff
#define S2MPB02_BUCK_ENABLE_MASK	0xc0

#define S2MPB02_LDO_MIN			600000
#define S2MPB02_LDO_STEP1		12500
#define S2MPB02_LDO_STEP2		25000
#define S2MPB02_BUCK_MIN		400000
#define S2MPB02_BUCK_STEP		6250
#define S2MPB02_BB_MIN			2600000
#define S2MPB02_BB_STEP			12500

#define S2MPB02_RAMP_DELAY		12000	/* uV/us */
#define S2MPB02_ENABLE_TIME_LDO		180
#define S2MPB02_ENABLE_TIME_BUCK	100
#define S2MPB02_ENABLE_TIME_BB		210

enum {
	S2MPB02_LDO1,
	S2MPB02_LDO2,
	S2MPB02_LDO3,
	S2MPB02_LDO4,
	S2MPB02_LDO5,
	S2MPB02_LDO6,
	S2MPB02_LDO7,
	S2MPB02_LDO8,
	S2MPB02_LDO9,
	S2MPB02_LDO10,
	S2MPB02_LDO11,
	S2MPB02_LDO12,
	S2MPB02_LDO13,
	S2MPB02_LDO14,
	S2MPB02_LDO15,
	S2MPB02_LDO16,
	S2MPB02_LDO17,
	S2MPB02_LDO18,
	S2MPB02_BUCK1,
	S2MPB02_BUCK2,
	S2MPB02_BB,
	S2MPB02_NUM_REGULATORS,
};

/*
 * A buck counts as on with any of its two mode bits set, and is switched on
 * by setting both, as in Samsung's driver.
 */
static const struct regulator_ops s2mpb02_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

#define S2MPB02_LDO(_num, _step)					\
[S2MPB02_LDO##_num] = {							\
	.name		= "ldo" #_num,					\
	.of_match	= of_match_ptr("ldo" #_num),			\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= S2MPB02_LDO##_num,				\
	.ops		= &s2mpb02_ops,					\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= S2MPB02_LDO_MIN,				\
	.uV_step	= _step,					\
	.n_voltages	= S2MPB02_LDO_VSEL_MASK + 1,			\
	.vsel_reg	= S2MPB02_REG_L1CTRL + (_num) - 1,		\
	.vsel_mask	= S2MPB02_LDO_VSEL_MASK,			\
	.enable_reg	= S2MPB02_REG_L1CTRL + (_num) - 1,		\
	.enable_mask	= S2MPB02_LDO_ENABLE_MASK,			\
	.enable_time	= S2MPB02_ENABLE_TIME_LDO,			\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

#define S2MPB02_BUCK(_id, _name, _min, _step, _ctrl1, _time)		\
[_id] = {								\
	.name		= _name,					\
	.of_match	= of_match_ptr(_name),				\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= _id,						\
	.ops		= &s2mpb02_ops,					\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= _min,						\
	.uV_step	= _step,					\
	.n_voltages	= S2MPB02_BUCK_VSEL_MASK + 1,			\
	.vsel_reg	= (_ctrl1) + 1,					\
	.vsel_mask	= S2MPB02_BUCK_VSEL_MASK,			\
	.enable_reg	= _ctrl1,					\
	.enable_mask	= S2MPB02_BUCK_ENABLE_MASK,			\
	.enable_time	= _time,					\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

static const struct regulator_desc s2mpb02_regulators[] = {
	S2MPB02_LDO(1, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(2, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(3, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(4, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(5, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(6, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(7, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(8, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(9, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(10, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(11, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(12, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(13, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(14, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(15, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(16, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(17, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(18, S2MPB02_LDO_STEP2),
	S2MPB02_BUCK(S2MPB02_BUCK1, "buck1", S2MPB02_BUCK_MIN,
		     S2MPB02_BUCK_STEP, S2MPB02_REG_B1CTRL1,
		     S2MPB02_ENABLE_TIME_BUCK),
	S2MPB02_BUCK(S2MPB02_BUCK2, "buck2", S2MPB02_BUCK_MIN,
		     S2MPB02_BUCK_STEP, S2MPB02_REG_B2CTRL1,
		     S2MPB02_ENABLE_TIME_BUCK),
	S2MPB02_BUCK(S2MPB02_BB, "bb", S2MPB02_BB_MIN,
		     S2MPB02_BB_STEP, S2MPB02_REG_BB1CTRL1,
		     S2MPB02_ENABLE_TIME_BB),
};

/*
 * The interrupt source register presumably clears when read (as on Samsung's
 * other PMICs): keep debugfs register dumps away from it.
 */
static bool s2mpb02_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == S2MPB02_REG_INT1;
}

static const struct regmap_config s2mpb02_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = S2MPB02_REG_LDO_DSCH3,
	.precious_reg = s2mpb02_precious_reg,
};

static int s2mpb02_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int id, bst, val;
	bool keep;
	int i, ret;

	regmap = devm_regmap_init_i2c(client, &s2mpb02_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "failed to set up the register map\n");

	ret = regmap_read(regmap, S2MPB02_REG_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip ID\n");

	/* Samsung's driver tells chip revisions apart by this register. */
	ret = regmap_read(regmap, S2MPB02_REG_BST_CTRL2, &bst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read BST_CTRL2\n");

	dev_info(dev, "S2MPB02 ID %#04x, BST_CTRL2 %#04x\n", id, bst);

	/*
	 * Bring-up aid: rails that the boot loader left on stay on until the
	 * board describes them.  Marking them always-on in the device tree
	 * would also switch on a rail that turns out to be off, and leaving
	 * them unmarked gets them switched off by the regulator core's late
	 * cleanup.  A rail whose voltage the board gives is described: it is
	 * left to the regulator core and its consumers like on any board, so
	 * it is switched off when nothing uses it.  This only reads the
	 * enable registers.
	 */
	keep = device_property_read_bool(dev, "hero2,keep-boot-state");

	config.dev = dev;
	config.regmap = regmap;

	for (i = 0; i < ARRAY_SIZE(s2mpb02_regulators); i++) {
		const struct regulator_desc *desc = &s2mpb02_regulators[i];

		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     desc->name);

		if (!keep)
			continue;

		ret = regmap_read(regmap, desc->enable_reg, &val);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read the state of %s\n",
					     desc->name);

		if (!(val & desc->enable_mask))
			continue;

		if (rdev->constraints &&
		    (rdev->constraints->min_uV || rdev->constraints->max_uV)) {
			dev_info(dev, "%s is on (%#04x), described: not kept\n",
				 desc->name, val);
			continue;
		}

		dev_info(dev, "%s is on (%#04x), kept\n", desc->name, val);
		if (rdev->constraints)
			rdev->constraints->always_on = true;
	}

	/* the flash LED */
	return devm_of_platform_populate(dev);
}

static const struct of_device_id s2mpb02_of_match[] = {
	{ .compatible = "samsung,s2mpb02" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s2mpb02_of_match);

static const struct i2c_device_id s2mpb02_id[] = {
	{ "s2mpb02" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, s2mpb02_id);

static struct i2c_driver s2mpb02_driver = {
	.driver = {
		.name = "s2mpb02-regulator",
		.of_match_table = s2mpb02_of_match,
	},
	.probe = s2mpb02_probe,
	.id_table = s2mpb02_id,
};
module_i2c_driver(s2mpb02_driver);

MODULE_DESCRIPTION("Samsung S2MPB02 sub-PMIC regulator driver");
MODULE_LICENSE("GPL");
