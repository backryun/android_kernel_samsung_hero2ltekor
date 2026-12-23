// SPDX-License-Identifier: GPL-2.0
/*
 * Maxim MAX77854 (Samsung Galaxy S7): PMIC address
 *
 * The chip answers on four I2C addresses.  MUIC (0x25), fuel gauge (0x36)
 * and charger (0x69) have drivers and device tree nodes of their own; this
 * is the PMIC address (0x66) with the top-level registers, the haptic
 * driver and the RGB LED.  It provides the regmap and creates the devices
 * for its child nodes.  Nothing is written at probe (Samsung's driver
 * clears the active-discharge bits of SAFEOUT_CTRL there; not done here),
 * and the regmap lets only the registers of the LED and haptic drivers and
 * the interrupt source mask be written.
 *
 * The chip has one interrupt line.  INTSRC here tells which part raised it,
 * INTSRC_MASK gates the parts.  With an interrupt in the device tree this
 * driver is the interrupt controller for the parts: the charger and MUIC
 * drivers hang their own interrupt registers below "charger" and "MUIC", as
 * drivers/mfd/max77705.c does for the MAX77705.  A part nobody asks for
 * stays masked: the fuel gauge's alert and the top-level events (SYSTEM_INT)
 * have no handler.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>

/* SYSTEM_INT clears on read and nobody handles it */
static bool max77854_pmic_readable(struct device *dev, unsigned int reg)
{
	return reg != MAX77854_PMIC_REG_SYSTEM_INT;
}

static bool max77854_pmic_writeable(struct device *dev, unsigned int reg)
{
	/* MAINCTRL1 for the haptic driver's bias enable bit */
	return reg == MAX77854_PMIC_REG_MAINCTRL1 ||
	       reg == MAX77854_PMIC_REG_MCONFIG ||
	       reg == MAX77854_PMIC_REG_INTSRC_MASK ||
	       (reg >= MAX77854_PMIC_REG_LEDEN &&
		reg <= MAX77854_PMIC_REG_LEDBLNK);
}

static const struct regmap_config max77854_pmic_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_PMIC_REG_MAX,
	.readable_reg = max77854_pmic_readable,
	.writeable_reg = max77854_pmic_writeable,
};

/* The interrupt number is the bit in INTSRC; a set bit in the mask gates */
static const struct regmap_irq max77854_irqs[] = {
	REGMAP_IRQ_REG_LINE(MAX77854_IRQ_CHG, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_IRQ_TOP, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_IRQ_FG, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_IRQ_MUIC, 8),
};

static const struct regmap_irq_chip max77854_irq_chip = {
	.name = "max77854",
	.status_base = MAX77854_PMIC_REG_INTSRC,
	.mask_base = MAX77854_PMIC_REG_INTSRC_MASK,
	.num_regs = 1,
	.irqs = max77854_irqs,
	.num_irqs = ARRAY_SIZE(max77854_irqs),
};

/*
 * All four parts get masked here and a part is let through when its driver
 * asks for its interrupt.
 */
static int max77854_irq_init(struct i2c_client *client, struct regmap *map)
{
	struct device *dev = &client->dev;
	struct regmap_irq_chip_data *data;
	unsigned int mask;
	int ret;

	ret = regmap_read(map, MAX77854_PMIC_REG_INTSRC_MASK, &mask);
	if (ret)
		return ret;

	ret = devm_regmap_add_irq_chip(dev, map, client->irq, IRQF_ONESHOT, 0,
				       &max77854_irq_chip, &data);
	if (ret)
		return ret;

	dev_info(dev, "interrupt sources: mask was %#04x\n", mask);
	return 0;
}

static int max77854_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regmap *map;
	unsigned int id, rev;
	int ret;

	map = devm_regmap_init_i2c(client, &max77854_pmic_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, MAX77854_PMIC_REG_PMICID1, &id);
	if (!ret)
		ret = regmap_read(map, MAX77854_PMIC_REG_PMICREV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the PMIC\n");

	dev_info(dev, "id %#x, version %lu revision %lu\n", id,
		 FIELD_GET(MAX77854_PMICREV_VER, rev),
		 FIELD_GET(MAX77854_PMICREV_REV, rev));

	if (client->irq > 0) {
		ret = max77854_irq_init(client, map);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot set the interrupts up\n");
	}

	return devm_of_platform_populate(dev);
}

static const struct of_device_id max77854_of_match[] = {
	{ .compatible = "maxim,max77854" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_of_match);

static struct i2c_driver max77854_driver = {
	.driver = {
		.name = "max77854",
		.of_match_table = max77854_of_match,
	},
	.probe = max77854_probe,
};
module_i2c_driver(max77854_driver);

MODULE_DESCRIPTION("Maxim MAX77854 PMIC address");
MODULE_LICENSE("GPL");
