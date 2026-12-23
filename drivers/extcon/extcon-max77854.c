// SPDX-License-Identifier: GPL-2.0
/*
 * Maxim MAX77854 MUIC: USB data path at boot, interrupts
 *
 * Minimal on purpose. The chip switches D+/D- to the USB controller by
 * itself when a cable is plugged in, but the boot loader of the Galaxy S7
 * hands over with the switches open, so a cable that is already there never
 * enumerates. Close the path at probe if the chip reports a USB host.
 *
 * With an interrupt in the device tree (the MUIC's bit of the PMIC address'
 * interrupt chip) the MUIC's events are interrupts of their own for other
 * drivers; this driver handles none itself.
 * Register layout from Samsung's max77854-muic driver.
 */

#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77854.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>

#define MAX77854_MUIC_REG_ID		0x00
#define MAX77854_MUIC_REG_INT1		0x01
#define MAX77854_MUIC_REG_INT3		0x03
#define MAX77854_MUIC_REG_INTMASK1	0x07
#define MAX77854_MUIC_REG_INTMASK3	0x09
#define MAX77854_MUIC_REG_MAX		0x1a

/* INT1..INT3 clear on read: for the interrupt chip only, not for debugfs */
static bool max77854_muic_precious(struct device *dev, unsigned int reg)
{
	return reg >= MAX77854_MUIC_REG_INT1 && reg <= MAX77854_MUIC_REG_INT3;
}

/* The connector also gates charger detection while supplying VBUS. */
static bool max77854_muic_writeable(struct device *dev, unsigned int reg)
{
	return reg == MAX77854_MUIC_REG_CTRL1 ||
	       reg == MAX77854_MUIC_REG_CDETCTRL1 ||
	       (reg >= MAX77854_MUIC_REG_INTMASK1 &&
		reg <= MAX77854_MUIC_REG_INTMASK3);
}

static const struct regmap_config max77854_muic_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_MUIC_REG_MAX,
	.precious_reg = max77854_muic_precious,
	.writeable_reg = max77854_muic_writeable,
};

/*
 * The interrupt number is 8 * (register - INT1) + bit: 8 CHGTYP, 9 CHGDETRUN,
 * 10 DCDTMR, 11 DXOVP, 12 VBVOLT in INT2; ADC in INT1, the adapter protocol
 * in INT3.  Unlike in the rest of the chip a set bit in INTMASK lets the
 * interrupt through.  All are gated until somebody asks for one: the battery
 * driver takes CHGTYP and VBVOLT from the device tree.
 */
static const struct regmap_irq max77854_muic_irqs[] = {
	REGMAP_IRQ_REG_LINE(0, 8),	/* INT1: ADC */
	REGMAP_IRQ_REG_LINE(1, 8),
	REGMAP_IRQ_REG_LINE(2, 8),
	REGMAP_IRQ_REG_LINE(3, 8),
	REGMAP_IRQ_REG_LINE(4, 8),
	REGMAP_IRQ_REG_LINE(5, 8),
	REGMAP_IRQ_REG_LINE(6, 8),
	REGMAP_IRQ_REG_LINE(7, 8),
	REGMAP_IRQ_REG_LINE(8, 8),	/* INT2: CHGTYP */
	REGMAP_IRQ_REG_LINE(9, 8),	/* CHGDETRUN */
	REGMAP_IRQ_REG_LINE(10, 8),	/* DCDTMR */
	REGMAP_IRQ_REG_LINE(11, 8),	/* DXOVP */
	REGMAP_IRQ_REG_LINE(12, 8),	/* VBVOLT */
	REGMAP_IRQ_REG_LINE(13, 8),
	REGMAP_IRQ_REG_LINE(14, 8),
	REGMAP_IRQ_REG_LINE(15, 8),
	REGMAP_IRQ_REG_LINE(16, 8),	/* INT3 */
	REGMAP_IRQ_REG_LINE(17, 8),
	REGMAP_IRQ_REG_LINE(18, 8),
	REGMAP_IRQ_REG_LINE(19, 8),
	REGMAP_IRQ_REG_LINE(20, 8),
	REGMAP_IRQ_REG_LINE(21, 8),
	REGMAP_IRQ_REG_LINE(22, 8),
	REGMAP_IRQ_REG_LINE(23, 8),
};

static const struct regmap_irq_chip max77854_muic_irq_chip = {
	.name = "max77854-muic",
	.status_base = MAX77854_MUIC_REG_INT1,
	.unmask_base = MAX77854_MUIC_REG_INTMASK1,
	.num_regs = 3,
	.irqs = max77854_muic_irqs,
	.num_irqs = ARRAY_SIZE(max77854_muic_irqs),
};

static int max77854_muic_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	unsigned int id, status2, ctrl1, chgtyp;
	struct regmap *map;
	int ret;

	map = devm_regmap_init_i2c(client, &max77854_muic_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, MAX77854_MUIC_REG_ID, &id);
	if (!ret)
		ret = regmap_read(map, MAX77854_MUIC_REG_STATUS2, &status2);
	if (!ret)
		ret = regmap_read(map, MAX77854_MUIC_REG_CTRL1, &ctrl1);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the MUIC\n");

	chgtyp = status2 & MAX77854_STATUS2_CHGTYP;
	dev_info(dev, "id %#x status2 %#x ctrl1 %#x\n", id, status2, ctrl1);

	if ((status2 & MAX77854_STATUS2_VBVOLT) &&
	    (chgtyp == MAX77854_CHGTYP_USB ||
	     chgtyp == MAX77854_CHGTYP_CDP) &&
	    !(ctrl1 & MAX77854_CTRL1_COM_MASK)) {
		ret = regmap_update_bits(map, MAX77854_MUIC_REG_CTRL1,
					 MAX77854_CTRL1_COM_MASK,
					 MAX77854_CTRL1_COM_USB);
		if (ret)
			return dev_err_probe(dev, ret, "cannot set the path\n");
		dev_info(dev, "USB host present at boot, data path closed\n");
	}

	if (client->irq > 0) {
		struct regmap_irq_chip_data *irq_data;
		u8 masks[3] = {};

		/* what the boot loader had let through, for the log */
		regmap_bulk_read(map, MAX77854_MUIC_REG_INTMASK1, masks,
				 sizeof(masks));
		dev_info(dev, "interrupt masks were %*ph\n",
			 (int)sizeof(masks), masks);

		ret = devm_regmap_add_irq_chip(dev, map, client->irq,
					       IRQF_ONESHOT, 0,
					       &max77854_muic_irq_chip,
					       &irq_data);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot set the interrupts up\n");
	}

	return devm_of_platform_populate(dev);
}

static const struct of_device_id max77854_muic_of_match[] = {
	{ .compatible = "maxim,max77854-muic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_muic_of_match);

static struct i2c_driver max77854_muic_driver = {
	.driver = {
		.name = "max77854-muic",
		.of_match_table = max77854_muic_of_match,
	},
	.probe = max77854_muic_probe,
};
module_i2c_driver(max77854_muic_driver);

MODULE_DESCRIPTION("Maxim MAX77854 MUIC USB path at boot, interrupts");
MODULE_LICENSE("GPL");
