// SPDX-License-Identifier: GPL-2.0
/*
 * Maxim MAX77854 charger
 *
 * Reports what the charger is doing and how it is programmed, and lets other
 * drivers take charging back: switch it off, lower the charge current, lower
 * the float voltage.  The values found at probe, which the boot loader
 * programmed, are the upper limits: nothing here goes above them, and they
 * are written back when the driver lets go of the chip.  User space cannot
 * write.
 *
 * The one thing that can go above the probe value is the input current
 * limit, and only with "input-current-limit-microamp" in the device tree as
 * the upper limit, itself capped at the 1800 mA of Samsung's wall charger
 * row.  Without the property it can only be lowered like the rest.
 *
 * Boards with an otg-vbus child can source 5 V for a USB host. The
 * watchdog and wireless input limit stay as the boot loader left them.
 *
 * With an interrupt in the device tree (the charger's bit of the PMIC
 * address' interrupt chip) the charger's events are interrupts of their own
 * for other drivers.
 *
 * Register meanings and conversions from Samsung's
 * drivers/battery/max77854_charger.c (SM-G935 3.18 kernel).
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77854.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/string_choices.h>

struct max77854_charger {
	struct device *dev;
	struct regmap *map;
	struct mutex lock;	/* register updates */
	struct delayed_work vbus_cleanup;
	bool vbus_dirty;
	unsigned int vout;
	struct delayed_work battery_only;
	/* as found at probe */
	bool chg_on;
	bool unlocked;
	unsigned int cc_max;	/* fields of CNFG_02 and CNFG_04 */
	unsigned int cv_max;
	unsigned int ilim;	/* field of CNFG_09 */
	unsigned int ilim_max;	/* the same, or more from the device tree */
};

/* battery,input_current_limit of the stock device tree, wall charger */
#define MAX77854_CHARGER_ILIM_MAX_UA	1800000

static bool max77854_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77854_CHG_REG_INT && reg <= MAX77854_CHG_REG_MAX;
}

/* CHG_INT clears on read: for the interrupt chip only, not for debugfs */
static bool max77854_charger_precious(struct device *dev, unsigned int reg)
{
	return reg == MAX77854_CHG_REG_INT;
}

/*
 * CNFG_00 for charging and OTG, CNFG_02 for the charge current,
 * CNFG_04 for the float voltage, CNFG_09 for the input current limit,
 * CNFG_11 for the boost voltage and INT_MASK for the interrupt chip.
 */
static bool max77854_charger_writeable(struct device *dev, unsigned int reg)
{
	return reg == MAX77854_CHG_REG_CNFG_00 ||
	       reg == MAX77854_CHG_REG_CNFG_02 ||
	       reg == MAX77854_CHG_REG_CNFG_04 ||
	       reg == MAX77854_CHG_REG_CNFG_09 ||
	       reg == MAX77854_CHG_REG_CNFG_11 ||
	       reg == MAX77854_CHG_REG_INT_MASK;
}

static const struct regmap_config max77854_charger_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_CHG_REG_MAX,
	.readable_reg = max77854_charger_readable,
	.precious_reg = max77854_charger_precious,
	.writeable_reg = max77854_charger_writeable,
};

/*
 * The interrupt number is the bit in CHG_INT (MAX77854_CHG_IRQ_*); a set bit
 * in INT_MASK gates.  All are masked until somebody asks for one: the
 * battery driver takes CHGIN from the device tree.
 */
static const struct regmap_irq max77854_charger_irqs[] = {
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_BYP, 8),
	REGMAP_IRQ_REG_LINE(1, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_BATP, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_BAT, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_CHG, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_WCIN, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_CHGIN, 8),
	REGMAP_IRQ_REG_LINE(MAX77854_CHG_IRQ_AICL, 8),
};

static const struct regmap_irq_chip max77854_charger_irq_chip = {
	.name = "max77854-charger",
	.status_base = MAX77854_CHG_REG_INT,
	.mask_base = MAX77854_CHG_REG_INT_MASK,
	.num_regs = 1,
	.irqs = max77854_charger_irqs,
	.num_irqs = ARRAY_SIZE(max77854_charger_irqs),
};

/*
 * Write one field and read it back: CNFG_02 and CNFG_04 take no writes
 * while the chip's setting protection (CNFG_06 CHGPROT) is locked.
 */
static int max77854_charger_set_field(struct max77854_charger *chg,
				      unsigned int reg, unsigned int mask,
				      unsigned int field)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(chg->map, reg, mask, field);
	if (!ret)
		ret = regmap_read(chg->map, reg, &val);
	if (ret)
		return ret;

	return (val & mask) == field ? 0 : -EIO;
}

#define MAX77854_OTG_MASK (MAX77854_CNFG_00_OTG | MAX77854_CNFG_00_BOOST)

static int max77854_vbus_off(struct max77854_charger *chg)
{
	int ret;

	ret = max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_00,
					 MAX77854_OTG_MASK, 0);
	if (ret)
		return ret;

	ret = max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_11,
					 0xff, chg->vout);
	if (!ret)
		chg->vbus_dirty = false;
	return ret;
}

/* A failed enable gives the consumer no reference it could disable. */
static void max77854_vbus_cleanup(struct work_struct *work)
{
	struct max77854_charger *chg = container_of(to_delayed_work(work),
						    struct max77854_charger,
						    vbus_cleanup);

	guard(mutex)(&chg->lock);
	if (chg->vbus_dirty && max77854_vbus_off(chg)) {
		dev_err_ratelimited(chg->dev, "cannot undo boost setup\n");
		schedule_delayed_work(&chg->vbus_cleanup, msecs_to_jiffies(50));
	}
}

static int max77854_vbus_enable(struct regulator_dev *rdev)
{
	struct max77854_charger *chg = rdev_get_drvdata(rdev);
	unsigned int ok, mode, limits;
	int ret;

	guard(mutex)(&chg->lock);
	if (chg->vbus_dirty)
		return -EBUSY;
	ret = regmap_read(chg->map, MAX77854_CHG_REG_INT_OK, &ok);
	if (ret)
		return ret;
	if (ok & (MAX77854_INT_OK_CHGIN | MAX77854_INT_OK_WCIN))
		return -EBUSY;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_00, &mode);
	if (ret)
		return ret;
	if (mode & MAX77854_OTG_MASK)
		return -EBUSY;

	/* Leave both current limits intact. Samsung sets OTG_ILIM to 900 mA. */
	ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_02, &limits);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77854_CNFG_02_OTG_ILIM, limits) > 1)
		return -ERANGE;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_11, &chg->vout);
	if (ret)
		return ret;

	/* Program the voltage before connecting the output. */
	chg->vbus_dirty = true;
	ret = max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_11,
					 0xff, MAX77854_CNFG_11_5V);
	if (ret)
		goto restore;

	ret = max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_00,
					 MAX77854_OTG_MASK, MAX77854_OTG_MASK);
	if (!ret)
		return 0;

restore:
	if (max77854_vbus_off(chg))
		schedule_delayed_work(&chg->vbus_cleanup, 0);
	return ret;
}

static int max77854_vbus_disable(struct regulator_dev *rdev)
{
	struct max77854_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);
	return max77854_vbus_off(chg);
}

static int max77854_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct max77854_charger *chg = rdev_get_drvdata(rdev);
	unsigned int reg;
	int ret;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_00, &reg);
	if (ret)
		return ret;

	return (reg & MAX77854_OTG_MASK) == MAX77854_OTG_MASK;
}

static int max77854_vbus_errors(struct regulator_dev *rdev, unsigned int *flags)
{
	struct max77854_charger *chg = rdev_get_drvdata(rdev);
	unsigned int dtls, ok;
	int ret;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_DETAILS_02, &dtls);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77854_CHG_REG_INT_OK, &ok);
	if (ret)
		return ret;

	*flags = 0;
	if (dtls & MAX77854_DETAILS_02_BYP_OCP)
		*flags |= REGULATOR_ERROR_OVER_CURRENT;
	if (ok & MAX77854_INT_OK_WCIN)
		*flags |= REGULATOR_ERROR_FAIL;
	return 0;
}

static const struct regulator_ops max77854_vbus_ops = {
	.enable = max77854_vbus_enable,
	.disable = max77854_vbus_disable,
	.is_enabled = max77854_vbus_is_enabled,
	.get_error_flags = max77854_vbus_errors,
};

static const struct regulator_desc max77854_vbus_desc = {
	.name = "max77854-vbus",
	.of_match = "otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77854_vbus_ops,
	.n_voltages = 1,
	.fixed_uV = 5000000,
};

/* Charging on means: as the boot loader had it */
static int max77854_charger_set_charging(struct max77854_charger *chg, bool on)
{
	return max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_00,
					  MAX77854_CNFG_00_CHG,
					  on && chg->chg_on ?
					  MAX77854_CNFG_00_CHG : 0);
}

static int max77854_charger_set_cc(struct max77854_charger *chg,
				   unsigned int field)
{
	if (!chg->unlocked)
		return -EPERM;

	return max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_02,
					  MAX77854_CNFG_02_CC,
					  min(field, chg->cc_max));
}

static int max77854_charger_set_cv(struct max77854_charger *chg,
				   unsigned int field)
{
	if (!chg->unlocked)
		return -EPERM;

	return max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_04,
					  MAX77854_CNFG_04_CV_PRM,
					  min(field, chg->cv_max));
}

static int max77854_charger_set_ilim(struct max77854_charger *chg,
				     unsigned int field)
{
	return max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_09,
					  MAX77854_CNFG_09_CHGIN_ILIM,
					  min(field, chg->ilim_max));
}

static int max77854_charger_online(struct max77854_charger *chg, int *val)
{
	unsigned int ok;
	int ret;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_INT_OK, &ok);
	if (ret)
		return ret;

	*val = !!(ok & (MAX77854_INT_OK_CHGIN | MAX77854_INT_OK_WCIN));
	return 0;
}

static int max77854_charger_status(struct max77854_charger *chg, int *val)
{
	unsigned int dtls;
	int ret;

	ret = regmap_read(chg->map, MAX77854_CHG_REG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77854_DETAILS_01_CHG, dtls)) {
	case 0x0:	/* prequalification */
	case 0x1:	/* constant current */
	case 0x2:	/* constant voltage */
		*val = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 0x3:	/* top-off */
	case 0x4:	/* done */
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	case 0x5:	/* timer fault and the like */
	case 0x6:
	case 0x7:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case 0x8:	/* no valid input or charger off */
	case 0xa:
	case 0xb:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int max77854_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77854_charger *chg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return max77854_charger_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return max77854_charger_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* CHGIN; 33.3 mA steps */
		ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_09, &reg);
		if (ret)
			return ret;
		reg = FIELD_GET(MAX77854_CNFG_09_CHGIN_ILIM, reg);
		val->intval = max77854_ilim_from_field(reg);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_02, &reg);
		if (ret)
			return ret;
		reg = FIELD_GET(MAX77854_CNFG_02_CC, reg);
		val->intval = max77854_cc_from_field(reg);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = max77854_cc_from_field(chg->cc_max);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_04, &reg);
		if (ret)
			return ret;
		reg = FIELD_GET(MAX77854_CNFG_04_CV_PRM, reg);
		val->intval = max77854_cv_from_field(reg);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = max77854_cv_from_field(chg->cv_max);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_00, &reg);
		if (ret)
			return ret;
		val->intval = reg & MAX77854_CNFG_00_CHG ?
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * For other drivers (power_supply_set_property()); no property is writable
 * from user space.  Requests above what the chip held at probe are cut down
 * to that.
 */
static int max77854_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct max77854_charger *chg = power_supply_get_drvdata(psy);

	if (val->intval < 0)
		return -EINVAL;

	guard(mutex)(&chg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return max77854_charger_set_ilim(chg,
					max77854_ilim_to_field(val->intval));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return max77854_charger_set_cc(chg,
					max77854_cc_to_field(val->intval));
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return max77854_charger_set_cv(chg,
					max77854_cv_to_field(val->intval));
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			return max77854_charger_set_charging(chg, true);
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
			return max77854_charger_set_charging(chg, false);
		default:
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

static int max77854_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return 0;
}

/* Back to what the boot loader had programmed; the registers outlive a restart */
static void max77854_charger_restore(void *data)
{
	struct max77854_charger *chg = data;

	guard(mutex)(&chg->lock);

	if (chg->vbus_dirty && max77854_vbus_off(chg))
		dev_err(chg->dev, "cannot turn boost off\n");
	max77854_charger_set_ilim(chg, chg->ilim);
	if (chg->unlocked) {
		max77854_charger_set_cv(chg, chg->cv_max);
		max77854_charger_set_cc(chg, chg->cc_max);
	}
	max77854_charger_set_charging(chg, true);
}

static const enum power_supply_property max77854_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc max77854_charger_desc = {
	.name = "max77854-charger",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = max77854_charger_props,
	.num_properties = ARRAY_SIZE(max77854_charger_props),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.get_property = max77854_charger_get_property,
	.set_property = max77854_charger_set_property,
	.property_is_writeable = max77854_charger_property_is_writeable,
};

/*
 * To measure what the phone draws while the cable stays in: run from the
 * battery for some seconds. The charger's converter is switched off, so the
 * fuel gauge sees the whole load. It comes back on by itself, at a restart of
 * the driver and at shutdown.
 */
#define MAX77854_BATTERY_ONLY_MAX_S	900

static struct max77854_charger *max77854_battery_only_chg;
static DEFINE_MUTEX(max77854_battery_only_lock);

static int max77854_battery_only(struct max77854_charger *chg, bool on)
{
	guard(mutex)(&chg->lock);
	return max77854_charger_set_field(chg, MAX77854_CHG_REG_CNFG_00,
					  MAX77854_CNFG_00_BUCK,
					  on ? 0 : MAX77854_CNFG_00_BUCK);
}

static void max77854_battery_only_end(struct work_struct *work)
{
	struct max77854_charger *chg = container_of(to_delayed_work(work),
						    struct max77854_charger,
						    battery_only);

	if (max77854_battery_only(chg, false)) {
		dev_err_ratelimited(chg->dev, "cannot switch the converter back on\n");
		schedule_delayed_work(&chg->battery_only, HZ);
		return;
	}
	dev_info(chg->dev, "converter on again\n");
}

static int max77854_battery_only_set(const char *val,
				     const struct kernel_param *kp)
{
	struct max77854_charger *chg;
	unsigned int s, mode;
	int ret = kstrtouint(val, 0, &s);

	if (ret)
		return ret;

	guard(mutex)(&max77854_battery_only_lock);
	chg = max77854_battery_only_chg;
	if (!chg)
		return -ENODEV;
	if (!s) {
		mod_delayed_work(system_wq, &chg->battery_only, 0);
		return 0;
	}
	if (s > MAX77854_BATTERY_ONLY_MAX_S)
		return -ERANGE;
	ret = regmap_read(chg->map, MAX77854_CHG_REG_CNFG_00, &mode);
	if (ret)
		return ret;
	if (mode & MAX77854_OTG_MASK)	/* the phone feeds the connector */
		return -EBUSY;

	/* The way back is armed first */
	mod_delayed_work(system_wq, &chg->battery_only, s * HZ);
	ret = max77854_battery_only(chg, true);
	dev_info(chg->dev, "converter off for %u s (%d)\n", s, ret);
	if (ret)
		mod_delayed_work(system_wq, &chg->battery_only, 0);
	return ret;
}

static const struct kernel_param_ops max77854_battery_only_ops = {
	.set = max77854_battery_only_set,
};
module_param_cb(battery_only, &max77854_battery_only_ops, NULL, 0200);
MODULE_PARM_DESC(battery_only, "Run from the battery for this many seconds (at most 900) with the cable in, 0 ends it");

static void max77854_battery_only_forget(void *data)
{
	struct max77854_charger *chg = data;

	scoped_guard(mutex, &max77854_battery_only_lock)
		max77854_battery_only_chg = NULL;
	if (cancel_delayed_work_sync(&chg->battery_only))
		max77854_battery_only(chg, false);
}

/* One register out of the block read at probe, which starts at INT_MASK */
static unsigned int max77854_charger_at(const u8 *regs, unsigned int reg)
{
	return regs[reg - MAX77854_CHG_REG_INT_MASK];
}

static int max77854_charger_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {};
	struct max77854_charger *chg;
	struct power_supply *psy;
	u8 regs[MAX77854_CHG_REG_MAX - MAX77854_CHG_REG_INT_MASK + 1];
	unsigned int cnfg_00, cc, cv, prot, ilim;
	u32 ilim_ua;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	chg->map = devm_regmap_init_i2c(client, &max77854_charger_regmap);
	if (IS_ERR(chg->map))
		return PTR_ERR(chg->map);

	ret = regmap_bulk_read(chg->map, MAX77854_CHG_REG_INT_MASK, regs,
			       sizeof(regs));
	if (ret)
		return dev_err_probe(dev, ret, "cannot read the charger\n");

	cnfg_00 = max77854_charger_at(regs, MAX77854_CHG_REG_CNFG_00);
	cc = max77854_charger_at(regs, MAX77854_CHG_REG_CNFG_02);
	cv = max77854_charger_at(regs, MAX77854_CHG_REG_CNFG_04);
	prot = max77854_charger_at(regs, MAX77854_CHG_REG_CNFG_06);
	ilim = max77854_charger_at(regs, MAX77854_CHG_REG_CNFG_09);

	chg->chg_on = cnfg_00 & MAX77854_CNFG_00_CHG;
	chg->cc_max = FIELD_GET(MAX77854_CNFG_02_CC, cc);
	/* Samsung's float voltage is 4.35 V: never above, whatever is found */
	chg->cv_max = min(FIELD_GET(MAX77854_CNFG_04_CV_PRM, cv),
			  max77854_cv_to_field(4350000));
	chg->unlocked = FIELD_GET(MAX77854_CNFG_06_CHGPROT, prot) == 0x3;
	chg->ilim = FIELD_GET(MAX77854_CNFG_09_CHGIN_ILIM, ilim);
	chg->ilim_max = chg->ilim;
	if (!device_property_read_u32(dev, "input-current-limit-microamp",
				      &ilim_ua)) {
		ilim_ua = min(ilim_ua, MAX77854_CHARGER_ILIM_MAX_UA);
		chg->ilim_max = max77854_ilim_to_field(ilim_ua);
	}

	/* The state the boot loader hands over, for the log */
	dev_info(dev, "0xb1..0xc6: %*ph\n", (int)sizeof(regs), regs);
	dev_info(dev, "as found: charging %s, buck %s, watchdog %s, %u mA, %u mV, settings %s\n",
		 str_on_off(chg->chg_on),
		 str_on_off(cnfg_00 & MAX77854_CNFG_00_BUCK),
		 str_on_off(cnfg_00 & MAX77854_CNFG_00_WDTEN),
		 max77854_cc_from_field(chg->cc_max) / 1000,
		 max77854_cv_from_field(chg->cv_max) / 1000,
		 chg->unlocked ? "unlocked" : "locked");
	dev_info(dev, "input limit %u mA, can be set up to %u mA\n",
		 max77854_ilim_from_field(chg->ilim) / 1000,
		 max77854_ilim_from_field(chg->ilim_max) / 1000);

	if (!chg->chg_on)
		dev_warn(dev, "charging was off at probe and stays off\n");

	/* The charger's bit of the PMIC's interrupt chip, if there is one */
	if (client->irq > 0) {
		struct regmap_irq_chip_data *irq_data;

		ret = devm_regmap_add_irq_chip(dev, chg->map, client->irq,
					       IRQF_ONESHOT, 0,
					       &max77854_charger_irq_chip,
					       &irq_data);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot set the interrupts up\n");
	}

	ret = devm_add_action(dev, max77854_charger_restore, chg);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_REGULATOR) &&
	    device_get_named_child_node_count(dev, "otg-vbus")) {
		struct regulator_config config = { .dev = dev, .driver_data = chg };
		struct regulator_dev *vbus;

		ret = devm_delayed_work_autocancel(dev, &chg->vbus_cleanup,
						  max77854_vbus_cleanup);
		if (ret)
			return ret;

		vbus = devm_regulator_register(dev, &max77854_vbus_desc, &config);
		if (IS_ERR(vbus))
			return dev_err_probe(dev, PTR_ERR(vbus), "cannot register VBUS\n");
	}

	i2c_set_clientdata(client, chg);

	/* The boot loader leaves it on. Off means that a crash cut battery_only short */
	if (!(cnfg_00 & MAX77854_CNFG_00_BUCK)) {
		dev_warn(dev, "converter was off at probe, switching it on\n");
		if (max77854_battery_only(chg, false))
			dev_err(dev, "cannot switch the converter on\n");
	}
	INIT_DELAYED_WORK(&chg->battery_only, max77854_battery_only_end);
	scoped_guard(mutex, &max77854_battery_only_lock)
		max77854_battery_only_chg = chg;
	ret = devm_add_action_or_reset(dev, max77854_battery_only_forget, chg);
	if (ret)
		return ret;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &max77854_charger_desc, &cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "cannot register the supply\n");

	return 0;
}

static void max77854_charger_shutdown(struct i2c_client *client)
{
	if (READ_ONCE(max77854_battery_only_chg))
		max77854_battery_only_forget(i2c_get_clientdata(client));
	max77854_charger_restore(i2c_get_clientdata(client));
}

/* The timer of battery_only stands still in a sleep: end it before */
static int max77854_charger_suspend(struct device *dev)
{
	struct max77854_charger *chg = dev_get_drvdata(dev);

	if (cancel_delayed_work_sync(&chg->battery_only))
		return max77854_battery_only(chg, false);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77854_charger_pm_ops,
				max77854_charger_suspend, NULL);

static const struct of_device_id max77854_charger_of_match[] = {
	{ .compatible = "maxim,max77854-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_charger_of_match);

static struct i2c_driver max77854_charger_driver = {
	.driver = {
		.name = "max77854-charger",
		.of_match_table = max77854_charger_of_match,
		.pm = pm_sleep_ptr(&max77854_charger_pm_ops),
	},
	.probe = max77854_charger_probe,
	.shutdown = max77854_charger_shutdown,
};
module_i2c_driver(max77854_charger_driver);

MODULE_DESCRIPTION("Maxim MAX77854 charger");
MODULE_LICENSE("GPL");
