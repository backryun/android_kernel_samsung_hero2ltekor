// SPDX-License-Identifier: GPL-2.0
/*
 * Output current of every buck and LDO of the Samsung S2MPS16, from the ADC of
 * the chip. After the "adc_val" files in the RTC driver of Samsung's kernel
 * for the Exynos 8890 (drivers/rtc/rtc-sec.c).
 *
 * The ADC has eight slots, each with the number of a regulator. A read here
 * puts the same regulator into all of them, takes the mean of all values for
 * half a second and switches the ADC off again. The lowest and highest value
 * are kept: if they are far apart on a quiet rail, the slots were not all set
 * and the mean is worth nothing.
 *
 * Only the three registers of the ADC are written, and each byte written is a
 * transfer of its own: Samsung's code writes the eight slots in one transfer,
 * but what follows ADC_DATA in the register map selects the source of the
 * memory voltage.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/math64.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mps16.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define S2MPS16_ADC_SLOTS	8

/* ADC_CTRL2 */
#define S2MPS16_ADC_ON		0x80
#define S2MPS16_ADC_PROGRAM	0x50	/* write the slots, one after the other */
#define S2MPS16_ADC_READ	0xcf	/* on, read the slots from the first one */

/*
 * The ADC fills the eight slots over and over, in less than 2 ms as measured
 * on the SM-G935K. They hold the last moment only, so take many rounds.
 */
#define S2MPS16_ADC_ROUNDS	50
#define S2MPS16_ADC_ROUND_US	10000

/* Numbers of the regulators for the ADC, and microamperes per step */
#define S2MPS16_ADC_BUCK(n)	(n)
#define S2MPS16_ADC_LDO(n)	(0x40 + (n))
#define BUCK1			15625	/* one phase */
#define BUCK2			31250
#define BUCK3			46875
#define LDO(ma)			DIV_ROUND_CLOSEST((ma) * 1000 * 2, 256)

static const u16 s2mps16_buck_ua[] = {
	BUCK1, BUCK3, BUCK1, BUCK1, BUCK1, BUCK2, BUCK1, BUCK1, BUCK1, BUCK1,
	BUCK1, BUCK1,
};

static const u16 s2mps16_ldo_ma[] = {
	600, 300, 450, 450, 150, 150, 300, 150, 150, 150, 300, 150, 450, 150,
	150, 150, 150, 150, 150, 300, 150, 300, 150, 150, 150, 150, 600, 300,
	450, 450, 300, 150, 300, 300, 300, 300, 150, 450,
};

#define S2MPS16_NR_BUCKS	ARRAY_SIZE(s2mps16_buck_ua)
#define S2MPS16_NR_RAILS	(S2MPS16_NR_BUCKS + ARRAY_SIZE(s2mps16_ldo_ma))

struct s2mps16_meter {
	struct regmap *map;
	struct mutex lock;	/* one measurement at a time */
	char label[S2MPS16_NR_RAILS][8];
	/* Of the last measurement of each rail, in mA */
	long lowest[S2MPS16_NR_RAILS];
	long highest[S2MPS16_NR_RAILS];
};

/* Mean, lowest and highest current of one rail, in mA */
static int s2mps16_meter_measure(struct s2mps16_meter *m, int channel,
				 unsigned int rounds, unsigned int round_us,
				 long *ma)
{
	unsigned int i, j, ua, low = U32_MAX, high = 0, sum = 0;
	u8 rail, val[S2MPS16_ADC_SLOTS];
	int ret, off;

	if (channel < S2MPS16_NR_BUCKS) {
		rail = S2MPS16_ADC_BUCK(channel + 1);
		ua = s2mps16_buck_ua[channel];
	} else {
		i = channel - S2MPS16_NR_BUCKS;
		rail = S2MPS16_ADC_LDO(i + 1);
		ua = LDO(s2mps16_ldo_ma[i]);
	}

	ret = regmap_write(m->map, S2MPS16_REG_ADC_CTRL2, 0);
	if (!ret)
		ret = regmap_write(m->map, S2MPS16_REG_ADC_CTRL2,
				   S2MPS16_ADC_PROGRAM);
	for (i = 0; !ret && i < S2MPS16_ADC_SLOTS; i++)
		ret = regmap_write(m->map, S2MPS16_REG_ADC_DATA, rail);
	if (!ret)
		ret = regmap_write(m->map, S2MPS16_REG_ADC_CTRL2,
				   S2MPS16_ADC_ON);

	for (i = 0; !ret && i < rounds; i++) {
		usleep_range(round_us, round_us + round_us / 10);
		ret = regmap_write(m->map, S2MPS16_REG_ADC_CTRL2,
				   S2MPS16_ADC_READ);
		/*
		 * One transfer, as in Samsung's code. Read one by one, the
		 * slots come as four values and four times 0.
		 */
		if (!ret)
			ret = regmap_noinc_read(m->map, S2MPS16_REG_ADC_DATA,
						val, sizeof(val));
		for (j = 0; !ret && j < S2MPS16_ADC_SLOTS; j++) {
			sum += val[j];
			low = min_t(unsigned int, low, val[j]);
			high = max_t(unsigned int, high, val[j]);
		}
	}

	off = regmap_write(m->map, S2MPS16_REG_ADC_CTRL2, 0);
	if (ret || off)
		return ret ?: off;

	m->lowest[channel] = DIV_ROUND_CLOSEST(low * ua, 1000);
	m->highest[channel] = DIV_ROUND_CLOSEST(high * ua, 1000);
	*ma = DIV_ROUND_CLOSEST_ULL(mul_u32_u32(sum, ua),
				    rounds * S2MPS16_ADC_SLOTS * 1000);
	return 0;
}

static int s2mps16_meter_read(struct device *dev, enum hwmon_sensor_types type,
			      u32 attr, int channel, long *val)
{
	struct s2mps16_meter *m = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&m->lock);
	switch (attr) {
	case hwmon_curr_input:
		ret = s2mps16_meter_measure(m, channel, S2MPS16_ADC_ROUNDS,
					    S2MPS16_ADC_ROUND_US, val);
		break;
	case hwmon_curr_lowest:
		*val = m->lowest[channel];
		break;
	case hwmon_curr_highest:
		*val = m->highest[channel];
		break;
	default:
		ret = -EOPNOTSUPP;
	}
	mutex_unlock(&m->lock);

	return ret;
}

static int s2mps16_meter_read_string(struct device *dev,
				     enum hwmon_sensor_types type, u32 attr,
				     int channel, const char **str)
{
	struct s2mps16_meter *m = dev_get_drvdata(dev);

	*str = m->label[channel];
	return 0;
}

static const struct hwmon_ops s2mps16_meter_ops = {
	.visible = 0444,
	.read = s2mps16_meter_read,
	.read_string = s2mps16_meter_read_string,
};

static const u32 s2mps16_meter_config[S2MPS16_NR_RAILS + 1] = {
	[0 ... S2MPS16_NR_RAILS - 1] = HWMON_C_INPUT | HWMON_C_LABEL |
					HWMON_C_LOWEST | HWMON_C_HIGHEST,
};

static const struct hwmon_channel_info s2mps16_meter_curr = {
	.type = hwmon_curr,
	.config = s2mps16_meter_config,
};

static const struct hwmon_channel_info * const s2mps16_meter_info[] = {
	&s2mps16_meter_curr,
	NULL
};

static const struct hwmon_chip_info s2mps16_meter_chip = {
	.ops = &s2mps16_meter_ops,
	.info = s2mps16_meter_info,
};

/*
 * Log how the boot loader left the bucks and the LDOs. Nothing is written, and
 * the interrupt registers, which a read clears, are not among these.
 */
static void s2mps16_meter_log_setup(struct device *dev, struct regmap *map)
{
	static const struct {
		u8 first, last;
	} part[] = {
		{ S2MPS16_REG_CTRL1, S2MPS16_REG_CTRL2 },
		{ S2MPS16_REG_CFG1, S2MPS16_REG_B9CTRL2 },
		{ S2MPS16_REG_B11CTRL1, S2MPS16_REG_L13CTRL },
		{ S2MPS16_REG_L25CTRL, S2MPS16_REG_AVP },
		{ S2MPS16_REG_TCXO_CTRL, S2MPS16_REG_SQE_CTRL },
	};
	unsigned int i, reg, val;
	u8 buf[32];

	for (i = 0; i < ARRAY_SIZE(part); i++) {
		for (reg = part[i].first; reg <= part[i].last; reg++) {
			if (regmap_read(map, reg, &val))
				return;
			buf[reg - part[i].first] = val;
		}
		dev_info(dev, "registers from %#04x: %*ph\n", part[i].first,
			 (int)(reg - part[i].first), buf);
	}
}

static int s2mps16_meter_probe(struct platform_device *pdev)
{
	struct sec_pmic_dev *pmic = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct s2mps16_meter *m;
	struct device *hwmon;
	unsigned int i, ctrl1, ctrl2;
	int ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->map = pmic->regmap_pmic;
	ret = devm_mutex_init(dev, &m->lock);
	if (ret)
		return ret;
	for (i = 0; i < S2MPS16_NR_RAILS; i++)
		if (i < S2MPS16_NR_BUCKS)
			snprintf(m->label[i], sizeof(m->label[i]), "BUCK%u",
				 i + 1);
		else
			snprintf(m->label[i], sizeof(m->label[i]), "LDO%u",
				 i + 1 - (unsigned int)S2MPS16_NR_BUCKS);

	/* Nothing is written before the first read of a current */
	ret = regmap_read(m->map, S2MPS16_REG_ADC_CTRL1, &ctrl1);
	if (!ret)
		ret = regmap_read(m->map, S2MPS16_REG_ADC_CTRL2, &ctrl2);
	if (ret)
		return ret;
	dev_info(dev, "ADC_CTRL1 %#04x ADC_CTRL2 %#04x\n", ctrl1, ctrl2);
	s2mps16_meter_log_setup(dev, m->map);

	hwmon = devm_hwmon_device_register_with_info(dev, "s2mps16", m,
						     &s2mps16_meter_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct platform_device_id s2mps16_meter_id[] = {
	{ "s2mps16-meter" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mps16_meter_id);

static struct platform_driver s2mps16_meter_driver = {
	.driver = {
		.name = "s2mps16-meter",
	},
	.probe = s2mps16_meter_probe,
	.id_table = s2mps16_meter_id,
};
module_platform_driver(s2mps16_meter_driver);

MODULE_DESCRIPTION("Samsung S2MPS16 output current monitor");
MODULE_LICENSE("GPL");
