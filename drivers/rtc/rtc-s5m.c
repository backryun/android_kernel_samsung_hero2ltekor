// SPDX-License-Identifier: GPL-2.0+
//
// Copyright (c) 2013-2014 Samsung Electronics Co., Ltd
//	http://www.samsung.com
//
//  Copyright (C) 2013 Google, Inc

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/bcd.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/platform_device.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/irq.h>
#include <linux/mfd/samsung/rtc.h>
#include <linux/mfd/samsung/s2mps14.h>
#include <linux/mfd/samsung/s2mps16.h>

/*
 * Maximum number of retries for checking changes in UDR field
 * of S5M_RTC_UDR_CON register (to limit possible endless loop).
 *
 * After writing to RTC registers (setting time or alarm) read the UDR field
 * in S5M_RTC_UDR_CON register. UDR is auto-cleared when data have
 * been transferred.
 */
#define UDR_READ_RETRY_CNT	5

enum {
	RTC_SEC = 0,
	RTC_MIN,
	RTC_HOUR,
	RTC_WEEKDAY,
	RTC_DATE,
	RTC_MONTH,
	RTC_YEAR1,
	RTC_YEAR2,
	/* Make sure this is always the last enum name. */
	RTC_MAX_NUM_TIME_REGS
};

/*
 * Registers used by the driver which are different between chipsets.
 *
 * Operations like read time and write alarm/time require updating
 * specific fields in UDR register. These fields usually are auto-cleared
 * (with some exceptions).
 *
 * Table of operations per device:
 *
 * Device     | Write time | Read time | Write alarm
 * =================================================
 * S5M8767    | UDR + TIME |           | UDR
 * S2MPG10    | WUDR       | RUDR      | AUDR
 * S2MPS11/14 | WUDR       | RUDR      | WUDR + RUDR
 * S2MPS13    | WUDR       | RUDR      | WUDR + AUDR
 * S2MPS15    | WUDR       | RUDR      | AUDR
 * S2MPS16    | WUDR       | RUDR      | AUDR (RUDR before reading an alarm too)
 */
struct s5m_rtc_reg_config {
	/* Number of registers used for setting time/alarm0/alarm1 */
	unsigned int regs_count;
	/* First register for time, seconds */
	unsigned int time;
	/* RTC control register */
	unsigned int ctrl;
	/* First register for alarm 0, seconds */
	unsigned int alarm0;
	/* First register for alarm 1, seconds */
	unsigned int alarm1;
	/*
	 * Register for update flag (UDR). Typically setting UDR field to 1
	 * will enable update of time or alarm register. Then it will be
	 * auto-cleared after successful update.
	 */
	unsigned int udr_update;
	/* Auto-cleared mask in UDR field for writing time and alarm */
	unsigned int autoclear_udr_mask;
	/*
	 * Masks in UDR field for time and alarm operations.
	 * The read time mask can be 0. Rest should not.
	 */
	unsigned int read_time_udr_mask;
	unsigned int write_time_udr_mask;
	unsigned int write_alarm_udr_mask;
	/*
	 * If not 0: every operation writes the UDR register with only its own
	 * bit of this mask set and then waits 1 ms, as the vendor driver of
	 * the chip does. Nothing is assumed about bits clearing themselves,
	 * and a bit left over from an earlier operation can not repeat it.
	 */
	unsigned int udr_exclusive_mask;
};

/* Register map for S5M8767 */
static const struct s5m_rtc_reg_config s5m_rtc_regs = {
	.regs_count		= 8,
	.time			= S5M_RTC_SEC,
	.ctrl			= S5M_ALARM1_CONF,
	.alarm0			= S5M_ALARM0_SEC,
	.alarm1			= S5M_ALARM1_SEC,
	.udr_update		= S5M_RTC_UDR_CON,
	.autoclear_udr_mask	= S5M_RTC_UDR_MASK,
	.read_time_udr_mask	= 0, /* Not needed */
	.write_time_udr_mask	= S5M_RTC_UDR_MASK | S5M_RTC_TIME_EN_MASK,
	.write_alarm_udr_mask	= S5M_RTC_UDR_MASK,
};

/* Register map for S2MPG10 */
static const struct s5m_rtc_reg_config s2mpg10_rtc_regs = {
	.regs_count		= 7,
	.time			= S2MPG10_RTC_SEC,
	.ctrl			= S2MPG10_RTC_CTRL,
	.alarm0			= S2MPG10_RTC_A0SEC,
	.alarm1			= S2MPG10_RTC_A1SEC,
	.udr_update		= S2MPG10_RTC_UPDATE,
	.autoclear_udr_mask	= S2MPS15_RTC_WUDR_MASK | S2MPS15_RTC_AUDR_MASK,
	.read_time_udr_mask	= S2MPS_RTC_RUDR_MASK,
	.write_time_udr_mask	= S2MPS15_RTC_WUDR_MASK,
	.write_alarm_udr_mask	= S2MPS15_RTC_AUDR_MASK,
};

/* Register map for S2MPS13 */
static const struct s5m_rtc_reg_config s2mps13_rtc_regs = {
	.regs_count		= 7,
	.time			= S2MPS_RTC_SEC,
	.ctrl			= S2MPS_RTC_CTRL,
	.alarm0			= S2MPS_ALARM0_SEC,
	.alarm1			= S2MPS_ALARM1_SEC,
	.udr_update		= S2MPS_RTC_UDR_CON,
	.autoclear_udr_mask	= S2MPS_RTC_WUDR_MASK,
	.read_time_udr_mask	= S2MPS_RTC_RUDR_MASK,
	.write_time_udr_mask	= S2MPS_RTC_WUDR_MASK,
	.write_alarm_udr_mask	= S2MPS_RTC_WUDR_MASK | S2MPS13_RTC_AUDR_MASK,
};

/* Register map for S2MPS11/14 */
static const struct s5m_rtc_reg_config s2mps14_rtc_regs = {
	.regs_count		= 7,
	.time			= S2MPS_RTC_SEC,
	.ctrl			= S2MPS_RTC_CTRL,
	.alarm0			= S2MPS_ALARM0_SEC,
	.alarm1			= S2MPS_ALARM1_SEC,
	.udr_update		= S2MPS_RTC_UDR_CON,
	.autoclear_udr_mask	= S2MPS_RTC_WUDR_MASK,
	.read_time_udr_mask	= S2MPS_RTC_RUDR_MASK,
	.write_time_udr_mask	= S2MPS_RTC_WUDR_MASK,
	.write_alarm_udr_mask	= S2MPS_RTC_WUDR_MASK | S2MPS_RTC_RUDR_MASK,
};

/*
 * Register map for S2MPS15 - in comparison to S2MPS14 the WUDR and AUDR bits
 * are swapped.
 */
static const struct s5m_rtc_reg_config s2mps15_rtc_regs = {
	.regs_count		= 7,
	.time			= S2MPS_RTC_SEC,
	.ctrl			= S2MPS_RTC_CTRL,
	.alarm0			= S2MPS_ALARM0_SEC,
	.alarm1			= S2MPS_ALARM1_SEC,
	.udr_update		= S2MPS_RTC_UDR_CON,
	.autoclear_udr_mask	= S2MPS_RTC_WUDR_MASK,
	.read_time_udr_mask	= S2MPS_RTC_RUDR_MASK,
	.write_time_udr_mask	= S2MPS15_RTC_WUDR_MASK,
	.write_alarm_udr_mask	= S2MPS15_RTC_AUDR_MASK,
};

/*
 * Register map for S2MPS16, from Samsung's Galaxy S7 kernel (rtc-sec.c): the
 * registers and the UDR bits of the S2MPS15.
 */
static const struct s5m_rtc_reg_config s2mps16_rtc_regs = {
	.regs_count		= 7,
	.time			= S2MPS_RTC_SEC,
	.ctrl			= S2MPS_RTC_CTRL,
	.alarm0			= S2MPS_ALARM0_SEC,
	.alarm1			= S2MPS_ALARM1_SEC,
	.udr_update		= S2MPS_RTC_UDR_CON,
	.autoclear_udr_mask	= 0, /* Not used, see udr_exclusive_mask */
	.read_time_udr_mask	= S2MPS_RTC_RUDR_MASK,
	.write_time_udr_mask	= S2MPS15_RTC_WUDR_MASK,
	.write_alarm_udr_mask	= S2MPS15_RTC_AUDR_MASK,
	.udr_exclusive_mask	= S2MPS_RTC_RUDR_MASK | S2MPS15_RTC_WUDR_MASK |
				  S2MPS16_RTC_FREEZE_MASK |
				  S2MPS15_RTC_AUDR_MASK,
};

struct s5m_rtc_info {
	struct device *dev;
	struct sec_pmic_dev *s5m87xx;
	struct regmap *regmap;
	struct rtc_device *rtc_dev;
	int irq;
	enum sec_device_type device_type;
	int rtc_24hr_mode;
	bool wtsr_smpl_enabled;
	const struct s5m_rtc_reg_config	*regs;
};

static const struct regmap_config s5m_rtc_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = S5M_RTC_REG_MAX,
};

static const struct regmap_config s2mps14_rtc_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = S2MPS_RTC_REG_MAX,
};

static void s5m8767_data_to_tm(u8 *data, struct rtc_time *tm,
			       int rtc_24hr_mode)
{
	tm->tm_sec = data[RTC_SEC] & 0x7f;
	tm->tm_min = data[RTC_MIN] & 0x7f;
	if (rtc_24hr_mode) {
		tm->tm_hour = data[RTC_HOUR] & 0x1f;
	} else {
		tm->tm_hour = data[RTC_HOUR] & 0x0f;
		if (data[RTC_HOUR] & HOUR_PM_MASK)
			tm->tm_hour += 12;
	}

	tm->tm_wday = ffs(data[RTC_WEEKDAY] & 0x7f);
	tm->tm_mday = data[RTC_DATE] & 0x1f;
	tm->tm_mon = (data[RTC_MONTH] & 0x0f) - 1;
	tm->tm_year = (data[RTC_YEAR1] & 0x7f) + 100;
	tm->tm_yday = 0;
	tm->tm_isdst = 0;
}

static int s5m8767_tm_to_data(struct rtc_time *tm, u8 *data)
{
	data[RTC_SEC] = tm->tm_sec;
	data[RTC_MIN] = tm->tm_min;

	if (tm->tm_hour >= 12)
		data[RTC_HOUR] = tm->tm_hour | HOUR_PM_MASK;
	else
		data[RTC_HOUR] = tm->tm_hour & ~HOUR_PM_MASK;

	data[RTC_WEEKDAY] = 1 << tm->tm_wday;
	data[RTC_DATE] = tm->tm_mday;
	data[RTC_MONTH] = tm->tm_mon + 1;
	data[RTC_YEAR1] = tm->tm_year - 100;

	return 0;
}

/*
 * Read RTC_UDR_CON register and wait till UDR field is cleared.
 * This indicates that time/alarm update ended.
 */
static int s5m8767_wait_for_udr_update(struct s5m_rtc_info *info)
{
	int ret, retry = UDR_READ_RETRY_CNT;
	unsigned int data;

	do {
		ret = regmap_read(info->regmap, info->regs->udr_update, &data);
	} while (--retry && (data & info->regs->autoclear_udr_mask) && !ret);

	if (!retry)
		dev_err(info->dev, "waiting for UDR update, reached max number of retries\n");

	return ret;
}

/* One operation on a chip with udr_exclusive_mask, see there. */
static int s5m_rtc_udr_exclusive(struct s5m_rtc_info *info, unsigned int op)
{
	int ret;

	/* Not regmap_update_bits(): the write must happen even for no change */
	ret = regmap_write_bits(info->regmap, info->regs->udr_update,
				info->regs->udr_exclusive_mask, op);
	if (ret < 0) {
		dev_err(info->dev, "failed to write update reg(%d)\n", ret);
		return ret;
	}

	usleep_range(1000, 1100);

	return 0;
}

/* Alarm 0 registers, through the read buffer where the chip needs that. */
static int s5m_rtc_read_alarm_regs(struct s5m_rtc_info *info, u8 *data)
{
	int ret;

	if (info->regs->udr_exclusive_mask) {
		ret = s5m_rtc_udr_exclusive(info,
					    info->regs->read_time_udr_mask);
		if (ret < 0)
			return ret;
	}

	return regmap_bulk_read(info->regmap, info->regs->alarm0, data,
				info->regs->regs_count);
}

static int s5m_check_pending_alarm_interrupt(struct s5m_rtc_info *info,
					     struct rtc_wkalrm *alarm)
{
	int ret;
	unsigned int val;

	switch (info->device_type) {
	case S5M8767X:
		ret = regmap_read(info->regmap, S5M_RTC_STATUS, &val);
		val &= S5M_ALARM0_STATUS;
		break;
	case S2MPG10:
	case S2MPS15X:
	case S2MPS14X:
	case S2MPS13X:
		ret = regmap_read(info->s5m87xx->regmap_pmic, S2MPS14_REG_ST2,
				&val);
		val &= S2MPS_ALARM0_STATUS;
		break;
	case S2MPS16X:
		ret = regmap_read(info->s5m87xx->regmap_pmic, S2MPS16_REG_ST2,
				  &val);
		val &= S2MPS_ALARM0_STATUS;
		break;
	default:
		return -EINVAL;
	}
	if (ret < 0)
		return ret;

	if (val)
		alarm->pending = 1;
	else
		alarm->pending = 0;

	return 0;
}

static int s5m8767_rtc_set_time_reg(struct s5m_rtc_info *info)
{
	int ret;

	if (info->regs->udr_exclusive_mask)
		return s5m_rtc_udr_exclusive(info,
					     info->regs->write_time_udr_mask);

	ret = regmap_set_bits(info->regmap, info->regs->udr_update,
			      info->regs->write_time_udr_mask);
	if (ret < 0) {
		dev_err(info->dev, "failed to write update reg(%d)\n", ret);
		return ret;
	}

	ret = s5m8767_wait_for_udr_update(info);

	return ret;
}

static int s5m8767_rtc_set_alarm_reg(struct s5m_rtc_info *info)
{
	int ret;
	unsigned int udr_mask;

	udr_mask = info->regs->write_alarm_udr_mask;
	switch (info->device_type) {
	case S5M8767X:
		udr_mask |= S5M_RTC_TIME_EN_MASK;
		break;
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		/* No exceptions needed */
		break;
	default:
		return -EINVAL;
	}

	if (info->regs->udr_exclusive_mask)
		return s5m_rtc_udr_exclusive(info,
					     info->regs->write_alarm_udr_mask);

	ret = regmap_update_bits(info->regmap, info->regs->udr_update,
				 udr_mask, info->regs->write_alarm_udr_mask);
	if (ret < 0) {
		dev_err(info->dev, "%s: fail to write update reg(%d)\n",
			__func__, ret);
		return ret;
	}

	ret = s5m8767_wait_for_udr_update(info);

	/* On S2MPS13 the AUDR is not auto-cleared */
	if (info->device_type == S2MPS13X)
		regmap_clear_bits(info->regmap, info->regs->udr_update,
				  S2MPS13_RTC_AUDR_MASK);

	return ret;
}

/*
 * The S2MPS16 is left as found at probe. If its RTC was not in binary 24 hour
 * mode then (it lost power; the vendor driver sets a default time in that
 * case), the mode is set here, before the first time or alarm is written.
 */
static int s5m_rtc_set_24hr_mode(struct s5m_rtc_info *info)
{
	int ret;

	if (info->rtc_24hr_mode)
		return 0;

	ret = regmap_write(info->regmap, info->regs->ctrl, MODEL24_MASK);
	if (ret < 0)
		return ret;

	ret = s5m8767_rtc_set_alarm_reg(info);
	if (ret < 0)
		return ret;

	info->rtc_24hr_mode = 1;

	return 0;
}

static int s5m_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[RTC_MAX_NUM_TIME_REGS];
	int ret;

	if (info->regs->udr_exclusive_mask) {
		ret = s5m_rtc_udr_exclusive(info,
					    info->regs->read_time_udr_mask);
		if (ret)
			return ret;
	} else if (info->regs->read_time_udr_mask) {
		ret = regmap_set_bits(info->regmap, info->regs->udr_update,
				      info->regs->read_time_udr_mask);
		if (ret) {
			dev_err(dev,
				"Failed to prepare registers for time reading: %d\n",
				ret);
			return ret;
		}
	}
	ret = regmap_bulk_read(info->regmap, info->regs->time, data,
			info->regs->regs_count);
	if (ret < 0)
		return ret;

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		s5m8767_data_to_tm(data, tm, info->rtc_24hr_mode);
		break;

	default:
		return -EINVAL;
	}

	dev_dbg(dev, "%s: %ptR(%d)\n", __func__, tm, tm->tm_wday);

	return 0;
}

static int s5m_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[RTC_MAX_NUM_TIME_REGS];
	int ret = 0;

	ret = s5m_rtc_set_24hr_mode(info);
	if (ret < 0)
		return ret;

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		ret = s5m8767_tm_to_data(tm, data);
		break;
	default:
		return -EINVAL;
	}

	if (ret < 0)
		return ret;

	dev_dbg(dev, "%s: %ptR(%d)\n", __func__, tm, tm->tm_wday);

	ret = regmap_raw_write(info->regmap, info->regs->time, data,
			info->regs->regs_count);
	if (ret < 0)
		return ret;

	ret = s5m8767_rtc_set_time_reg(info);

	return ret;
}

static int s5m_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[RTC_MAX_NUM_TIME_REGS];
	int ret, i;

	ret = s5m_rtc_read_alarm_regs(info, data);
	if (ret < 0)
		return ret;

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		s5m8767_data_to_tm(data, &alrm->time, info->rtc_24hr_mode);
		alrm->enabled = 0;
		for (i = 0; i < info->regs->regs_count; i++) {
			if (data[i] & ALARM_ENABLE_MASK) {
				alrm->enabled = 1;
				break;
			}
		}
		break;

	default:
		return -EINVAL;
	}

	dev_dbg(dev, "%s: %ptR(%d)\n", __func__, &alrm->time, alrm->time.tm_wday);

	return s5m_check_pending_alarm_interrupt(info, alrm);
}

static int s5m_rtc_stop_alarm(struct s5m_rtc_info *info)
{
	u8 data[RTC_MAX_NUM_TIME_REGS];
	int ret, i;
	struct rtc_time tm;

	ret = s5m_rtc_read_alarm_regs(info, data);
	if (ret < 0)
		return ret;

	s5m8767_data_to_tm(data, &tm, info->rtc_24hr_mode);
	dev_dbg(info->dev, "%s: %ptR(%d)\n", __func__, &tm, tm.tm_wday);

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		for (i = 0; i < info->regs->regs_count; i++)
			data[i] &= ~ALARM_ENABLE_MASK;

		ret = regmap_raw_write(info->regmap, info->regs->alarm0, data,
				info->regs->regs_count);
		if (ret < 0)
			return ret;

		ret = s5m8767_rtc_set_alarm_reg(info);

		break;

	default:
		return -EINVAL;
	}

	return ret;
}

static int s5m_rtc_start_alarm(struct s5m_rtc_info *info)
{
	int ret;
	u8 data[RTC_MAX_NUM_TIME_REGS];
	struct rtc_time tm;

	ret = s5m_rtc_read_alarm_regs(info, data);
	if (ret < 0)
		return ret;

	s5m8767_data_to_tm(data, &tm, info->rtc_24hr_mode);
	dev_dbg(info->dev, "%s: %ptR(%d)\n", __func__, &tm, tm.tm_wday);

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		data[RTC_SEC] |= ALARM_ENABLE_MASK;
		data[RTC_MIN] |= ALARM_ENABLE_MASK;
		data[RTC_HOUR] |= ALARM_ENABLE_MASK;
		data[RTC_WEEKDAY] &= ~ALARM_ENABLE_MASK;
		if (data[RTC_DATE] & 0x1f)
			data[RTC_DATE] |= ALARM_ENABLE_MASK;
		if (data[RTC_MONTH] & 0xf)
			data[RTC_MONTH] |= ALARM_ENABLE_MASK;
		if (data[RTC_YEAR1] & 0x7f)
			data[RTC_YEAR1] |= ALARM_ENABLE_MASK;

		ret = regmap_raw_write(info->regmap, info->regs->alarm0, data,
				info->regs->regs_count);
		if (ret < 0)
			return ret;
		ret = s5m8767_rtc_set_alarm_reg(info);

		break;

	default:
		return -EINVAL;
	}

	return ret;
}

static int s5m_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	u8 data[RTC_MAX_NUM_TIME_REGS];
	int ret;

	ret = s5m_rtc_set_24hr_mode(info);
	if (ret < 0)
		return ret;

	switch (info->device_type) {
	case S5M8767X:
	case S2MPG10:
	case S2MPS15X:
	case S2MPS16X:
	case S2MPS14X:
	case S2MPS13X:
		s5m8767_tm_to_data(&alrm->time, data);
		break;

	default:
		return -EINVAL;
	}

	dev_dbg(dev, "%s: %ptR(%d)\n", __func__, &alrm->time, alrm->time.tm_wday);

	ret = s5m_rtc_stop_alarm(info);
	if (ret < 0)
		return ret;

	ret = regmap_raw_write(info->regmap, info->regs->alarm0, data,
			info->regs->regs_count);
	if (ret < 0)
		return ret;

	ret = s5m8767_rtc_set_alarm_reg(info);
	if (ret < 0)
		return ret;

	if (alrm->enabled)
		ret = s5m_rtc_start_alarm(info);

	return ret;
}

static int s5m_rtc_alarm_irq_enable(struct device *dev,
				    unsigned int enabled)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);

	if (enabled)
		return s5m_rtc_start_alarm(info);
	else
		return s5m_rtc_stop_alarm(info);
}

static irqreturn_t s5m_rtc_alarm_irq(int irq, void *data)
{
	struct s5m_rtc_info *info = data;

	rtc_update_irq(info->rtc_dev, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static const struct rtc_class_ops s5m_rtc_ops = {
	.read_time = s5m_rtc_read_time,
	.set_time = s5m_rtc_set_time,
	.read_alarm = s5m_rtc_read_alarm,
	.set_alarm = s5m_rtc_set_alarm,
	.alarm_irq_enable = s5m_rtc_alarm_irq_enable,
};

static int s5m8767_rtc_init_reg(struct s5m_rtc_info *info)
{
	u8 data[2];
	int ret;

	switch (info->device_type) {
	case S5M8767X:
		/* UDR update time. Default of 7.32 ms is too long. */
		ret = regmap_update_bits(info->regmap, S5M_RTC_UDR_CON,
				S5M_RTC_UDR_T_MASK, S5M_RTC_UDR_T_450_US);
		if (ret < 0)
			dev_err(info->dev, "%s: fail to change UDR time: %d\n",
					__func__, ret);

		/* Set RTC control register : Binary mode, 24hour mode */
		data[0] = (1 << BCD_EN_SHIFT) | (1 << MODEL24_SHIFT);
		data[1] = (0 << BCD_EN_SHIFT) | (1 << MODEL24_SHIFT);

		ret = regmap_raw_write(info->regmap, S5M_ALARM0_CONF, data, 2);
		break;

	case S2MPG10:
	case S2MPS15X:
	case S2MPS14X:
	case S2MPS13X:
		data[0] = (0 << BCD_EN_SHIFT) | (1 << MODEL24_SHIFT);
		ret = regmap_write(info->regmap, info->regs->ctrl, data[0]);
		if (ret < 0)
			break;

		/*
		 * Should set WUDR & (RUDR or AUDR) bits to high after writing
		 * RTC_CTRL register like writing Alarm registers. We can't find
		 * the description from datasheet but vendor code does that
		 * really.
		 */
		ret = s5m8767_rtc_set_alarm_reg(info);
		break;

	default:
		return -EINVAL;
	}

	info->rtc_24hr_mode = 1;
	if (ret < 0)
		return dev_err_probe(info->dev, ret,
				     "%s: fail to write controlm reg\n",
				     __func__);

	return ret;
}

/*
 * WTSR restarts the phone when the PMIC loses PS_HOLD without having been told
 * to power off, SMPL when the battery drops out for a moment. Samsung's kernel
 * switches both on from its device tree and off again in its shutdown hook;
 * the same here, and only when the device tree asks for it. The timer values
 * are the raw register fields.
 */
static int s2mps16_rtc_init_wtsr_smpl(struct s5m_rtc_info *info)
{
	struct device_node *np = info->dev->parent->of_node;
	unsigned int cur, val = 0;
	u32 timer;
	int ret;

	if (!of_property_read_u32(np, "samsung,s2mps16-wtsr-timer", &timer)) {
		if (!FIELD_FIT(S2MPS16_WTSRT_MASK, timer))
			return -EINVAL;
		val |= WTSR_ENABLE_MASK | FIELD_PREP(S2MPS16_WTSRT_MASK, timer);
	}

	if (!of_property_read_u32(np, "samsung,s2mps16-smpl-timer", &timer)) {
		if (!FIELD_FIT(S2MPS16_SMPLT_MASK, timer))
			return -EINVAL;
		val |= SMPL_ENABLE_MASK | FIELD_PREP(S2MPS16_SMPLT_MASK, timer);
	}

	if (!val)
		return 0;

	ret = regmap_read(info->regmap, S2MPS_WTSR_SMPL_CNTL, &cur);
	if (ret < 0)
		return ret;

	if (val != cur) {
		ret = regmap_write(info->regmap, S2MPS_WTSR_SMPL_CNTL, val);
		if (ret < 0)
			return ret;

		dev_info(info->dev, "WTSR/SMPL register 0x%02x -> 0x%02x\n",
			 cur, val);
	}

	info->wtsr_smpl_enabled = true;

	return 0;
}

/*
 * The registers are read and reported. The only write is the one every read
 * of the time starts with: the read buffer is latched first, as the vendor
 * driver does before it looks at the control register.
 */
static int s2mps16_rtc_init_reg(struct s5m_rtc_info *info)
{
	unsigned int ctrl, wtsr_smpl, udr, cap_sel;
	int ret;

	ret = regmap_read(info->regmap, S2MPS_RTC_UDR_CON, &udr);
	if (!ret)
		ret = s5m_rtc_udr_exclusive(info,
					    info->regs->read_time_udr_mask);
	if (!ret)
		ret = regmap_read(info->regmap, S2MPS_RTC_CTRL, &ctrl);
	if (!ret)
		ret = regmap_read(info->regmap, S2MPS_WTSR_SMPL_CNTL,
				  &wtsr_smpl);
	if (!ret)
		ret = regmap_read(info->regmap, S2MPS_RSVD, &cap_sel);
	if (ret < 0)
		return dev_err_probe(info->dev, ret,
				     "failed to read the RTC registers\n");

	dev_info(info->dev,
		 "S2MPS16 RTC: ctrl 0x%02x wtsr_smpl 0x%02x update 0x%02x cap_sel 0x%02x\n",
		 ctrl, wtsr_smpl, udr, cap_sel);

	if ((ctrl & (BCD_EN_MASK | MODEL24_MASK)) == MODEL24_MASK)
		info->rtc_24hr_mode = 1;
	else
		dev_warn(info->dev,
			 "not in binary 24 hour mode: the RTC lost power, its time is not valid\n");

	return 0;
}

static void s5m_rtc_shutdown(struct platform_device *pdev)
{
	struct s5m_rtc_info *info = platform_get_drvdata(pdev);

	if (!info || !info->wtsr_smpl_enabled)
		return;

	if (regmap_clear_bits(info->regmap, S2MPS_WTSR_SMPL_CNTL,
			      WTSR_ENABLE_MASK | SMPL_ENABLE_MASK))
		dev_err(info->dev, "failed to disable WTSR/SMPL\n");
}

static int s5m_rtc_restart_s2mpg10(struct sys_off_data *data)
{
	struct s5m_rtc_info *info = data->cb_data;
	int ret;

	if (data->mode != REBOOT_COLD && data->mode != REBOOT_HARD)
		return NOTIFY_DONE;

	/*
	 * Arm watchdog with maximum timeout (2 seconds), and perform full reset
	 * on expiry.
	 */
	ret = regmap_set_bits(info->regmap, S2MPG10_RTC_WTSR,
			      (S2MPG10_WTSR_COLDTIMER | S2MPG10_WTSR_COLDRST
			       | S2MPG10_WTSR_WTSRT | S2MPG10_WTSR_WTSR_EN));

	return ret ? NOTIFY_BAD : NOTIFY_DONE;
}

static int s5m_rtc_probe(struct platform_device *pdev)
{
	struct sec_pmic_dev *s5m87xx = dev_get_drvdata(pdev->dev.parent);
	enum sec_device_type device_type =
		platform_get_device_id(pdev)->driver_data;
	struct s5m_rtc_info *info;
	int ret, alarm_irq;

	info = devm_kzalloc(&pdev->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->regmap = dev_get_regmap(pdev->dev.parent, "rtc");
	if (!info->regmap) {
		const struct regmap_config *regmap_cfg;
		struct i2c_client *i2c;

		switch (device_type) {
		case S2MPS15X:
			regmap_cfg = &s2mps14_rtc_regmap_config;
			info->regs = &s2mps15_rtc_regs;
			alarm_irq = S2MPS14_IRQ_RTCA0;
			break;
		case S2MPS16X:
			regmap_cfg = &s2mps14_rtc_regmap_config;
			info->regs = &s2mps16_rtc_regs;
			alarm_irq = S2MPS16_IRQ_RTCA0;
			break;
		case S2MPS14X:
			regmap_cfg = &s2mps14_rtc_regmap_config;
			info->regs = &s2mps14_rtc_regs;
			alarm_irq = S2MPS14_IRQ_RTCA0;
			break;
		case S2MPS13X:
			regmap_cfg = &s2mps14_rtc_regmap_config;
			info->regs = &s2mps13_rtc_regs;
			alarm_irq = S2MPS14_IRQ_RTCA0;
			break;
		case S5M8767X:
			regmap_cfg = &s5m_rtc_regmap_config;
			info->regs = &s5m_rtc_regs;
			alarm_irq = S5M8767_IRQ_RTCA1;
			break;
		default:
			return dev_err_probe(&pdev->dev, -ENODEV,
					     "Unsupported device type %d\n",
					     device_type);
		}

		i2c = devm_i2c_new_dummy_device(&pdev->dev,
						s5m87xx->i2c->adapter,
						RTC_I2C_ADDR);
		if (IS_ERR(i2c))
			return dev_err_probe(&pdev->dev, PTR_ERR(i2c),
					     "Failed to allocate I2C\n");

		info->regmap = devm_regmap_init_i2c(i2c, regmap_cfg);
		if (IS_ERR(info->regmap))
			return dev_err_probe(&pdev->dev, PTR_ERR(info->regmap),
					     "Failed to allocate regmap\n");
	} else if (device_type == S2MPG10) {
		info->regs = &s2mpg10_rtc_regs;
		alarm_irq = S2MPG10_IRQ_RTCA0;
	} else {
		return dev_err_probe(&pdev->dev, -ENODEV,
				     "Unsupported device type %d\n",
				     device_type);
	}

	info->dev = &pdev->dev;
	info->s5m87xx = s5m87xx;
	info->device_type = device_type;

	if (s5m87xx->irq_data) {
		info->irq = regmap_irq_get_virq(s5m87xx->irq_data, alarm_irq);
		if (info->irq <= 0)
			return dev_err_probe(&pdev->dev, -EINVAL,
					     "Failed to get virtual IRQ %d\n",
					     alarm_irq);
	}

	platform_set_drvdata(pdev, info);

	if (device_type == S2MPS16X)
		ret = s2mps16_rtc_init_reg(info);
	else
		ret = s5m8767_rtc_init_reg(info);
	if (ret)
		return ret;

	info->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(info->rtc_dev))
		return PTR_ERR(info->rtc_dev);

	info->rtc_dev->ops = &s5m_rtc_ops;

	info->rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_2000;
	info->rtc_dev->range_max = RTC_TIMESTAMP_END_2099;

	if (!info->irq) {
		clear_bit(RTC_FEATURE_ALARM, info->rtc_dev->features);
	} else {
		ret = devm_request_threaded_irq(&pdev->dev, info->irq, NULL,
						s5m_rtc_alarm_irq, 0, "rtc-alarm0",
						info);
		if (ret < 0)
			return dev_err_probe(&pdev->dev, ret,
					     "Failed to request alarm IRQ %d\n",
					     info->irq);

		ret = devm_device_init_wakeup(&pdev->dev);
		if (ret < 0)
			return dev_err_probe(&pdev->dev, ret,
					     "Failed to init wakeup\n");
	}

	if (of_device_is_system_power_controller(pdev->dev.parent->of_node) &&
	    info->device_type == S2MPG10) {
		ret = devm_register_sys_off_handler(&pdev->dev,
						    SYS_OFF_MODE_RESTART,
						    SYS_OFF_PRIO_HIGH + 1,
						    s5m_rtc_restart_s2mpg10,
						    info);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
				       "Failed to register restart handler\n");
	}

	ret = devm_rtc_register_device(info->rtc_dev);
	if (ret)
		return ret;

	/* Last, so that the shutdown hook exists once this is switched on */
	if (device_type == S2MPS16X) {
		ret = s2mps16_rtc_init_wtsr_smpl(info);
		if (ret < 0)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to set up WTSR/SMPL\n");
	}

	return 0;
}

#ifdef CONFIG_PM_SLEEP
static int s5m_rtc_resume(struct device *dev)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	int ret = 0;

	if (info->irq && device_may_wakeup(dev))
		ret = disable_irq_wake(info->irq);

	return ret;
}

static int s5m_rtc_suspend(struct device *dev)
{
	struct s5m_rtc_info *info = dev_get_drvdata(dev);
	int ret = 0;

	if (info->irq && device_may_wakeup(dev))
		ret = enable_irq_wake(info->irq);

	return ret;
}
#endif /* CONFIG_PM_SLEEP */

static SIMPLE_DEV_PM_OPS(s5m_rtc_pm_ops, s5m_rtc_suspend, s5m_rtc_resume);

static const struct platform_device_id s5m_rtc_id[] = {
	{ "s5m-rtc",		S5M8767X },
	{ "s2mpg10-rtc",	S2MPG10 },
	{ "s2mps13-rtc",	S2MPS13X },
	{ "s2mps14-rtc",	S2MPS14X },
	{ "s2mps15-rtc",	S2MPS15X },
	{ "s2mps16-rtc",	S2MPS16X },
	{ },
};
MODULE_DEVICE_TABLE(platform, s5m_rtc_id);

static struct platform_driver s5m_rtc_driver = {
	.driver		= {
		.name	= "s5m-rtc",
		.pm	= &s5m_rtc_pm_ops,
	},
	.probe		= s5m_rtc_probe,
	.shutdown	= s5m_rtc_shutdown,
	.id_table	= s5m_rtc_id,
};

module_platform_driver(s5m_rtc_driver);

/* Module information */
MODULE_AUTHOR("Sangbeom Kim <sbkim73@samsung.com>");
MODULE_DESCRIPTION("Samsung S5M/S2MPS14 RTC driver");
MODULE_LICENSE("GPL");
