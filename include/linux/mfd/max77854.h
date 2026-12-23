/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Maxim MAX77854 (Samsung Galaxy S7): registers of its four I2C addresses.
 *
 * Layout from Samsung's include/linux/mfd/max77854-private.h,
 * include/linux/battery/charger/max77854_charger.h and
 * drivers/motor/max77854_haptic.c (SM-G935 3.18 kernel).
 */
#ifndef __LINUX_MFD_MAX77854_H
#define __LINUX_MFD_MAX77854_H

#include <linux/bits.h>

/* PMIC (top level, haptic, RGB LED), address 0x66 */
#define MAX77854_PMIC_REG_PMICID1	0x00
#define MAX77854_PMIC_REG_PMICREV	0x01
#define  MAX77854_PMICREV_REV		GENMASK(2, 0)
#define  MAX77854_PMICREV_VER		GENMASK(7, 3)
#define MAX77854_PMIC_REG_MAINCTRL1	0x02
#define  MAX77854_MAINCTRL1_BIASEN	BIT(7)
#define MAX77854_PMIC_REG_MCONFIG	0x10	/* motor driver */
#define  MAX77854_MCONFIG_PDIV		GENMASK(1, 0)
#define  MAX77854_MCONFIG_PDIV_128	2
#define  MAX77854_MCONFIG_INT_PWM	BIT(5)	/* 0: PWM from the SoC */
#define  MAX77854_MCONFIG_MEN		BIT(6)
#define  MAX77854_MCONFIG_LRA		BIT(7)
#define MAX77854_PMIC_REG_INTSRC	0x22
#define MAX77854_PMIC_REG_INTSRC_MASK	0x23
/* bits of the two, and the interrupt numbers of the PMIC's interrupt chip */
#define  MAX77854_IRQ_CHG		0
#define  MAX77854_IRQ_TOP		1
#define  MAX77854_IRQ_FG		2
#define  MAX77854_IRQ_MUIC		3
#define MAX77854_PMIC_REG_SYSTEM_INT	0x24	/* clears on read */
#define MAX77854_PMIC_REG_SYSTEM_INT_MASK 0x26
#define MAX77854_PMIC_REG_TOPSYS_STAT	0x28
#define MAX77854_PMIC_REG_LEDEN		0x30
#define  MAX77854_LEDEN_OFF		0
#define  MAX77854_LEDEN_ON		1
#define  MAX77854_LEDEN_BLINK		2
#define  MAX77854_LEDEN_MASK		3	/* two bits per LED */
#define MAX77854_PMIC_REG_LED0BRT	0x31	/* LED1..3BRT follow */
#define MAX77854_PMIC_REG_LEDRMP	0x36
#define MAX77854_PMIC_REG_LEDBLNK	0x38
#define MAX77854_PMIC_REG_MAX		0x38

/* MUIC, address 0x25 */
#define MAX77854_MUIC_REG_STATUS1	0x04
#define  MAX77854_STATUS1_ADC		GENMASK(4, 0)
#define  MAX77854_STATUS1_ADCERR	BIT(6)
#define  MAX77854_STATUS1_ADC1K		BIT(7)
#define MAX77854_MUIC_REG_STATUS2	0x05
#define  MAX77854_STATUS2_CHGTYP	GENMASK(2, 0)
#define  MAX77854_CHGTYP_NONE		0
#define  MAX77854_CHGTYP_USB		1
#define  MAX77854_CHGTYP_CDP		2
#define  MAX77854_CHGTYP_DEDICATED	3
#define  MAX77854_STATUS2_CHGDETRUN	BIT(3)
#define  MAX77854_STATUS2_DXOVP		BIT(5)
#define  MAX77854_STATUS2_VBVOLT	BIT(6)

#define MAX77854_MUIC_REG_CDETCTRL1	0x0a
#define  MAX77854_CDETCTRL1_CHGDETEN	BIT(0)
#define MAX77854_MUIC_REG_CTRL1		0x0c
#define  MAX77854_CTRL1_COM_MASK	GENMASK(5, 0)
#define  MAX77854_CTRL1_COM_USB		0x09

/* Charger, address 0x69 */
#define MAX77854_CHG_REG_INT		0xb0	/* clears on read */
#define MAX77854_CHG_REG_INT_MASK	0xb1
/* bits of the two, and the interrupt numbers of the charger's interrupt chip */
#define  MAX77854_CHG_IRQ_BYP		0
#define  MAX77854_CHG_IRQ_BATP		2
#define  MAX77854_CHG_IRQ_BAT		3
#define  MAX77854_CHG_IRQ_CHG		4
#define  MAX77854_CHG_IRQ_WCIN		5
#define  MAX77854_CHG_IRQ_CHGIN		6
#define  MAX77854_CHG_IRQ_AICL		7
#define MAX77854_CHG_REG_INT_OK		0xb2
#define  MAX77854_INT_OK_BYP		BIT(0)
#define  MAX77854_INT_OK_BATP		BIT(2)
#define  MAX77854_INT_OK_BAT		BIT(3)
#define  MAX77854_INT_OK_CHG		BIT(4)
#define  MAX77854_INT_OK_WCIN		BIT(5)
#define  MAX77854_INT_OK_CHGIN		BIT(6)
#define  MAX77854_INT_OK_AICL		BIT(7)
#define MAX77854_CHG_REG_DETAILS_00	0xb3
#define  MAX77854_DETAILS_00_WCIN	GENMASK(4, 3)
#define  MAX77854_DETAILS_00_CHGIN	GENMASK(6, 5)
#define  MAX77854_CHGIN_DTLS_OVLO	2
#define  MAX77854_CHGIN_DTLS_VALID	3
#define MAX77854_CHG_REG_DETAILS_01	0xb4
#define  MAX77854_DETAILS_01_CHG	GENMASK(3, 0)
#define  MAX77854_CHG_DTLS_TOPOFF	0x3
#define  MAX77854_CHG_DTLS_DONE		0x4
#define  MAX77854_DETAILS_01_BAT	GENMASK(6, 4)
#define MAX77854_CHG_REG_DETAILS_02	0xb5
#define  MAX77854_DETAILS_02_BYP_OCP	BIT(0)
#define MAX77854_CHG_REG_CNFG_00	0xb7
#define  MAX77854_CNFG_00_CHG		BIT(0)
#define  MAX77854_CNFG_00_OTG		BIT(1)
#define  MAX77854_CNFG_00_BUCK		BIT(2)
#define  MAX77854_CNFG_00_BOOST		BIT(3)
#define  MAX77854_CNFG_00_WDTEN		BIT(4)
#define MAX77854_CHG_REG_CNFG_01	0xb8
#define MAX77854_CHG_REG_CNFG_02	0xb9
#define  MAX77854_CNFG_02_CC		GENMASK(5, 0)
#define  MAX77854_CNFG_02_OTG_ILIM	GENMASK(7, 6)
#define MAX77854_CHG_REG_CNFG_04	0xbb
#define  MAX77854_CNFG_04_CV_PRM	GENMASK(5, 0)
#define MAX77854_CHG_REG_CNFG_06	0xbd
#define  MAX77854_CNFG_06_WDTCLR	BIT(0)
#define  MAX77854_CNFG_06_CHGPROT	GENMASK(3, 2)
#define MAX77854_CHG_REG_CNFG_09	0xc0
#define  MAX77854_CNFG_09_CHGIN_ILIM	GENMASK(6, 0)
#define MAX77854_CHG_REG_CNFG_10	0xc1
#define MAX77854_CHG_REG_CNFG_11	0xc2
#define  MAX77854_CNFG_11_5V		0x50
#define MAX77854_CHG_REG_CNFG_12	0xc3
#define MAX77854_CHG_REG_SAFEOUT_CTRL	0xc6
#define MAX77854_CHG_REG_MAX		0xc6

/*
 * Register fields from and to micro units, with the rounding of Samsung's
 * max77854_set_charge_current(), max77854_set_float_voltage() and
 * max77854_set_input_current().
 */

/* CNFG_02 CC: 50 mA steps, 0 to 2 all mean 100 mA */
static inline unsigned int max77854_cc_from_field(unsigned int field)
{
	return field <= 0x2 ? 100000 : field * 50000;
}

static inline unsigned int max77854_cc_to_field(unsigned int ua)
{
	return ua >= 3150000 ? 0x3f : ua / 50000;
}

/* CNFG_04 CV_PRM: 4.05 V and 12.5 mV steps up to 4.5 V */
static inline unsigned int max77854_cv_from_field(unsigned int field)
{
	return 4050000 + field * 12500;
}

static inline unsigned int max77854_cv_to_field(unsigned int uv)
{
	if (uv <= 4050000)
		return 0;

	return uv >= 4500000 ? 0x24 : (uv - 4050000) / 12500;
}

/* CNFG_09 CHGIN_ILIM: 33.3 mA steps, 0 to 3 all mean 100 mA */
static inline unsigned int max77854_ilim_from_field(unsigned int field)
{
	if (field <= 0x3)
		return 100000;

	return field >= 0x78 ? 4000000 : field * 100000 / 3;
}

static inline unsigned int max77854_ilim_to_field(unsigned int ua)
{
	unsigned int ma = ua / 1000, rest = ma % 100;

	if (ma >= 4000)
		return 0x78;

	return ma / 100 * 3 + (rest >= 67 ? 2 : rest >= 33 ? 1 : 0);
}

#endif
