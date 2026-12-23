// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos SoC series PCIe PHY driver
 *
 * Phy provider for PCIe controller on Exynos SoC series
 *
 * Copyright (C) 2017-2020 Samsung Electronics Co., Ltd.
 * Jaehoon Chung <jh80.chung@samsung.com>
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>

#define PCIE_PHY_OFFSET(x)		((x) * 0x4)

/* Sysreg FSYS register offsets and bits for Exynos5433 */
#define PCIE_EXYNOS5433_PHY_MAC_RESET		0x0208
#define PCIE_MAC_RESET_MASK			0xFF
#define PCIE_MAC_RESET				BIT(4)
#define PCIE_EXYNOS5433_PHY_L1SUB_CM_CON	0x1010
#define PCIE_REFCLK_GATING_EN			BIT(0)
#define PCIE_EXYNOS5433_PHY_COMMON_RESET	0x1020
#define PCIE_PHY_RESET				BIT(0)
#define PCIE_EXYNOS5433_PHY_GLOBAL_RESET	0x1040
#define PCIE_GLOBAL_RESET			BIT(0)
#define PCIE_REFCLK				BIT(1)
#define PCIE_REFCLK_MASK			0x16
#define PCIE_APP_REQ_EXIT_L1_MODE		BIT(5)

/* PMU PCIE PHY isolation control */
#define EXYNOS5433_PMU_PCIE_PHY_OFFSET		0x730

/* PMU PCIE PHY isolation control of the Exynos8890, one register per PHY */
#define EXYNOS8890_PMU_PCIE_PHY_OFFSET		0x71c

/* Exynos8890 PHY registers that hold power-down bits */
#define PCIE_EXYNOS8890_PHY_CMN_PD		PCIE_PHY_OFFSET(0x15)
#define PCIE_EXYNOS8890_PHY_CMN_PD_MASK		GENMASK(6, 3)
#define PCIE_EXYNOS8890_PHY_TRSV_PD0		PCIE_PHY_OFFSET(0x4e)
#define PCIE_EXYNOS8890_PHY_TRSV_PD0_ALL	0xff
#define PCIE_EXYNOS8890_PHY_TRSV_PD1		PCIE_PHY_OFFSET(0x4f)
#define PCIE_EXYNOS8890_PHY_TRSV_PD1_ALL	0x3f
#define PCIE_EXYNOS8890_PHY_TRSV_BASE		0x30
#define PCIE_EXYNOS8890_PHY_TX_AMPLITUDE	PCIE_PHY_OFFSET(0x5c)

struct exynos_pcie_phy_drvdata {
	const struct phy_ops *ops;
	bool has_fsysreg;
};

/* For Exynos pcie phy */
struct exynos_pcie_phy {
	void __iomem *base;
	struct regmap *pmureg;
	struct regmap *fsysreg;
};

static void exynos_pcie_phy_writel(void __iomem *base, u32 val, u32 offset)
{
	writel(val, base + offset);
}

/* Exynos5433 specific functions */
static int exynos5433_pcie_phy_init(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->pmureg, EXYNOS5433_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 1);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_APP_REQ_EXIT_L1_MODE, 0);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_L1SUB_CM_CON,
			   PCIE_REFCLK_GATING_EN, 0);

	regmap_update_bits(ep->fsysreg,	PCIE_EXYNOS5433_PHY_COMMON_RESET,
			   PCIE_PHY_RESET, 1);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_MAC_RESET,
			   PCIE_MAC_RESET, 0);

	/* PHY refclk 24MHz */
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_REFCLK_MASK, PCIE_REFCLK);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_GLOBAL_RESET,
			   PCIE_GLOBAL_RESET, 0);


	exynos_pcie_phy_writel(ep->base, 0x11, PCIE_PHY_OFFSET(0x3));

	/* band gap reference on */
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x20));
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x4b));

	/* jitter tuning */
	exynos_pcie_phy_writel(ep->base, 0x34, PCIE_PHY_OFFSET(0x4));
	exynos_pcie_phy_writel(ep->base, 0x02, PCIE_PHY_OFFSET(0x7));
	exynos_pcie_phy_writel(ep->base, 0x41, PCIE_PHY_OFFSET(0x21));
	exynos_pcie_phy_writel(ep->base, 0x7F, PCIE_PHY_OFFSET(0x14));
	exynos_pcie_phy_writel(ep->base, 0xC0, PCIE_PHY_OFFSET(0x15));
	exynos_pcie_phy_writel(ep->base, 0x61, PCIE_PHY_OFFSET(0x36));

	/* D0 uninit.. */
	exynos_pcie_phy_writel(ep->base, 0x44, PCIE_PHY_OFFSET(0x3D));

	/* 24MHz */
	exynos_pcie_phy_writel(ep->base, 0x94, PCIE_PHY_OFFSET(0x8));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x9));
	exynos_pcie_phy_writel(ep->base, 0x93, PCIE_PHY_OFFSET(0xA));
	exynos_pcie_phy_writel(ep->base, 0x6B, PCIE_PHY_OFFSET(0xC));
	exynos_pcie_phy_writel(ep->base, 0xA5, PCIE_PHY_OFFSET(0xF));
	exynos_pcie_phy_writel(ep->base, 0x34, PCIE_PHY_OFFSET(0x16));
	exynos_pcie_phy_writel(ep->base, 0xA3, PCIE_PHY_OFFSET(0x17));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x1A));
	exynos_pcie_phy_writel(ep->base, 0x71, PCIE_PHY_OFFSET(0x23));
	exynos_pcie_phy_writel(ep->base, 0x4C, PCIE_PHY_OFFSET(0x24));

	exynos_pcie_phy_writel(ep->base, 0x0E, PCIE_PHY_OFFSET(0x26));
	exynos_pcie_phy_writel(ep->base, 0x14, PCIE_PHY_OFFSET(0x7));
	exynos_pcie_phy_writel(ep->base, 0x48, PCIE_PHY_OFFSET(0x43));
	exynos_pcie_phy_writel(ep->base, 0x44, PCIE_PHY_OFFSET(0x44));
	exynos_pcie_phy_writel(ep->base, 0x03, PCIE_PHY_OFFSET(0x45));
	exynos_pcie_phy_writel(ep->base, 0xA7, PCIE_PHY_OFFSET(0x48));
	exynos_pcie_phy_writel(ep->base, 0x13, PCIE_PHY_OFFSET(0x54));
	exynos_pcie_phy_writel(ep->base, 0x04, PCIE_PHY_OFFSET(0x31));
	exynos_pcie_phy_writel(ep->base, 0, PCIE_PHY_OFFSET(0x32));

	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_COMMON_RESET,
			   PCIE_PHY_RESET, 0);
	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_MAC_RESET,
			   PCIE_MAC_RESET_MASK, PCIE_MAC_RESET);
	return 0;
}

static int exynos5433_pcie_phy_exit(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->fsysreg, PCIE_EXYNOS5433_PHY_L1SUB_CM_CON,
			   PCIE_REFCLK_GATING_EN, PCIE_REFCLK_GATING_EN);
	regmap_update_bits(ep->pmureg, EXYNOS5433_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 0);
	return 0;
}

static const struct phy_ops exynos5433_phy_ops = {
	.init		= exynos5433_pcie_phy_init,
	.exit		= exynos5433_pcie_phy_exit,
	.owner		= THIS_MODULE,
};

static const struct exynos_pcie_phy_drvdata exynos5433_pcie_phy_drvdata = {
	.ops		= &exynos5433_phy_ops,
	.has_fsysreg	= true,
};

/*
 * Exynos8890 specific functions
 *
 * Only the PHY's own register block and its isolation bit in the PMU are
 * handled here. The resets of this PHY are in the ELBI block of the PCIe
 * controller and its PCS has a register block of its own, so those steps of
 * the bring-up are done by the controller driver, in between .init and
 * .power_on.
 */

/* Reference clock 26 MHz, 2.5 GT/s */
static const u8 exynos8890_pcie_phy_cmn[] = {
	0x01, 0x0f, 0xa6, 0x31, 0x90, 0x62, 0x20, 0x00, 0x00, 0xa7, 0x0a,
	0x37, 0x20, 0x08, 0xef, 0xfc, 0x96, 0x14, 0x00, 0x10, 0x60, 0x01,
	0x00, 0x00, 0x04, 0x10,
};

static const u8 exynos8890_pcie_phy_trsv[] = {
	0x31, 0xf4, 0xf4, 0x80, 0x25, 0x40, 0xd8, 0x03, 0x35, 0x55, 0x4c,
	0xc3, 0x10, 0x54, 0x70, 0xc5, 0x00, 0x2f, 0x38, 0xa4, 0x00, 0x3b,
	0x30, 0x9a, 0x64, 0x00, 0x1f, 0x83, 0x1b, 0x01, 0xe0, 0x00, 0x00,
	0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1d, 0x00,
};

static void exynos8890_pcie_phy_power_down(struct exynos_pcie_phy *ep,
					   bool down)
{
	u32 val;

	val = readl(ep->base + PCIE_EXYNOS8890_PHY_CMN_PD);
	if (down)
		val |= PCIE_EXYNOS8890_PHY_CMN_PD_MASK;
	else
		val &= ~PCIE_EXYNOS8890_PHY_CMN_PD_MASK;
	exynos_pcie_phy_writel(ep->base, val, PCIE_EXYNOS8890_PHY_CMN_PD);
	exynos_pcie_phy_writel(ep->base,
			       down ? PCIE_EXYNOS8890_PHY_TRSV_PD0_ALL : 0,
			       PCIE_EXYNOS8890_PHY_TRSV_PD0);
	exynos_pcie_phy_writel(ep->base,
			       down ? PCIE_EXYNOS8890_PHY_TRSV_PD1_ALL : 0,
			       PCIE_EXYNOS8890_PHY_TRSV_PD1);
}

static int exynos8890_pcie_phy_init(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->pmureg, EXYNOS8890_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 1);
	exynos8890_pcie_phy_power_down(ep, false);

	return 0;
}

static int exynos8890_pcie_phy_power_on(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(exynos8890_pcie_phy_cmn); i++)
		exynos_pcie_phy_writel(ep->base, exynos8890_pcie_phy_cmn[i],
				       PCIE_PHY_OFFSET(i));

	for (i = 0; i < ARRAY_SIZE(exynos8890_pcie_phy_trsv); i++)
		exynos_pcie_phy_writel(ep->base, exynos8890_pcie_phy_trsv[i],
				       PCIE_PHY_OFFSET(PCIE_EXYNOS8890_PHY_TRSV_BASE + i));

	exynos_pcie_phy_writel(ep->base, 0x14,
			       PCIE_EXYNOS8890_PHY_TX_AMPLITUDE);

	return 0;
}

static int exynos8890_pcie_phy_power_off(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	exynos8890_pcie_phy_power_down(ep, true);

	return 0;
}

static int exynos8890_pcie_phy_exit(struct phy *phy)
{
	struct exynos_pcie_phy *ep = phy_get_drvdata(phy);

	regmap_update_bits(ep->pmureg, EXYNOS8890_PMU_PCIE_PHY_OFFSET,
			   BIT(0), 0);

	return 0;
}

static const struct phy_ops exynos8890_phy_ops = {
	.init		= exynos8890_pcie_phy_init,
	.power_on	= exynos8890_pcie_phy_power_on,
	.power_off	= exynos8890_pcie_phy_power_off,
	.exit		= exynos8890_pcie_phy_exit,
	.owner		= THIS_MODULE,
};

static const struct exynos_pcie_phy_drvdata exynos8890_pcie_phy_drvdata = {
	.ops		= &exynos8890_phy_ops,
};

static const struct of_device_id exynos_pcie_phy_match[] = {
	{
		.compatible = "samsung,exynos5433-pcie-phy",
		.data = &exynos5433_pcie_phy_drvdata,
	}, {
		.compatible = "samsung,exynos8890-pcie-phy",
		.data = &exynos8890_pcie_phy_drvdata,
	},
	{},
};

static int exynos_pcie_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct exynos_pcie_phy_drvdata *drvdata;
	struct exynos_pcie_phy *exynos_phy;
	struct phy *generic_phy;
	struct phy_provider *phy_provider;

	drvdata = of_device_get_match_data(dev);
	if (!drvdata)
		return -ENODEV;

	exynos_phy = devm_kzalloc(dev, sizeof(*exynos_phy), GFP_KERNEL);
	if (!exynos_phy)
		return -ENOMEM;

	exynos_phy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(exynos_phy->base))
		return PTR_ERR(exynos_phy->base);

	exynos_phy->pmureg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"samsung,pmu-syscon");
	if (IS_ERR(exynos_phy->pmureg)) {
		dev_err(&pdev->dev, "PMU regmap lookup failed.\n");
		return PTR_ERR(exynos_phy->pmureg);
	}

	if (drvdata->has_fsysreg) {
		exynos_phy->fsysreg =
			syscon_regmap_lookup_by_phandle(dev->of_node,
							"samsung,fsys-sysreg");
		if (IS_ERR(exynos_phy->fsysreg)) {
			dev_err(&pdev->dev, "FSYS sysreg regmap lookup failed.\n");
			return PTR_ERR(exynos_phy->fsysreg);
		}
	}

	generic_phy = devm_phy_create(dev, dev->of_node, drvdata->ops);
	if (IS_ERR(generic_phy)) {
		dev_err(dev, "failed to create PHY\n");
		return PTR_ERR(generic_phy);
	}

	phy_set_drvdata(generic_phy, exynos_phy);
	phy_provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(phy_provider);
}

static struct platform_driver exynos_pcie_phy_driver = {
	.probe	= exynos_pcie_phy_probe,
	.driver = {
		.of_match_table	= exynos_pcie_phy_match,
		.name		= "exynos_pcie_phy",
		.suppress_bind_attrs = true,
	}
};
builtin_platform_driver(exynos_pcie_phy_driver);
