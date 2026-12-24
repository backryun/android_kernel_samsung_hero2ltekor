// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2015 - 2016 Samsung Electronics Co., Ltd.
 *
 * Authors: Inha Song <ideal.song@samsung.com>
 *          Sylwester Nawrocki <s.nawrocki@samsung.com>
 *
 * Samsung Exynos SoC series Low Power Audio Subsystem driver.
 *
 * This module provides regmap for the Top SFR region and instantiates
 * devices for IP blocks like DMAC, I2S, UART.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/types.h>

/* LPASS Top register definitions */
#define SFR_LPASS_CORE_SW_RESET		0x08
#define  LPASS_SB_SW_RESET		BIT(11)
#define  LPASS_UART_SW_RESET		BIT(10)
#define  LPASS_PCM_SW_RESET		BIT(9)
#define  LPASS_I2S_SW_RESET		BIT(8)
#define  LPASS_WDT1_SW_RESET		BIT(4)
#define  LPASS_WDT0_SW_RESET		BIT(3)
#define  LPASS_TIMER_SW_RESET		BIT(2)
#define  LPASS_MEM_SW_RESET		BIT(1)
#define  LPASS_DMA_SW_RESET		BIT(0)

#define SFR_LPASS_INTR_CA5_MASK		0x48
#define SFR_LPASS_INTR_CPU_MASK		0x58
#define  LPASS_INTR_APM			BIT(9)
#define  LPASS_INTR_MIF			BIT(8)
#define  LPASS_INTR_TIMER		BIT(7)
#define  LPASS_INTR_DMA			BIT(6)
#define  LPASS_INTR_GPIO		BIT(5)
#define  LPASS_INTR_I2S			BIT(4)
#define  LPASS_INTR_PCM			BIT(3)
#define  LPASS_INTR_SLIMBUS		BIT(2)
#define  LPASS_INTR_UART		BIT(1)
#define  LPASS_INTR_SFR			BIT(0)

/**
 * struct exynos_lpass_variant - what differs between the SoCs
 * @resets: bits of SFR_LPASS_CORE_SW_RESET to pulse when the block is
 *	enabled, in this order
 * @num_resets: number of entries in @resets
 * @ca5_intr_mask: interrupt sources passed on to the audio processor
 * @cpu_intr_mask: interrupt sources passed on to the application processor
 * @keep_clocks: enable every clock of the node at probe and leave them
 *	on until the driver is unbound
 */
struct exynos_lpass_variant {
	const u32 *resets;
	unsigned int num_resets;
	u32 ca5_intr_mask;
	u32 cpu_intr_mask;
	bool keep_clocks;
};

struct exynos_lpass {
	/* pointer to the LPASS TOP regmap */
	struct regmap *top;
	struct clk *sfr0_clk;
	const struct exynos_lpass_variant *variant;

	/* with keep_clocks only */
	struct clk *mux;	/* source of the whole block: @osc or @pll */
	struct clk *osc;
	struct clk *pll;
	bool pll_released;
};

static bool pll_off_in_sleep;
module_param(pll_off_in_sleep, bool, 0644);
MODULE_PARM_DESC(pll_off_in_sleep, "Stop the audio PLL in system sleep (default N)");

static void exynos_lpass_core_sw_reset(struct exynos_lpass *lpass, int mask)
{
	unsigned int val = 0;

	regmap_read(lpass->top, SFR_LPASS_CORE_SW_RESET, &val);

	val &= ~mask;
	regmap_write(lpass->top, SFR_LPASS_CORE_SW_RESET, val);

	usleep_range(100, 150);

	val |= mask;
	regmap_write(lpass->top, SFR_LPASS_CORE_SW_RESET, val);
}

/*
 * Run the block from the oscillator in system sleep, so that its PLL can stop.
 *
 * No gate of the block is touched. The path to the registers of its clock
 * controller needs PCLK_SFR0, which Samsung's code never switches off either;
 * with that gate closed the next access is an external abort.
 *
 * The PLL is one of the clocks the probe enabled. This gives that reference
 * back and takes it again after sleep.
 */
static void exynos_lpass_pll_sleep(struct device *dev,
				   struct exynos_lpass *lpass)
{
	int ret;

	/* Still released if the PLL did not lock after the last sleep */
	if (!lpass->pll || !pll_off_in_sleep || lpass->pll_released)
		return;

	ret = clk_set_parent(lpass->mux, lpass->osc);
	if (ret) {
		dev_warn(dev, "the PLL stays on in sleep: %d\n", ret);
		return;
	}
	/* The switch takes a few cycles of both clocks */
	udelay(10);
	clk_disable_unprepare(lpass->pll);
	lpass->pll_released = true;
	/* Someone else may still hold it */
	dev_info_once(dev, "PLL %s in sleep\n",
		      __clk_is_enabled(lpass->pll) ? "still on" : "off");
}

static void exynos_lpass_pll_wake(struct device *dev,
				  struct exynos_lpass *lpass)
{
	int ret;

	if (!lpass->pll_released)
		return;

	/* Waits for the lock. On failure the block stays on the oscillator. */
	ret = clk_prepare_enable(lpass->pll);
	if (!ret) {
		lpass->pll_released = false;
		ret = clk_set_parent(lpass->mux, lpass->pll);
	}
	if (ret)
		dev_err(dev, "no audio PLL after sleep: %d\n", ret);
}

static void exynos_lpass_enable(struct exynos_lpass *lpass)
{
	const struct exynos_lpass_variant *variant = lpass->variant;
	unsigned int i;

	clk_prepare_enable(lpass->sfr0_clk);

	/* Unmask the interrupt sources this SoC uses */
	regmap_write(lpass->top, SFR_LPASS_INTR_CA5_MASK,
		     variant->ca5_intr_mask);

	regmap_write(lpass->top, SFR_LPASS_INTR_CPU_MASK,
		     variant->cpu_intr_mask);

	for (i = 0; i < variant->num_resets; i++)
		exynos_lpass_core_sw_reset(lpass, variant->resets[i]);
}

static void exynos_lpass_disable(struct exynos_lpass *lpass)
{
	/* Mask any unmasked IP interrupt sources */
	regmap_write(lpass->top, SFR_LPASS_INTR_CPU_MASK, 0);
	regmap_write(lpass->top, SFR_LPASS_INTR_CA5_MASK, 0);

	clk_disable_unprepare(lpass->sfr0_clk);
}

static const struct regmap_config exynos_lpass_reg_conf = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= 0xfc,
};

static void exynos_lpass_disable_lpass(void *data)
{
	struct platform_device *pdev = data;
	struct exynos_lpass *lpass = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	if (!pm_runtime_status_suspended(&pdev->dev))
		exynos_lpass_disable(lpass);
}

static int exynos_lpass_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_lpass *lpass;
	void __iomem *base_top;
	int ret;

	lpass = devm_kzalloc(dev, sizeof(*lpass), GFP_KERNEL);
	if (!lpass)
		return -ENOMEM;

	lpass->variant = of_device_get_match_data(dev);
	if (!lpass->variant)
		return -EINVAL;

	base_top = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base_top))
		return PTR_ERR(base_top);

	lpass->sfr0_clk = devm_clk_get(dev, "sfr0_ctrl");
	if (IS_ERR(lpass->sfr0_clk))
		return PTR_ERR(lpass->sfr0_clk);

	lpass->top = devm_regmap_init_mmio(dev, base_top,
					   &exynos_lpass_reg_conf);
	if (IS_ERR(lpass->top)) {
		dev_err(dev, "LPASS top regmap initialization failed\n");
		return PTR_ERR(lpass->top);
	}

	if (lpass->variant->keep_clocks) {
		struct clk_bulk_data *clks;

		lpass->mux = devm_clk_get(dev, "mux");
		if (IS_ERR(lpass->mux))
			return dev_err_probe(dev, PTR_ERR(lpass->mux), "mux\n");
		lpass->osc = devm_clk_get(dev, "oscclk");
		if (IS_ERR(lpass->osc))
			return dev_err_probe(dev, PTR_ERR(lpass->osc), "oscclk\n");
		lpass->pll = devm_clk_get(dev, "pll");
		if (IS_ERR(lpass->pll))
			return dev_err_probe(dev, PTR_ERR(lpass->pll), "pll\n");

		ret = devm_clk_bulk_get_all_enabled(dev, &clks);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to enable the clocks\n");
	}

	platform_set_drvdata(pdev, lpass);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	exynos_lpass_enable(lpass);

	ret = devm_add_action_or_reset(dev, exynos_lpass_disable_lpass, pdev);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static int __maybe_unused exynos_lpass_suspend(struct device *dev)
{
	struct exynos_lpass *lpass = dev_get_drvdata(dev);

	exynos_lpass_disable(lpass);
	exynos_lpass_pll_sleep(dev, lpass);

	return 0;
}

static int __maybe_unused exynos_lpass_resume(struct device *dev)
{
	struct exynos_lpass *lpass = dev_get_drvdata(dev);

	exynos_lpass_pll_wake(dev, lpass);
	exynos_lpass_enable(lpass);

	return 0;
}

static const struct dev_pm_ops lpass_pm_ops = {
	SET_RUNTIME_PM_OPS(exynos_lpass_suspend, exynos_lpass_resume, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				     pm_runtime_force_resume)
};

static const u32 exynos5433_lpass_resets[] = {
	LPASS_I2S_SW_RESET,
	LPASS_DMA_SW_RESET,
	LPASS_MEM_SW_RESET,
	LPASS_UART_SW_RESET,
};

static const struct exynos_lpass_variant exynos5433_lpass_variant = {
	.resets		= exynos5433_lpass_resets,
	.num_resets	= ARRAY_SIZE(exynos5433_lpass_resets),
	.ca5_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S,
	.cpu_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S |
			  LPASS_INTR_UART,
};

/*
 * Exynos 8890, after Samsung's kernel for the Galaxy S7 (lpass.c,
 * lpass-exynos8890.c).  Samsung's kernel pulses the memory, I2S and DMA
 * resets when it powers the block, passes only the SFR interrupt to the
 * audio processor, and keeps every bus clock of the block running for as
 * long as the block has power (its "gate_aud_common" clock group), which
 * keep_clocks reproduces with the clocks named in the device tree.
 *
 * The I2S reset is bit 8, as on the Exynos 5433.  Samsung's lpass.h puts it
 * at bit 7 (and PCM at bit 8) for this SoC, but on an SM-G935K the register
 * reads 0xf07 after bit 7 has been written with 1: bit 7 does not exist,
 * and the bits that do (0-2 and 8-11) are exactly those of the older SoCs.
 */
static const u32 exynos8890_lpass_resets[] = {
	LPASS_MEM_SW_RESET,
	LPASS_I2S_SW_RESET,
	LPASS_DMA_SW_RESET,
};

static const struct exynos_lpass_variant exynos8890_lpass_variant = {
	.resets		= exynos8890_lpass_resets,
	.num_resets	= ARRAY_SIZE(exynos8890_lpass_resets),
	.ca5_intr_mask	= LPASS_INTR_SFR,
	.cpu_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S |
			  LPASS_INTR_PCM | LPASS_INTR_SLIMBUS |
			  LPASS_INTR_UART,
	.keep_clocks	= true,
};

static const struct of_device_id exynos_lpass_of_match[] = {
	{
		.compatible = "samsung,exynos5433-lpass",
		.data = &exynos5433_lpass_variant,
	}, {
		.compatible = "samsung,exynos8890-lpass",
		.data = &exynos8890_lpass_variant,
	},
	{ },
};
MODULE_DEVICE_TABLE(of, exynos_lpass_of_match);

static struct platform_driver exynos_lpass_driver = {
	.driver	= {
		.name		= "exynos-lpass",
		.pm		= &lpass_pm_ops,
		.of_match_table	= exynos_lpass_of_match,
	},
	.probe	= exynos_lpass_probe,
};
module_platform_driver(exynos_lpass_driver);

MODULE_DESCRIPTION("Samsung Low Power Audio Subsystem driver");
MODULE_LICENSE("GPL v2");
