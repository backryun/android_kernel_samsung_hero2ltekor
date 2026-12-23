// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: keep the boot loader's picture path refreshing.
 *
 * The boot loader leaves DECON_F in command mode with the hardware (TE)
 * trigger enabled but masked, so what is written to its frame buffer never
 * reaches the panel. Until a display driver exists, unmask the trigger: every
 * tearing-effect pulse then sends a frame, and simple-framebuffer becomes
 * visible. Bring-up aid only.
 *
 * Register layout from Samsung's 3.18 decon_8890/regs-decon.h.
 */
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define HW_SW_TRIG_CONTROL		0x0070
#define HW_SW_TRIG_CONTROL_HW_TRIG_MASK	BIT(5)	/* 1: masked */
#define HW_SW_TRIG_CONTROL_HW_TRIG_EN	BIT(4)

static int exynos8890_bootfb_trigger_probe(struct platform_device *pdev)
{
	void __iomem *base;
	u32 before, after;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	before = readl(base + HW_SW_TRIG_CONTROL);
	if (!(before & HW_SW_TRIG_CONTROL_HW_TRIG_EN)) {
		dev_info(&pdev->dev, "trigger control %#x: no hardware trigger, left alone\n",
			 before);
		return 0;
	}
	writel(before & ~HW_SW_TRIG_CONTROL_HW_TRIG_MASK, base + HW_SW_TRIG_CONTROL);
	after = readl(base + HW_SW_TRIG_CONTROL);
	dev_info(&pdev->dev, "trigger control %#x -> %#x\n", before, after);

	return 0;
}

static const struct of_device_id exynos8890_bootfb_trigger_of_match[] = {
	{ .compatible = "hero2,exynos8890-bootfb-trigger" },
	{ }
};

static struct platform_driver exynos8890_bootfb_trigger_driver = {
	.probe = exynos8890_bootfb_trigger_probe,
	.driver = {
		.name = "exynos8890-bootfb-trigger",
		.of_match_table = exynos8890_bootfb_trigger_of_match,
	},
};
builtin_platform_driver(exynos8890_bootfb_trigger_driver);
