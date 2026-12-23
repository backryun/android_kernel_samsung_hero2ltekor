// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 8890 (Mali-T880 MP12): minimal platform code for the
 * Midgard kernel driver.
 *
 * What it does:
 *  - probe: checks in the PMU (read only) that the G3D power domain is on and
 *    refuses to go on when it is not, then prints the clock the GPU runs from.
 *  - power on/off callbacks: no hardware access. The GPU clock gate is held
 *    by the core driver from probe to remove, the G3D power domain is left
 *    as the boot loader set it.
 *
 * What it deliberately does not do: no DVFS, no regulator access of any kind
 * (the GPU runs at the frequency and voltage the boot loader left), no power
 * domain switching, no thermal throttling, none of Samsung's gpu_control
 * sysfs files, no protected mode.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/suspend.h>

#include <mali_kbase.h>
#include <mali_kbase_defs.h>
#include "mali_kbase_config_platform.h"

/* PMU: G3D_STATUS, as in Samsung's gpu_exynos8890.c */
#define EXYNOS8890_PMU_G3D_STATUS	0x4064
#define EXYNOS8890_PMU_LOCAL_PWR_CFG	0xf

/*
 * Highest GPU clock this code considers plausible for the voltage the boot
 * loader leaves on vdd_g3d (600 mV on the SM-G935K this was written for,
 * where Samsung's table pairs 600 mV with 260 and 338 MHz). Only used for a
 * warning; nothing is changed.
 */
#define EXYNOS8890_G3D_BOOT_RATE_MAX	338000000UL

/*
 * Debug fallback, off by default: run the whole G3D block from the 26 MHz
 * oscillator by switching the block's PLL user mux at probe. For a first
 * power-up when the clock left by the boot loader turns out to be too fast
 * for the voltage it left. It is not undone at remove.
 */
static bool exynos8890_osc_clock = IS_ENABLED(CONFIG_MALI_EXYNOS8890_OSC_CLOCK);
module_param(exynos8890_osc_clock, bool, 0444);
MODULE_PARM_DESC(exynos8890_osc_clock,
		 "Switch the G3D clock to the 26 MHz oscillator at probe");

struct exynos8890_gpu {
	struct kbase_device *kbdev;
	struct regmap *pmu;
	struct notifier_block pm_nb;
	/* Set around a system sleep: the GPU may have lost its state */
	atomic_t state_lost;
};

static bool exynos8890_g3d_domain_on(struct exynos8890_gpu *gpu, u32 *status)
{
	u32 val = 0;

	if (regmap_read(gpu->pmu, EXYNOS8890_PMU_G3D_STATUS, &val))
		return false;
	if (status)
		*status = val;

	return (val & EXYNOS8890_PMU_LOCAL_PWR_CFG) ==
		EXYNOS8890_PMU_LOCAL_PWR_CFG;
}

static void exynos8890_print_clock(struct kbase_device *kbdev)
{
	struct clk *clk = kbdev->clock;
	int depth = 0;

	if (!clk) {
		dev_warn(kbdev->dev, "exynos8890: no GPU clock in the device tree\n");
		return;
	}

	/* Read only: names and rates up the parent chain */
	while (clk && depth < 8) {
		dev_info(kbdev->dev, "exynos8890: clock %d: %s %lu Hz\n",
			 depth, __clk_get_name(clk), clk_get_rate(clk));
		clk = clk_get_parent(clk);
		depth++;
	}

	if (clk_get_rate(kbdev->clock) > EXYNOS8890_G3D_BOOT_RATE_MAX)
		dev_warn(kbdev->dev,
			 "exynos8890: GPU clock is above %lu Hz and the voltage is not managed: expect GPU faults\n",
			 EXYNOS8890_G3D_BOOT_RATE_MAX);
}

static int exynos8890_osc_clock_switch(struct kbase_device *kbdev)
{
	struct clk *mux, *osc;
	int ret;

	mux = devm_clk_get(kbdev->dev, "pll_user");
	if (IS_ERR(mux))
		return PTR_ERR(mux);
	osc = devm_clk_get(kbdev->dev, "osc");
	if (IS_ERR(osc))
		return PTR_ERR(osc);

	ret = clk_set_parent(mux, osc);
	dev_warn(kbdev->dev,
		 "exynos8890: exynos8890_osc_clock: %s switched to %s: %d\n",
		 __clk_get_name(mux), __clk_get_name(osc), ret);

	return ret;
}

static int exynos8890_pm_notify(struct notifier_block *nb,
				unsigned long event, void *unused)
{
	struct exynos8890_gpu *gpu = container_of(nb, struct exynos8890_gpu,
						  pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		atomic_set(&gpu->state_lost, 1);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		/* The core driver's resume, which resets the GPU, is done */
		atomic_set(&gpu->state_lost, 0);
		break;
	}

	return NOTIFY_OK;
}

static int exynos8890_platform_init(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu;
	u32 status = 0;
	int ret;

	gpu = devm_kzalloc(kbdev->dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	gpu->kbdev = kbdev;

	gpu->pmu = syscon_regmap_lookup_by_phandle(kbdev->dev->of_node,
						   "samsung,pmu-syscon");
	if (IS_ERR(gpu->pmu)) {
		dev_err(kbdev->dev, "exynos8890: no samsung,pmu-syscon: %ld\n",
			PTR_ERR(gpu->pmu));
		return PTR_ERR(gpu->pmu);
	}

	/*
	 * This runs before the first GPU register access. With the domain off
	 * such an access would not return, and this code does not switch the
	 * domain on.
	 */
	if (!exynos8890_g3d_domain_on(gpu, &status)) {
		dev_err(kbdev->dev,
			"exynos8890: G3D power domain is off (PMU G3D_STATUS %#x), not touching the GPU\n",
			status);
		return -ENODEV;
	}
	dev_info(kbdev->dev, "exynos8890: G3D power domain on (PMU G3D_STATUS %#x)\n",
		 status);

	if (exynos8890_osc_clock) {
		ret = exynos8890_osc_clock_switch(kbdev);
		if (ret)
			return ret;
	}
	exynos8890_print_clock(kbdev);

	gpu->pm_nb.notifier_call = exynos8890_pm_notify;
	ret = register_pm_notifier(&gpu->pm_nb);
	if (ret)
		return ret;

	kbdev->platform_context = gpu;

	return 0;
}

static void exynos8890_platform_term(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;

	if (!gpu)
		return;

	unregister_pm_notifier(&gpu->pm_nb);
	kbdev->platform_context = NULL;
}

struct kbase_platform_funcs_conf platform_funcs = {
	.platform_init_func = exynos8890_platform_init,
	.platform_term_func = exynos8890_platform_term,
};

/*
 * Returns 1 when the GPU has to be reset because its state may be lost.
 * Nothing is switched here, so that is only the case after a system sleep,
 * where the PMU may have cut the G3D domain behind the kernel's back.
 */
static int exynos8890_power_on(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;
	u32 status = 0;

	if (!exynos8890_g3d_domain_on(gpu, &status))
		dev_err_ratelimited(kbdev->dev,
				    "exynos8890: G3D power domain is off at GPU power on (PMU G3D_STATUS %#x)\n",
				    status);

	return atomic_read(&gpu->state_lost);
}

static void exynos8890_power_off(struct kbase_device *kbdev)
{
	/* Clock and power domain stay on. */
}

/*
 * No power_suspend/power_resume callbacks: without them the core driver
 * goes through power_off/power_on around a system sleep and resets the GPU
 * on resume. No runtime PM callbacks either: there is nothing to switch.
 */
struct kbase_pm_callback_conf pm_callbacks = {
	.power_on_callback = exynos8890_power_on,
	.power_off_callback = exynos8890_power_off,
};
