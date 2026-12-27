// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 8890 (Mali-T880 MP12): minimal platform code for the
 * Midgard kernel driver.
 *
 * What it does:
 *  - GPU clock scaling with load through devfreq, see exynos8890_g3d.c for
 *    the levels. Levels that need a higher voltage than the boot loader left
 *    are locked until root writes 1 to
 *    /sys/module/mali_kbase/parameters/exynos8890_volt_unlock; before that no
 *    voltage register is written. Levels that need a higher voltage for the
 *    GPU's memories (vdd_extra), too, also take a 1 in
 *    exynos8890_mem_unlock next to it.
 *  - probe: checks in the PMU (read only) that the G3D power domain is on and
 *    refuses to go on when it is not, then prints the clock the GPU runs from.
 *  - power on/off callbacks: no hardware access by default. The GPU clock gate
 *    is held by the core driver from probe to remove, the G3D power domain is
 *    left as the boot loader set it. With exynos8890_idle_clock a GPU that
 *    has been off for 50 ms goes to the 26 MHz oscillator and its PLL stops.
 *
 * What it deliberately does not do: no power domain switching, none of
 * Samsung's gpu_control sysfs files, no protected mode.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/devfreq.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include <mali_kbase.h>
#include <mali_kbase_defs.h>
#include <backend/gpu/mali_kbase_pm_internal.h>
#include "exynos8890_g3d.h"
#include "mali_kbase_config_platform.h"

/* PMU: G3D_STATUS, as in Samsung's gpu_exynos8890.c */
#define EXYNOS8890_PMU_G3D_STATUS	0x4064
#define EXYNOS8890_PMU_LOCAL_PWR_CFG	0xf

/*
 * PMU: with this bit set the PMIC takes vdd_g3d from another register than
 * the one the regulator driver uses (dfsg3d_dvs() in S5E8890-dfs.c).
 */
#define EXYNOS8890_PMU_GPU_DVS_CTRL	0x6100
#define EXYNOS8890_PMU_GPU_DVS_ON	BIT(1)

/* Samsung's governor: 30 ms, up above 85 %, down below 78 % */
#define EXYNOS8890_DVFS_POLL_MS		30
#define EXYNOS8890_DVFS_UP		85
#define EXYNOS8890_DVFS_DOWN		78

/*
 * Below 15 C Samsung's kernel adds 25 mV to every level
 * (gpufreq_set_cur_temp(), gpu_tmu_notifier()), and so does this code. As
 * long as vdd_g3d may not be raised the GPU stays at the boot loader's level.
 */
static int exynos8890_cold_mc = 15000;
module_param(exynos8890_cold_mc, int, 0644);
MODULE_PARM_DESC(exynos8890_cold_mc,
		 "Below this temperature of the GPU, in thousandths of a degree, it gets 25 mV more (to try that on a warm chip)");

#define EXYNOS8890_COLD_POLL_MS		2000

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

/* GPU_RUNTIME_PM_DELAY_TIME of Samsung's driver */
#define EXYNOS8890_IDLE_MS		50

static bool exynos8890_idle_clock;
static unsigned int exynos8890_idle_count;
module_param(exynos8890_idle_count, uint, 0444);
MODULE_PARM_DESC(exynos8890_idle_count,
		 "How often the idle GPU went to the oscillator");

struct exynos8890_gpu {
	struct kbase_device *kbdev;
	struct regmap *pmu;
	struct notifier_block pm_nb;
	/* Set around a system sleep: the GPU may have lost its state */
	atomic_t state_lost;

	/* Clock scaling; g3d is protected by the lock of devfreq */
	struct g3d8890 g3d;
	struct devfreq *devfreq;	/* NULL: the clock stays as found */
	struct devfreq_dev_profile profile;
	struct devfreq_simple_ondemand_data ondemand;
	struct kbasep_pm_metrics metrics;
	struct delayed_work cold_work;
	struct notifier_block reboot_nb;

	/*
	 * The runtime PM reference of the GPU, held unless the GPU is off and
	 * exynos8890_idle_clock is set. A suspended device means: no devfreq,
	 * and the block on the oscillator if that worked.
	 */
	struct mutex idle_lock;
	bool idle_ready;	/* clock scaling is there to be stopped */
	bool gpu_off;
	bool released;
	bool scaling_stopped;	/* only touched by the runtime PM callbacks */
};

/* The GPU that the unlock parameters act on */
static struct exynos8890_gpu *exynos8890_scaled_gpu;
static DEFINE_MUTEX(exynos8890_scaled_gpu_lock);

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

static struct exynos8890_gpu *exynos8890_dev_to_gpu(struct device *dev)
{
	struct kbase_device *kbdev = dev_get_drvdata(dev);

	return kbdev->platform_context;
}

static int exynos8890_dvfs_target(struct device *dev, unsigned long *freq,
				  u32 flags)
{
	struct exynos8890_gpu *gpu = exynos8890_dev_to_gpu(dev);
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	*freq = g3d8890_set_rate(&gpu->g3d, *freq)->hz;
	exynos8890_busfreq_gpu_clock(gpu->g3d.cur->mhz);
	return 0;
}

static int exynos8890_dvfs_status(struct device *dev,
				  struct devfreq_dev_status *stat)
{
	struct exynos8890_gpu *gpu = exynos8890_dev_to_gpu(dev);
	struct kbasep_pm_metrics diff;

	kbase_pm_get_dvfs_metrics(gpu->kbdev, &gpu->metrics, &diff);
	stat->busy_time = diff.time_busy;
	stat->total_time = diff.time_busy + diff.time_idle;
	stat->current_frequency = gpu->g3d.cur->hz;
	return 0;
}

/* The clock itself: after a failed step it is not the rate of a level */
static int exynos8890_dvfs_cur_freq(struct device *dev, unsigned long *freq)
{
	struct exynos8890_gpu *gpu = exynos8890_dev_to_gpu(dev);

	*freq = gpu->g3d.asleep ? gpu->g3d.cur->hz :
				  clk_get_rate(gpu->kbdev->clock);
	return 0;
}

/* Holds the GPU at the boot loader's level, or lets it follow the load */
static void exynos8890_dvfs_hold(struct exynos8890_gpu *gpu, bool hold,
				 bool cold)
{
	struct g3d8890 *g = &gpu->g3d;

	mutex_lock(&gpu->devfreq->lock);
	if (g->hold != hold || g->cold != cold) {
		if (g->cold != cold)
			dev_info(gpu->kbdev->dev, "exynos8890: %s\n",
				 cold ? "cold, every level gets 25 mV more" :
				 "no longer cold");
		g->hold = hold;
		g->cold = cold;
		update_devfreq(gpu->devfreq);
	}
	mutex_unlock(&gpu->devfreq->lock);
}

/* Freezable: the sensor cannot be read during a system sleep */
static void exynos8890_dvfs_cold_fn(struct work_struct *work)
{
	struct exynos8890_gpu *gpu = container_of(to_delayed_work(work),
						  struct exynos8890_gpu,
						  cold_work);
	struct thermal_zone_device *tz;
	bool unknown;
	int temp;

	tz = thermal_zone_get_zone_by_name("gpu-thermal");
	unknown = IS_ERR(tz) || thermal_zone_get_temp(tz, &temp);
	exynos8890_dvfs_hold(gpu, unknown,
			     !unknown &&
			     temp < READ_ONCE(exynos8890_cold_mc));
	queue_delayed_work(system_freezable_power_efficient_wq,
			   &gpu->cold_work,
			   msecs_to_jiffies(EXYNOS8890_COLD_POLL_MS));
}

static void exynos8890_idle_update(struct exynos8890_gpu *gpu)
{
	struct device *dev = gpu->kbdev->dev;
	bool release = gpu->idle_ready && gpu->gpu_off &&
		       READ_ONCE(exynos8890_idle_clock);
	int ret;

	lockdep_assert_held(&gpu->idle_lock);
	if (release == gpu->released)
		return;
	gpu->released = release;
	if (release) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_put_autosuspend(dev);
		return;
	}
	ret = pm_runtime_get_sync(dev);
	if (ret < 0)
		dev_err(dev, "exynos8890: runtime resume: %d\n", ret);
}

static void exynos8890_idle_set_ready(struct exynos8890_gpu *gpu, bool ready)
{
	mutex_lock(&gpu->idle_lock);
	gpu->idle_ready = ready;
	exynos8890_idle_update(gpu);
	mutex_unlock(&gpu->idle_lock);
}

static void exynos8890_idle_set_off(struct exynos8890_gpu *gpu, bool off)
{
	exynos8890_busfreq_gpu_power(!off);
	mutex_lock(&gpu->idle_lock);
	gpu->gpu_off = off;
	exynos8890_idle_update(gpu);
	mutex_unlock(&gpu->idle_lock);
}

/* The boot loader gets its own clock and voltage back */
static int exynos8890_dvfs_reboot(struct notifier_block *nb,
				  unsigned long code, void *unused)
{
	struct exynos8890_gpu *gpu = container_of(nb, struct exynos8890_gpu,
						  reboot_nb);

	exynos8890_idle_set_ready(gpu, false);
	cancel_delayed_work_sync(&gpu->cold_work);
	exynos8890_dvfs_hold(gpu, true, false);
	return NOTIFY_OK;
}

/* Shows devfreq the levels that the permissions allow */
static void exynos8890_dvfs_update_opps(struct exynos8890_gpu *gpu)
{
	const struct g3d8890_level *l = gpu->g3d.level;
	int i;

	/* Each change makes devfreq choose again before it returns */
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		if (!g3d8890_usable(&l[i]))
			continue;
		if (g3d8890_allowed(&gpu->g3d, &l[i]))
			dev_pm_opp_enable(gpu->kbdev->dev, l[i].hz);
		else
			dev_pm_opp_disable(gpu->kbdev->dev, l[i].hz);
	}
}

static int exynos8890_dvfs_unlock(struct exynos8890_gpu *gpu,
				  enum g3d8890_permit what, bool unlock)
{
	struct g3d8890 *g = &gpu->g3d;
	int ret = 0;

	mutex_lock(&gpu->devfreq->lock);
	if (unlock && g->uv_failed)
		ret = -EIO;
	else
		g->permit[what] = unlock;
	mutex_unlock(&gpu->devfreq->lock);
	if (ret)
		return ret;

	exynos8890_dvfs_update_opps(gpu);

	mutex_lock(&gpu->devfreq->lock);
	/* vdd_extra needs both permissions, so it must be back after either */
	if (!unlock &&
	    (g->uv_failed || g->vmem.uv != g->found.mem_uv ||
	     (what == G3D8890_PERMIT_VDD && g->vdd.uv != g->found.uv)))
		ret = -EIO;
	dev_info(gpu->kbdev->dev,
		 "exynos8890: %s %s, vdd_g3d %d uV, vdd_extra %d uV\n",
		 what == G3D8890_PERMIT_VDD ? "upper levels" : "memory rail",
		 unlock ? "unlocked" : "locked", g->vdd.uv, g->vmem.uv);
	mutex_unlock(&gpu->devfreq->lock);
	return ret;
}

static int exynos8890_unlock_set(const char *val, const struct kernel_param *kp)
{
	const enum g3d8890_permit what = (uintptr_t)kp->arg;
	bool unlock;
	int ret;

	ret = kstrtobool(val, &unlock);
	if (ret)
		return ret;

	mutex_lock(&exynos8890_scaled_gpu_lock);
	/* So the kernel command line cannot unlock anything */
	ret = exynos8890_scaled_gpu ?
		exynos8890_dvfs_unlock(exynos8890_scaled_gpu, what, unlock) :
		-ENODEV;
	mutex_unlock(&exynos8890_scaled_gpu_lock);
	return ret;
}

static int exynos8890_unlock_get(char *buf, const struct kernel_param *kp)
{
	const enum g3d8890_permit what = (uintptr_t)kp->arg;
	const struct exynos8890_gpu *gpu;
	int ret;

	mutex_lock(&exynos8890_scaled_gpu_lock);
	gpu = exynos8890_scaled_gpu;
	ret = sysfs_emit(buf, "%d\n", gpu && READ_ONCE(gpu->g3d.permit[what]) &&
			 !READ_ONCE(gpu->g3d.uv_failed));
	mutex_unlock(&exynos8890_scaled_gpu_lock);
	return ret;
}

static const struct kernel_param_ops exynos8890_unlock_ops = {
	.set = exynos8890_unlock_set,
	.get = exynos8890_unlock_get,
};
module_param_cb(exynos8890_volt_unlock, &exynos8890_unlock_ops,
		(void *)G3D8890_PERMIT_VDD, 0644);
MODULE_PARM_DESC(exynos8890_volt_unlock,
		 "Allow GPU levels that need a higher vdd_g3d than the boot loader left (run time only, default 0)");
module_param_cb(exynos8890_mem_unlock, &exynos8890_unlock_ops,
		(void *)G3D8890_PERMIT_VMEM, 0644);
MODULE_PARM_DESC(exynos8890_mem_unlock,
		 "With exynos8890_volt_unlock, allow GPU levels that need a higher vdd_extra, too (run time only, default 0)");

static int exynos8890_idle_clock_set(const char *val,
				     const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (ret)
		return ret;

	mutex_lock(&exynos8890_scaled_gpu_lock);
	if (exynos8890_scaled_gpu) {
		mutex_lock(&exynos8890_scaled_gpu->idle_lock);
		exynos8890_idle_update(exynos8890_scaled_gpu);
		mutex_unlock(&exynos8890_scaled_gpu->idle_lock);
	}
	mutex_unlock(&exynos8890_scaled_gpu_lock);
	return 0;
}

static const struct kernel_param_ops exynos8890_idle_clock_ops = {
	.set = exynos8890_idle_clock_set,
	.get = param_get_bool,
};
module_param_cb(exynos8890_idle_clock, &exynos8890_idle_clock_ops,
		&exynos8890_idle_clock, 0644);
MODULE_PARM_DESC(exynos8890_idle_clock,
		 "Run the G3D block from the oscillator and stop its PLL while the GPU is off (default N)");

/* Maps the clock controller that provides the clock @name of the GPU */
static void __iomem *exynos8890_map_cmu(struct device *dev, const char *name)
{
	struct of_phandle_args args;
	struct resource res;
	int ret, index;

	index = of_property_match_string(dev->of_node, "clock-names", name);
	if (index < 0 || of_parse_phandle_with_args(dev->of_node, "clocks",
						    "#clock-cells", index,
						    &args))
		return NULL;
	ret = of_address_to_resource(args.np, 0, &res);
	of_node_put(args.np);
	/* No claim on the region: it is the clock driver's, this only reads */
	return ret ? NULL : devm_ioremap(dev, res.start, resource_size(&res));
}

static int exynos8890_dvfs_get(struct exynos8890_gpu *gpu)
{
	struct device *dev = gpu->kbdev->dev;
	struct g3d8890 *g = &gpu->g3d;
	const struct {
		const char *name;
		struct clk **clk;
	} clks[] = {
		{ "mux", &g->mux },
		{ "pll_user", &g->pll_user },
		{ "osc", &g->osc },
		{ "park", &g->park },
		{ "park_div", &g->park_div },
		{ "pll", &g->pll },
		{ "hpm_div", &g->hpm_div },
		{ "sysreg", &g->sysreg },
	};
	unsigned int i;

	if (!g->vdd.reg || !g->vmem.reg)
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		*clks[i].clk = devm_clk_get(dev, clks[i].name);
		if (IS_ERR(*clks[i].clk))
			return PTR_ERR(*clks[i].clk);
	}
	g->cmu_g3d = exynos8890_map_cmu(dev, "mux");
	g->cmu_top = exynos8890_map_cmu(dev, "pll");
	if (!g->cmu_g3d || !g->cmu_top)
		return -ENOMEM;
	g->ema = devm_platform_ioremap_resource_byname(to_platform_device(dev),
						       "ema");
	return PTR_ERR_OR_ZERO(g->ema);
}

static int exynos8890_dvfs_setup(struct exynos8890_gpu *gpu)
{
	const struct exynos8890_domain_table *g3d, *mem;
	const struct asv8890_fuse *fuse = exynos8890_asv_fuse();
	struct device *dev = gpu->kbdev->dev;
	char levels[480];
	u32 dvs = 0;
	int ret;

	g3d = exynos8890_ect_domain("dvfs_g3d");
	mem = exynos8890_ect_domain("dvs_g3dm");
	if (!g3d || !mem || !fuse)
		return -ENODATA;
	ret = exynos8890_dvfs_get(gpu);
	if (ret)
		return ret;
	ret = regmap_read(gpu->pmu, EXYNOS8890_PMU_GPU_DVS_CTRL, &dvs);
	if (ret)
		return ret;
	if (dvs & EXYNOS8890_PMU_GPU_DVS_ON)
		return -EBUSY;

	gpu->g3d.dev = dev;
	/* 5 is what S5E8890-asv.c takes for a chip without a fused value */
	ret = g3d8890_setup(&gpu->g3d, g3d, mem, fuse->g3d_mcs1 ?: 5);
	g3d8890_describe(&gpu->g3d, levels, sizeof(levels));
	dev_info(dev, "exynos8890: %s\n", levels);
	return ret;
}

static void exynos8890_late_init(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;
	struct devfreq *df;
	int i, ret;

	ret = exynos8890_dvfs_setup(gpu);
	if (ret)
		goto err;

	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		const struct g3d8890_level *l = &gpu->g3d.level[i];

		if (!g3d8890_usable(l))
			continue;
		ret = dev_pm_opp_add(kbdev->dev, l->hz, l->uv);
		if (ret)
			goto err_opp;
	}

	gpu->ondemand.upthreshold = EXYNOS8890_DVFS_UP;
	gpu->ondemand.downdifferential = EXYNOS8890_DVFS_UP -
					 EXYNOS8890_DVFS_DOWN;
	gpu->profile.initial_freq = gpu->g3d.cur->hz;
	gpu->profile.polling_ms = EXYNOS8890_DVFS_POLL_MS;
	gpu->profile.target = exynos8890_dvfs_target;
	gpu->profile.get_dev_status = exynos8890_dvfs_status;
	gpu->profile.get_cur_freq = exynos8890_dvfs_cur_freq;
	gpu->profile.is_cooling_device = true;
	/* Until the temperature is known */
	gpu->g3d.hold = true;
	df = devfreq_add_device(kbdev->dev, &gpu->profile,
				DEVFREQ_GOV_SIMPLE_ONDEMAND, &gpu->ondemand);
	if (IS_ERR(df)) {
		ret = PTR_ERR(df);
		goto err_opp;
	}
	gpu->devfreq = df;

	/* A system sleep starts at the boot loader's level */
	mutex_lock(&df->lock);
	df->suspend_freq = gpu->g3d.boot->hz;
	mutex_unlock(&df->lock);

	/*
	 * The upper levels are switched off only now: devfreq and its cooling
	 * device take their tables from the levels enabled when they start.
	 */
	devfreq_register_opp_notifier(kbdev->dev, df);
	exynos8890_dvfs_update_opps(gpu);

	gpu->reboot_nb.notifier_call = exynos8890_dvfs_reboot;
	register_reboot_notifier(&gpu->reboot_nb);
	/* Deferrable: without load there is no need to wake a CPU for it */
	INIT_DEFERRABLE_WORK(&gpu->cold_work, exynos8890_dvfs_cold_fn);
	queue_delayed_work(system_freezable_power_efficient_wq,
			   &gpu->cold_work, 0);

	mutex_lock(&exynos8890_scaled_gpu_lock);
	exynos8890_scaled_gpu = gpu;
	mutex_unlock(&exynos8890_scaled_gpu_lock);
	exynos8890_idle_set_ready(gpu, true);
	return;

err_opp:
	dev_pm_opp_remove_all_dynamic(kbdev->dev);
	clk_disable_unprepare(gpu->g3d.pll);
err:
	dev_warn(kbdev->dev,
		 "exynos8890: no clock scaling (%d), the GPU stays at %lu Hz\n",
		 ret, clk_get_rate(kbdev->clock));
}

static void exynos8890_late_term(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;

	if (!gpu->devfreq)
		return;

	mutex_lock(&exynos8890_scaled_gpu_lock);
	exynos8890_scaled_gpu = NULL;
	mutex_unlock(&exynos8890_scaled_gpu_lock);

	exynos8890_idle_set_ready(gpu, false);
	unregister_reboot_notifier(&gpu->reboot_nb);
	cancel_delayed_work_sync(&gpu->cold_work);
	exynos8890_dvfs_hold(gpu, true, false);
	devfreq_unregister_opp_notifier(kbdev->dev, gpu->devfreq);
	devfreq_remove_device(gpu->devfreq);
	gpu->devfreq = NULL;
	dev_pm_opp_remove_all_dynamic(kbdev->dev);
	clk_disable_unprepare(gpu->g3d.pll);
}

/* The PMIC may come up later than the GPU */
static int exynos8890_get_rails(struct exynos8890_gpu *gpu)
{
	struct regulator *vmem = devm_regulator_get_optional(gpu->kbdev->dev,
							     "mem");

	if (PTR_ERR(vmem) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	gpu->g3d.vdd.reg = gpu->kbdev->regulator;
	gpu->g3d.vmem.reg = IS_ERR(vmem) ? NULL : vmem;
	return 0;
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
	mutex_init(&gpu->idle_lock);

	ret = exynos8890_get_rails(gpu);
	if (ret)
		return ret;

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
	.platform_late_init_func = exynos8890_late_init,
	.platform_late_term_func = exynos8890_late_term,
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
	exynos8890_idle_set_off(gpu, false);

	return atomic_read(&gpu->state_lost);
}

static void exynos8890_power_off(struct kbase_device *kbdev)
{
	/* The power domain stays on, the clock may go */
	exynos8890_idle_set_off(kbdev->platform_context, true);
}

static int exynos8890_runtime_init(struct kbase_device *kbdev)
{
	struct device *dev = kbdev->dev;

	pm_runtime_set_autosuspend_delay(dev, EXYNOS8890_IDLE_MS);
	pm_runtime_use_autosuspend(dev);
	/* The reference that exynos8890_idle_update() drops and takes back */
	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	return 0;
}

static void exynos8890_runtime_term(struct kbase_device *kbdev)
{
	struct device *dev = kbdev->dev;

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
}

/* devfreq brings the GPU to the boot loader's level when it is suspended */
static void exynos8890_runtime_off(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;
	int ret;

	ret = devfreq_suspend_device(gpu->devfreq);
	gpu->scaling_stopped = true;
	if (ret)
		return;
	mutex_lock(&gpu->devfreq->lock);
	if (!g3d8890_sleep(&gpu->g3d) && !exynos8890_idle_count++)
		dev_info(kbdev->dev, "exynos8890: idle, first time on the oscillator\n");
	mutex_unlock(&gpu->devfreq->lock);
}

static int exynos8890_runtime_on(struct kbase_device *kbdev)
{
	struct exynos8890_gpu *gpu = kbdev->platform_context;
	struct kbasep_pm_metrics diff;

	if (!gpu->scaling_stopped)
		return 0;
	mutex_lock(&gpu->devfreq->lock);
	if (gpu->g3d.asleep && !g3d8890_wake(&gpu->g3d) &&
	    exynos8890_idle_count == 1)
		dev_info(kbdev->dev, "exynos8890: in use again at %lu Hz\n",
			 clk_get_rate(kbdev->clock));
	/* The time asleep is not load: start counting now */
	kbase_pm_get_dvfs_metrics(kbdev, &gpu->metrics, &diff);
	mutex_unlock(&gpu->devfreq->lock);
	gpu->scaling_stopped = false;
	devfreq_resume_device(gpu->devfreq);
	return 0;
}

/*
 * No power_suspend/power_resume callbacks: without them the core driver
 * goes through power_off/power_on around a system sleep and resets the GPU
 * on resume.
 */
struct kbase_pm_callback_conf pm_callbacks = {
	.power_on_callback = exynos8890_power_on,
	.power_off_callback = exynos8890_power_off,
	.power_runtime_init_callback = exynos8890_runtime_init,
	.power_runtime_term_callback = exynos8890_runtime_term,
	.power_runtime_on_callback = exynos8890_runtime_on,
	.power_runtime_off_callback = exynos8890_runtime_off,
};
