// SPDX-License-Identifier: GPL-2.0
/*
 * CPU frequency scaling for the Exynos 8890 (Galaxy S7): Cortex-A53
 * "apollo" cluster (cpu0-3) and Mongoose M1 "mngs" cluster (cpu4-7).
 *
 * INERT UNLESS ASKED FOR: nothing is registered, read or written without
 * exynos8890_cpufreq.enable=1 on the kernel command line.
 *
 * Frequencies, dividers, PLL settings and voltages are not in this file and
 * not in the device tree: they come at run time from the boot loader's ECT
 * and the ASV fuses of the chip (drivers/soc/samsung/exynos8890-ect.c).
 *
 * The sequences are those of Samsung's Galaxy S7 kernel:
 *  - order of voltage, memory timing (EMA) and clock:
 *    drivers/cpufreq/exynos-mp-cpufreq.c exynos_cpufreq_scale()
 *      faster: voltage up, EMA for the new voltage, clocks
 *      slower: clocks, EMA for the new voltage, voltage down
 *  - clocks: drivers/soc/samsung/pwrcal/pwrcal-dfs.c transition() with the
 *    tables of pwrcal/S5E8890/S5E8890-dfs.c (dfsbig_table, dfslittle_table):
 *    park the cluster on a divided BUS0_PLL from CMU_TOP, retune its own
 *    PLL, go back; dividers that grow are written before a step, those that
 *    shrink after it
 *  - PLL: pwrcal/S5E8890/S5E8890-pll.c _clk_pll141xx_set_pms()
 *  - EMA: S5E8890-dfs.c dfsbig_set_ema(), dfslittle_set_ema()
 *  - cold weather: +25 mV below 19 C (exynos_cpufreq_tmu_notifier())
 *  - restart: scaling stops, the rail goes to at least the voltage of the
 *    boot loader's frequency (exynos_cpufreq_reboot_notifier_call())
 *
 * S2MPS16: BUCK2 (vdd_mngs) and BUCK3 (vdd_apollo) are plain register
 * writes as long as the SRAM LDOs follow them by themselves.  That is the
 * state the boot loader leaves (LDO7_DVS, LDO10_DVS); the driver checks it
 * against what Samsung's s2m_set_ldo_dvs_control() would program for this
 * chip's fuses and refuses to start if it differs, and it never offers a
 * Mongoose level that would need Samsung's "leave tracking above 1.25 V"
 * sequence (s2m_set_fix_ldo_voltage()).
 *
 * Not ported: closed-loop voltage (APM mailbox, CL-DVFS), the SMPL_WARN
 * clock divider (PWR_CTRL4), the 2600 MHz one/two-core boost, the minimum
 * memory bus frequency per CPU frequency (ECT MINLOCK; the memory bus stays
 * at the boot loader's maximum on this kernel).
 */
#define pr_fmt(fmt) "exynos8890-cpufreq: " fmt

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/energy_model.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/samsung/s2mps16.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>

static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "1: scale CPU frequency and voltage (default 0: do nothing)");

static bool asv_limit = true;
module_param(asv_limit, bool, 0444);
MODULE_PARM_DESC(asv_limit, "Cap each cluster at the fastest level its ASV table enables, as Samsung's kernel does (default 1)");

static unsigned int trace;
module_param(trace, uint, 0444);
MODULE_PARM_DESC(trace, "Log every register write of the first N transitions of each cluster (default 0)");

#define FIN_KHZ			26000	/* OSCCLK */
#define COLD_TEMP_MC		19000
#define COLD_VOLT_OFFSET	25000
#define COLD_POLL_MS		2000
#define BUCK2_ASV_MAX		1250000	/* SRAM LDO tracking ends above this */
#define POLL_TIMEOUT_US		2000

/* cluster CMU (same layout for CMU_MNGS and CMU_APOLLO) */
#define PLL_LOCK		0x0000
#define PLL_CON0		0x0100
#define PLL_ENABLE		BIT(31)
#define PLL_LOCKED		BIT(29)
#define PLL_PMS_MASK		(0x3ff << 16 | 0x3f << 8 | 0x7)
#define MUX_BUS_PLL_USER	0x0204
#define MUX_CPU			0x0208
#define DIV_CPU			0x0400
#define STAT_MUX_BUS_PLL_USER	0x0604
#define STAT_MUX_CPU		0x0608
#define MUX_SEL_SHIFT		12
#define DIV_BUSY		BIT(25)
/* CMU_TOP */
#define TOP_MUX_ENABLE		BIT(21)
#define TOP_GATE_BIT		BIT(0)

struct x8890_div {
	const char *ect_name;
	u16 reg;
	u8 width;
};

static const struct x8890_div mngs_divs[] = {
	{ "MNGS_DIV_MNGS",			0x0400, 6 },
	{ "MNGS_DIV_ACLK_MNGS",			0x0404, 4 },
	{ "MNGS_DIV_ATCLK_MNGS_CORE",		0x0408, 4 },
	{ "MNGS_DIV_ATCLK_MNGS_SOC",		0x040c, 6 },
	{ "MNGS_DIV_ATCLK_MNGS_CSSYS_TRACECLK",	0x0410, 4 },
	{ "MNGS_DIV_ATCLK_MNGS_ASYNCATB_CAM1",	0x0414, 4 },
	{ "MNGS_DIV_ATCLK_MNGS_ASYNCATB_AUD",	0x0418, 4 },
	{ "MNGS_DIV_PCLK_DBG_MNGS",		0x041c, 6 },
	{ "MNGS_DIV_PCLK_MNGS",			0x0424, 6 },
	{ "MNGS_DIV_CNTCLK_MNGS",		0x0428, 4 },
	{ "MNGS_DIV_SCLK_PROMISE_MNGS",		0x0430, 3 },
	{ "MNGS_DIV_MNGS_PLL",			0x0434, 3 },
};

static const struct x8890_div apollo_divs[] = {
	{ "APOLLO_DIV_ACLK_APOLLO",		0x0404, 3 },
	{ "APOLLO_DIV_ATCLK_APOLLO",		0x0408, 4 },
	{ "APOLLO_DIV_PCLK_DBG_APOLLO",		0x040c, 4 },
	{ "APOLLO_DIV_PCLK_APOLLO",		0x0410, 4 },
	{ "APOLLO_DIV_CNTCLK_APOLLO",		0x0414, 4 },
	{ "APOLLO_DIV_APOLLO_RUN_MONITOR",	0x0418, 3 },
	{ "APOLLO_DIV_SCLK_PROMISE_APOLLO",	0x041c, 3 },
	{ "APOLLO_DIV_APOLLO_PLL",		0x0420, 3 },
};

/* dfsbig_switches[] = dfslittle_switches[]: BUS0_PLL 1056 MHz / (div + 1) */
static const struct {
	u32 khz;
	u32 div;
} x8890_switches[] = {
	{ 1056000, 0 }, { 528000, 1 }, { 352000, 2 }, { 264000, 3 },
	{ 176000, 5 }, { 96000, 10 },
};

struct x8890_desc {
	const char *name;
	enum exynos8890_cluster id;
	const char *cmu_prop;
	const char *supply;
	const char *zone;
	const char *pll_name;
	const struct x8890_div *divs;
	unsigned int num_divs;
	u16 top_mux, top_div, top_stat, top_gate;
	u32 min_khz, max_khz;		/* what is offered */
	/*
	 * Dynamic power of one core, uW per MHz and V^2: POWER_COEFF_7P and
	 * _15P of Samsung's exynos-mp-cpufreq.c get_power_value(), which
	 * counts mW and (10 mV)^2 / 10^6, times ten.
	 */
	u32 power_coeff;
};

static const struct x8890_desc x8890_descs[EXYNOS8890_NR_CLUSTERS] = {
	[EXYNOS8890_APOLLO] = {
		.name = "apollo", .id = EXYNOS8890_APOLLO,
		.cmu_prop = "samsung,cmu-apollo", .supply = "vdd-apollo",
		.zone = "apollo-thermal", .pll_name = "APOLLO_PLL",
		.divs = apollo_divs, .num_divs = ARRAY_SIZE(apollo_divs),
		.top_mux = 0x0384, .top_div = 0x04f4, .top_stat = 0x0684,
		.top_gate = 0x0994,
		.min_khz = 442000, .max_khz = 1586000,
		.power_coeff = 100,
	},
	[EXYNOS8890_MNGS] = {
		.name = "mngs", .id = EXYNOS8890_MNGS,
		.cmu_prop = "samsung,cmu-mngs", .supply = "vdd-mngs",
		.zone = "mngs-thermal", .pll_name = "MNGS_PLL",
		.divs = mngs_divs, .num_divs = ARRAY_SIZE(mngs_divs),
		.top_mux = 0x0380, .top_div = 0x04f0, .top_stat = 0x0680,
		.top_gate = 0x0990,
		.min_khz = 416000, .max_khz = 2288000,
		.power_coeff = 680,
	},
};

struct x8890_io {
	void __iomem *va;
	phys_addr_t pa;
};

struct x8890_cluster {
	const struct x8890_desc *desc;
	struct device *dev;
	const struct exynos8890_cluster_table *ect;
	struct x8890_io cmu, top, ema, assist;
	struct regulator *reg;
	struct cpumask cpus;
	struct cpufreq_frequency_table *freq_table;
	struct freq_qos_request asv_req;
	bool asv_req_active;
	/* ECT clock column -> divider, NULL for the PLL column */
	const struct x8890_div *col[ECT8890_MAX_CLOCKS];
	int pll_col;

	struct mutex lock;	/* everything below, and the hardware */
	unsigned int level;	/* ECT level the cluster runs at */
	unsigned int uv;	/* what the rail was last set to */
	unsigned int boot_uv;	/* table voltage of the boot loader's level */
	bool frozen;		/* restart in progress */
	bool failed;		/* a clock step timed out: hands off */
	unsigned long transitions;
	unsigned int trace_left;
	bool tracing;
};

static struct x8890_cluster x8890_clusters[EXYNOS8890_NR_CLUSTERS];
/* The boot loader's voltages carry no cold-weather offset */
static bool x8890_cold;
static struct delayed_work x8890_cold_work;

static u32 x_read(const struct x8890_io *io, u32 reg)
{
	return readl(io->va + reg);
}

static void x_write(struct x8890_cluster *c, const struct x8890_io *io,
		    u32 reg, u32 val)
{
	if (c->tracing) {
		phys_addr_t pa = io->pa + reg;

		dev_info(c->dev, "%s: %pa <- %#010x (was %#010x)\n",
			 c->desc->name, &pa, val, readl(io->va + reg));
	}
	writel(val, io->va + reg);
}

static void x_update(struct x8890_cluster *c, const struct x8890_io *io,
		     u32 reg, u32 mask, u32 val)
{
	x_write(c, io, reg, (x_read(io, reg) & ~mask) | val);
}

static int x_wait(struct x8890_cluster *c, const struct x8890_io *io, u32 reg,
		  u32 mask, u32 want, const char *what)
{
	u32 val;

	if (readl_poll_timeout_atomic(io->va + reg, val, (val & mask) == want,
				      0, POLL_TIMEOUT_US)) {
		dev_err(c->dev, "%s: %s: %#x stays %#010x (want %#x under %#x)\n",
			c->desc->name, what, reg, val, want, mask);
		return -ETIMEDOUT;
	}
	return 0;
}

/* pwrcal_div_set_ratio(): the field holds ratio - 1, bit 25 is "busy" */
static int x_set_div(struct x8890_cluster *c, const struct x8890_io *io,
		     u32 reg, unsigned int width, u32 val)
{
	if (val >= BIT(width))
		return -EINVAL;
	x_update(c, io, reg, GENMASK(width - 1, 0), val);
	return x_wait(c, io, reg, DIV_BUSY, 0, "divider");
}

/* pwrcal_mux_set_src(): select at bit 12, status one-hot at bit 12 */
static int x_set_mux(struct x8890_cluster *c, const struct x8890_io *io,
		     u32 reg, u32 stat, unsigned int width, u32 src)
{
	x_update(c, io, reg, GENMASK(MUX_SEL_SHIFT + width - 1, MUX_SEL_SHIFT),
		 src << MUX_SEL_SHIFT);
	return x_wait(c, io, stat,
		      GENMASK(MUX_SEL_SHIFT + BIT(width) - 1, MUX_SEL_SHIFT),
		      BIT(src) << MUX_SEL_SHIFT, "mux");
}

/*
 * The CMU_TOP mux and divider that feed the cluster sit behind the enable
 * bit of the mux register (TOP_MUXGATE_SCLK_BUS_PLL_*): pwrcal switches it
 * on around a change if it is off.
 */
static int x_top_set(struct x8890_cluster *c, bool mux, u32 val)
{
	const struct x8890_desc *d = c->desc;
	bool was_on = x_read(&c->top, d->top_mux) & TOP_MUX_ENABLE;
	int ret;

	if (!was_on)
		x_update(c, &c->top, d->top_mux, TOP_MUX_ENABLE, TOP_MUX_ENABLE);
	if (mux)
		ret = x_set_mux(c, &c->top, d->top_mux, d->top_stat, 2, val);
	else
		ret = x_set_div(c, &c->top, d->top_div, 4, val);
	if (!was_on && !ret)
		x_update(c, &c->top, d->top_mux, TOP_MUX_ENABLE, 0);
	return ret;
}

static u32 x_ect_value(const struct x8890_cluster *c, unsigned int level,
		       unsigned int column)
{
	return c->ect->dvfs->value[level * c->ect->dvfs->num_clocks + column];
}

enum { TRANS_HIGH, TRANS_LOW };

/* dfs_trans_div(): only the dividers that grow, or only those that shrink */
static int x_trans_div(struct x8890_cluster *c, unsigned int level, int opt)
{
	unsigned int col;
	int ret;

	for (col = 0; col < c->ect->dvfs->num_clocks; col++) {
		const struct x8890_div *div = c->col[col];
		u32 from, to;

		if (!div)
			continue;
		from = x_read(&c->cmu, div->reg) & GENMASK(div->width - 1, 0);
		to = x_ect_value(c, level, col);
		if (opt == TRANS_HIGH ? from >= to : from <= to)
			continue;
		ret = x_set_div(c, &c->cmu, div->reg, div->width, to);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct ect8890_pll_rate *x_pll_rate(const struct x8890_cluster *c,
						 u32 khz)
{
	u32 i;

	for (i = 0; i < c->ect->pll->num_rates; i++)
		if (c->ect->pll->rate[i].hz == (u64)khz * 1000)
			return &c->ect->pll->rate[i];
	return NULL;
}

/* _clk_pll141xx_set_rate() for a rate of the ECT's PLL table */
static int x_set_pll(struct x8890_cluster *c, u32 khz)
{
	const struct ect8890_pll_rate *r = x_pll_rate(c, khz);
	u32 con0;
	int ret;

	if (!r)
		return -EINVAL;
	con0 = x_read(&c->cmu, PLL_CON0);
	con0 &= ~PLL_PMS_MASK;
	con0 |= r->m << 16 | r->p << 8 | r->s;
	con0 &= ~BIT(26);
	con0 |= BIT(5);
	x_write(c, &c->cmu, PLL_LOCK, r->p * 150);
	x_write(c, &c->cmu, PLL_CON0, con0);
	if (!(con0 & PLL_ENABLE)) {
		con0 |= PLL_ENABLE;
		x_write(c, &c->cmu, PLL_CON0, con0);
	}
	ret = x_wait(c, &c->cmu, PLL_CON0, PLL_LOCKED, PLL_LOCKED, "PLL lock");
	return ret;
}

static u32 x_pll_khz(const struct x8890_cluster *c)
{
	u32 con0 = x_read(&c->cmu, PLL_CON0);
	u32 m = (con0 >> 16) & 0x3ff, p = (con0 >> 8) & 0x3f, s = con0 & 0x7;

	if (!(con0 & PLL_ENABLE) || !p)
		return 0;
	return div_u64((u64)FIN_KHZ * m, p << s);
}

/*
 * The level the hardware is at, -1 if it is none of the ECT's: cluster mux
 * on its own PLL, CPU divider 1, PLL at the rate of a level.
 */
static int x_hw_level(const struct x8890_cluster *c)
{
	u32 khz = x_pll_khz(c);
	unsigned int lv;

	if (!khz || (x_read(&c->cmu, MUX_CPU) & BIT(MUX_SEL_SHIFT)) ||
	    (x_read(&c->cmu, DIV_CPU) & 0x3f))
		return -1;
	for (lv = 0; lv < c->ect->num_levels; lv++)
		if (x_ect_value(c, lv, c->pll_col) == khz &&
		    c->ect->khz[lv] == khz)
			return lv;
	return -1;
}

/* dfs_get_lv(): the first (fastest) level not above the rate */
static int x_level_for(const struct x8890_cluster *c, u32 khz)
{
	unsigned int lv;

	for (lv = 0; lv < c->ect->num_levels; lv++)
		if (c->ect->khz[lv] && khz >= c->ect->khz[lv])
			return lv;
	return -1;
}

/* transition() of pwrcal-dfs.c for a table with a switch clock */
static int x_set_clocks(struct x8890_cluster *c, unsigned int to)
{
	const struct x8890_desc *d = c->desc;
	u32 khz_from = c->ect->khz[c->level], khz_to = c->ect->khz[to];
	u32 khz_max = max(khz_from, khz_to);
	unsigned int i;
	int sw, ret;

	/* dfs_set_rate_switch(): the fastest switch rate not above both */
	for (i = 0; i < ARRAY_SIZE(x8890_switches) - 1; i++)
		if (khz_max >= x8890_switches[i].khz)
			break;
	sw = x_level_for(c, x8890_switches[i].khz);
	if (sw < 0)
		return -EINVAL;
	ret = x_top_set(c, false, x8890_switches[i].div);
	if (!ret)
		ret = x_top_set(c, true, 0);
	if (ret)
		return ret;

	/* dfs_enable_switch() */
	x_update(c, &c->top, d->top_gate, TOP_GATE_BIT, TOP_GATE_BIT);
	ret = x_set_mux(c, &c->cmu, MUX_BUS_PLL_USER, STAT_MUX_BUS_PLL_USER,
			1, 1);
	if (ret)
		return ret;

	ret = x_trans_div(c, sw, TRANS_HIGH);
	if (ret)
		return ret;
	/* dfs_use_switch(): the cores now run from BUS0_PLL */
	ret = x_set_mux(c, &c->cmu, MUX_CPU, STAT_MUX_CPU, 1, 1);
	if (ret)
		return ret;
	ret = x_trans_div(c, sw, TRANS_LOW);
	if (ret)
		return ret;

	if (x_ect_value(c, to, c->pll_col) != x_pll_khz(c)) {
		ret = x_set_pll(c, x_ect_value(c, to, c->pll_col));
		if (ret)
			return ret;
	}

	ret = x_trans_div(c, to, TRANS_HIGH);
	if (ret)
		return ret;
	/* dfs_not_use_switch(): back on the cluster PLL */
	ret = x_set_mux(c, &c->cmu, MUX_CPU, STAT_MUX_CPU, 1, 0);
	if (ret)
		return ret;
	ret = x_trans_div(c, to, TRANS_LOW);
	if (ret)
		return ret;

	/* dfs_disable_switch() */
	ret = x_set_mux(c, &c->cmu, MUX_BUS_PLL_USER, STAT_MUX_BUS_PLL_USER,
			1, 0);
	if (!ret)
		ret = x_top_set(c, false, 0);
	if (ret)
		return ret;
	x_update(c, &c->top, d->top_gate, TOP_GATE_BIT, 0);
	return 0;
}

/* dfsbig_set_ema() / dfslittle_set_ema() */
static void x_set_ema(struct x8890_cluster *c, unsigned int uv)
{
	if (c->desc->id == EXYNOS8890_APOLLO) {
		x_write(c, &c->ema, 0, 0x00000492);
		return;
	}
	if (uv >= 1106000)
		x_write(c, &c->ema, 0, 0x000E91B9);
	else if (uv >= 900000)
		x_write(c, &c->ema, 0, 0x001091B9);
	else
		x_write(c, &c->ema, 0, 0x001095B9);
	x_write(c, &c->assist, 0, 0x0);
}

/* get_limit_voltage(): the table voltage plus the cold-weather offset */
static unsigned int x_level_uv(const struct x8890_cluster *c,
			       unsigned int level, bool cold)
{
	return c->ect->uv[level] + (cold ? COLD_VOLT_OFFSET : 0);
}

static int x_set_voltage(struct x8890_cluster *c, unsigned int uv)
{
	int ret;

	if (c->tracing)
		dev_info(c->dev, "%s: %s %u uV -> %u uV\n", c->desc->name,
			 c->desc->supply, c->uv, uv);
	ret = regulator_set_voltage(c->reg, uv, uv + ECT8890_PMIC_STEP_UV - 1);
	if (ret)
		dev_err(c->dev, "%s: cannot set %u uV (%d)\n", c->desc->name,
			uv, ret);
	else
		c->uv = uv;
	return ret;
}

/* exynos_cpufreq_scale(); called with c->lock held */
static int x_scale(struct x8890_cluster *c, unsigned int to)
{
	unsigned int uv = x_level_uv(c, to, READ_ONCE(x8890_cold));
	bool faster = c->ect->khz[to] > c->ect->khz[c->level];
	int ret;

	if (c->frozen || c->failed)
		return -EBUSY;
	if (to == c->level)
		return 0;

	c->tracing = c->trace_left;
	if (c->tracing) {
		c->trace_left--;
		dev_info(c->dev, "%s: %u kHz -> %u kHz, %u uV -> %u uV\n",
			 c->desc->name, c->ect->khz[c->level],
			 c->ect->khz[to], c->uv, uv);
	}

	if (faster) {
		ret = x_set_voltage(c, uv);
		if (ret)
			goto out;
		x_set_ema(c, uv);
	}
	ret = x_set_clocks(c, to);
	if (ret) {
		/*
		 * Half-way through a clock sequence; where exactly is in the
		 * log.  The rail is at the higher of the two voltages and
		 * stays there.
		 */
		c->failed = true;
		dev_err(c->dev, "%s: clock sequence failed (%d), scaling stopped\n",
			c->desc->name, ret);
		goto out;
	}
	c->level = to;
	c->transitions++;
	if (!faster) {
		/* The frequency did change; a rail left high is only logged */
		x_set_ema(c, uv);
		x_set_voltage(c, uv);
	}
out:
	c->tracing = false;
	return ret;
}

static struct x8890_cluster *x_policy_cluster(struct cpufreq_policy *policy)
{
	return policy->driver_data;
}

static int x8890_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	struct x8890_cluster *c = x_policy_cluster(policy);
	int ret;

	mutex_lock(&c->lock);
	ret = x_scale(c, c->freq_table[index].driver_data);
	mutex_unlock(&c->lock);
	return ret;
}

static unsigned int x8890_get(unsigned int cpu)
{
	struct x8890_cluster *c;
	unsigned int khz;
	int i, lv;

	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
		c = &x8890_clusters[i];
		if (!cpumask_test_cpu(cpu, &c->cpus))
			continue;
		mutex_lock(&c->lock);
		lv = x_hw_level(c);
		khz = c->ect->khz[lv >= 0 ? lv : c->level];
		mutex_unlock(&c->lock);
		return khz;
	}
	return 0;
}

static int x8890_cpu_init(struct cpufreq_policy *policy)
{
	struct x8890_cluster *c = NULL;
	int i;

	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++)
		if (cpumask_test_cpu(policy->cpu, &x8890_clusters[i].cpus))
			c = &x8890_clusters[i];
	if (!c)
		return -ENODEV;

	policy->driver_data = c;
	policy->freq_table = c->freq_table;
	policy->cpuinfo.transition_latency = 100000;	/* as Samsung states */
	policy->dvfs_possible_from_any_cpu = true;
	cpumask_copy(policy->cpus, &c->cpus);

	/*
	 * Levels the ASV table of this chip switches off stay in the list
	 * (user space knows the list) but cannot be reached.
	 */
	if (asv_limit && c->ect->asv_max_level >= 0 && !c->asv_req_active) {
		if (freq_qos_add_request(&policy->constraints, &c->asv_req,
					 FREQ_QOS_MAX,
					 c->ect->khz[c->ect->asv_max_level]) >= 0)
			c->asv_req_active = true;
	}
	return 0;
}

static void x8890_cpu_exit(struct cpufreq_policy *policy)
{
	struct x8890_cluster *c = x_policy_cluster(policy);

	if (c->asv_req_active) {
		freq_qos_remove_request(&c->asv_req);
		c->asv_req_active = false;
	}
}

/* Lowest level at or above *khz, for the energy model */
static int x8890_active_power(struct device *dev, unsigned long *uw,
			      unsigned long *khz)
{
	const struct cpufreq_frequency_table *pos, *best = NULL;
	const struct x8890_cluster *c = NULL;
	u64 mv;
	int i;

	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++)
		if (cpumask_test_cpu(dev->id, &x8890_clusters[i].cpus))
			c = &x8890_clusters[i];
	if (!c)
		return -ENODEV;

	cpufreq_for_each_valid_entry(pos, c->freq_table)
		if (pos->frequency >= *khz &&
		    (!best || pos->frequency < best->frequency))
			best = pos;
	if (!best)
		return -EINVAL;

	mv = c->ect->uv[best->driver_data] / 1000;
	*khz = best->frequency;
	*uw = div_u64(mv * mv * c->desc->power_coeff * (*khz / 1000), 1000000);

	return 0;
}

static void x8890_register_em(struct cpufreq_policy *policy)
{
	struct em_data_callback cb = EM_DATA_CB(x8890_active_power);
	const struct cpufreq_frequency_table *pos;
	unsigned int n = 0;

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		n++;
	em_dev_register_perf_domain(get_cpu_device(policy->cpu), n, &cb,
				    policy->cpus, true);
}

static struct cpufreq_driver x8890_cpufreq_driver = {
	.name		= "exynos8890",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= x8890_target_index,
	.get		= x8890_get,
	.init		= x8890_cpu_init,
	.exit		= x8890_cpu_exit,
	.register_em	= x8890_register_em,
};

/* exynos_cpufreq_tmu_notifier(), polled instead of notified */
static void x8890_cold_fn(struct work_struct *work)
{
	bool cold = false, known = false;
	int i, temp;

	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
		struct thermal_zone_device *tz =
			thermal_zone_get_zone_by_name(x8890_descs[i].zone);

		if (IS_ERR(tz) || thermal_zone_get_temp(tz, &temp))
			continue;
		known = true;
		if (temp < COLD_TEMP_MC)
			cold = true;
	}
	if (!known)
		cold = true;

	if (cold != x8890_cold) {
		/* First, so that a level change meanwhile uses the new offset */
		WRITE_ONCE(x8890_cold, cold);
		for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
			struct x8890_cluster *c = &x8890_clusters[i];
			unsigned int uv;

			mutex_lock(&c->lock);
			uv = x_level_uv(c, c->level, cold);
			if (c->frozen || c->failed) {
				/* leave the rail alone */
			} else if (cold) {
				if (!x_set_voltage(c, max(uv, c->uv)))
					x_set_ema(c, c->uv);
			} else {
				x_set_ema(c, uv);
				x_set_voltage(c, uv);
			}
			mutex_unlock(&c->lock);
		}
		pr_info("cold-weather voltage offset %s\n", cold ? "on" : "off");
	}
	/* Each time: it may not have been there before */
	exynos8890_busfreq_cold(cold);
	/*
	 * Freezable: the poll must not run between the suspend of the PMIC's
	 * I2C bus and its resume. There the temperature cannot be read, which
	 * counts as cold, and the voltage write that follows fails.
	 */
	queue_delayed_work(system_freezable_wq, &x8890_cold_work,
			   msecs_to_jiffies(COLD_POLL_MS));
}

/* exynos_cpufreq_reboot_notifier_call() */
static int x8890_reboot(struct notifier_block *nb, unsigned long code, void *p)
{
	int i;

	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
		struct x8890_cluster *c = &x8890_clusters[i];
		unsigned int uv;

		mutex_lock(&c->lock);
		c->frozen = true;
		uv = max(c->boot_uv, x_level_uv(c, c->level, false));
		uv = max(uv, c->uv);
		if (uv != c->uv && !x_set_voltage(c, uv))
			x_set_ema(c, uv);
		mutex_unlock(&c->lock);
	}
	return NOTIFY_DONE;
}

static struct notifier_block x8890_reboot_nb = {
	.notifier_call = x8890_reboot,
};

static int state_show(struct seq_file *s, void *unused)
{
	int i;

	seq_printf(s, "cold offset %s, asv_limit %d\n",
		   x8890_cold ? "on" : "off", asv_limit);
	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
		struct x8890_cluster *c = &x8890_clusters[i];
		const struct x8890_desc *d = c->desc;
		unsigned int j;

		mutex_lock(&c->lock);
		seq_printf(s, "%s: level %u = %u kHz, rail set to %u uV (regulator %d uV), %lu transitions%s%s\n",
			   d->name, c->level, c->ect->khz[c->level], c->uv,
			   regulator_get_voltage(c->reg), c->transitions,
			   c->frozen ? ", frozen" : "",
			   c->failed ? ", FAILED" : "");
		seq_printf(s, "  pll_con0 %#010x (%u kHz) mux_user %#x mux_cpu %#x div_cpu %#x ema %#x",
			   x_read(&c->cmu, PLL_CON0), x_pll_khz(c),
			   x_read(&c->cmu, MUX_BUS_PLL_USER),
			   x_read(&c->cmu, MUX_CPU), x_read(&c->cmu, DIV_CPU),
			   x_read(&c->ema, 0));
		if (c->assist.va)
			seq_printf(s, " assist %#x", x_read(&c->assist, 0));
		seq_printf(s, "\n  top mux %#x div %#x gate %#x\n  dividers:",
			   x_read(&c->top, d->top_mux),
			   x_read(&c->top, d->top_div),
			   x_read(&c->top, d->top_gate));
		for (j = 0; j < d->num_divs; j++)
			seq_printf(s, " %u", x_read(&c->cmu, d->divs[j].reg) &
				   (u32)GENMASK(d->divs[j].width - 1, 0));
		seq_putc(s, '\n');
		mutex_unlock(&c->lock);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(state);

/*
 * What s2m_set_ldo_dvs_control() of the vendor regulator driver writes to
 * bits 7:3 of LDO7_DVS (BUCK2) and LDO10_DVS (BUCK3) for the fuses.
 */
static u8 x_ldo_dvs_bits(bool buck2, unsigned int vthr, unsigned int delta)
{
	static const u8 vthr2[] = { 0x6, 0x3, 0x5, 0x4 };
	static const u8 vthr3[] = { 0x4, 0x3, 0x5, 0x6 };
	static const u8 delta2[] = { 0x3, 0x0, 0x2, 0x1 };
	static const u8 delta3[] = { 0x1, 0x0, 0x2, 0x3 };

	vthr &= 3;
	delta &= 3;
	return buck2 ? vthr2[vthr] << 5 | delta2[delta] << 3 :
		       vthr3[vthr] << 5 | delta3[delta] << 3;
}

/* BUCK2 + this may not exceed BUCK2_ASV_MAX while the LDO tracks it */
static unsigned int x_buck2_delta_uv(unsigned int delta)
{
	static const unsigned int uv[] = { 100000, 0, 75000, 50000 };

	return uv[delta & 3];
}

static int x_check_pmic(struct x8890_cluster *c, const struct asv8890_fuse *f)
{
	const bool buck2 = c->desc->id == EXYNOS8890_MNGS;
	struct regmap *map = regulator_get_regmap(c->reg);
	unsigned int reg = buck2 ? S2MPS16_REG_LDO7_DVS : S2MPS16_REG_LDO10_DVS;
	unsigned int val;
	u8 want;
	int ret;

	if (IS_ERR(map))
		return PTR_ERR(map);
	ret = regmap_read(map, reg, &val);
	if (ret)
		return ret;
	want = buck2 ? x_ldo_dvs_bits(true, f->mngs_vthr, f->mngs_delta) :
		       x_ldo_dvs_bits(false, f->apollo_vthr, f->apollo_delta);
	if ((val & 0xf8) != want || (buck2 && !(val & BIT(2)))) {
		dev_err(c->dev, "%s: PMIC register %#x is %#x; Samsung's driver would have %#x in bits 7:3%s for this chip: not scaling\n",
			c->desc->name, reg, val, want,
			buck2 ? " and bit 2 set" : "");
		return -EINVAL;
	}
	dev_info(c->dev, "%s: PMIC register %#x = %#x, SRAM LDO follows the rail\n",
		 c->desc->name, reg, val);
	return 0;
}

static int x_map(struct device *dev, const char *prop, struct x8890_io *io)
{
	struct device_node *cmu = of_parse_phandle(dev->of_node, prop, 0);
	struct resource res;
	int ret;

	if (!cmu)
		return -ENODEV;
	ret = of_address_to_resource(cmu, 0, &res);
	of_node_put(cmu);
	if (ret)
		return ret;
	io->pa = res.start;
	io->va = devm_ioremap(dev, res.start, resource_size(&res));
	return io->va ? 0 : -ENOMEM;
}

static int x_map_reg(struct platform_device *pdev, const char *name,
		     struct x8890_io *io)
{
	struct resource *res =
		platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return -ENODEV;
	io->pa = res->start;
	io->va = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	return io->va ? 0 : -ENOMEM;
}

static int x_cluster_setup(struct platform_device *pdev,
			   struct x8890_cluster *c, const struct x8890_io *top,
			   const struct asv8890_fuse *fuse)
{
	const struct x8890_desc *d = c->desc;
	const struct ect8890_dvfs_domain *dvfs;
	unsigned int lv, col, i, n = 0, extra = 0;
	int cpu, level, ret;

	c->dev = &pdev->dev;
	c->trace_left = trace;
	mutex_init(&c->lock);
	c->top = *top;
	c->ect = exynos8890_ect_cluster(d->id);
	if (!c->ect) {
		dev_err(c->dev, "%s: no ECT/ASV table\n", d->name);
		return -ENODEV;
	}
	dvfs = c->ect->dvfs;

	/* Every clock the ECT lists must be one this driver knows */
	c->pll_col = -1;
	for (col = 0; col < dvfs->num_clocks; col++) {
		if (!strcmp(dvfs->clock[col], d->pll_name)) {
			c->pll_col = col;
			continue;
		}
		for (i = 0; i < d->num_divs; i++)
			if (!strcmp(dvfs->clock[col], d->divs[i].ect_name))
				c->col[col] = &d->divs[i];
		if (!c->col[col]) {
			dev_err(c->dev, "%s: unknown ECT clock %s\n", d->name,
				dvfs->clock[col]);
			return -EINVAL;
		}
	}
	if (c->pll_col < 0)
		return -EINVAL;

	for_each_possible_cpu(cpu)
		if ((MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) == 1) ==
		    (d->id == EXYNOS8890_APOLLO))
			cpumask_set_cpu(cpu, &c->cpus);

	ret = x_map(&pdev->dev, d->cmu_prop, &c->cmu);
	if (ret)
		return ret;
	if (d->id == EXYNOS8890_MNGS) {
		ret = x_map_reg(pdev, "mngs-ema", &c->ema);
		if (!ret)
			ret = x_map_reg(pdev, "mngs-assist", &c->assist);
	} else {
		ret = x_map_reg(pdev, "apollo-ema", &c->ema);
	}
	if (ret)
		return ret;

	c->reg = devm_regulator_get_optional(c->dev, d->supply);
	if (IS_ERR(c->reg))
		return dev_err_probe(c->dev, PTR_ERR(c->reg), "%s-supply\n",
				     d->supply);
	ret = x_check_pmic(c, fuse);
	if (ret)
		return ret;

	level = x_hw_level(c);
	if (level < 0) {
		dev_err(c->dev, "%s: clocks are at no ECT level (PLL %u kHz, mux %#x, div %#x)\n",
			d->name, x_pll_khz(c), x_read(&c->cmu, MUX_CPU),
			x_read(&c->cmu, DIV_CPU));
		return -EINVAL;
	}
	c->level = level;
	ret = regulator_get_voltage(c->reg);
	if (ret < 0)
		return ret;
	c->uv = ret;
	c->boot_uv = c->ect->uv[level];
	if (dvfs->boot_level >= 0 && (u32)dvfs->boot_level < c->ect->num_levels)
		c->boot_uv = max(c->boot_uv, c->ect->uv[dvfs->boot_level]);
	dev_info(c->dev, "%s: found at %u kHz (level %d), rail %u uV, table says %u uV\n",
		 d->name, c->ect->khz[level], level, c->uv,
		 c->ect->uv[level]);
	if (c->uv < c->ect->uv[level]) {
		dev_err(c->dev, "%s: rail is below the table voltage: not scaling\n",
			d->name);
		return -EINVAL;
	}

	c->freq_table = devm_kcalloc(c->dev, c->ect->num_levels + 1,
				     sizeof(*c->freq_table), GFP_KERNEL);
	if (!c->freq_table)
		return -ENOMEM;
	if (d->id == EXYNOS8890_MNGS)
		extra = x_buck2_delta_uv(fuse->mngs_delta);
	for (lv = 0; lv < c->ect->num_levels; lv++) {
		u32 khz = c->ect->khz[lv];
		unsigned int uv = x_level_uv(c, lv, true);

		if (khz < d->min_khz || khz > d->max_khz)
			continue;
		c->freq_table[n].driver_data = lv;
		c->freq_table[n].frequency = khz;
		if (!x_pll_rate(c, x_ect_value(c, lv, c->pll_col)) ||
		    x_ect_value(c, lv, c->pll_col) != khz ||
		    (d->id == EXYNOS8890_MNGS && uv + extra > BUCK2_ASV_MAX) ||
		    regulator_is_supported_voltage(c->reg, uv, uv +
					ECT8890_PMIC_STEP_UV - 1) <= 0) {
			dev_warn(c->dev, "%s: %u kHz (%u uV with cold offset) not usable on this chip/rail, left out\n",
				 d->name, khz, uv);
			c->freq_table[n].frequency = CPUFREQ_ENTRY_INVALID;
		}
		n++;
	}
	c->freq_table[n].frequency = CPUFREQ_TABLE_END;
	if (c->freq_table[0].frequency == CPUFREQ_TABLE_END)
		return -EINVAL;
	for (i = 0; i < n; i++)
		if (c->freq_table[i].driver_data == c->level &&
		    c->freq_table[i].frequency != CPUFREQ_ENTRY_INVALID)
			return 0;
	dev_err(c->dev, "%s: the present frequency is not among the usable ones (rail constraints missing from the device tree?)\n",
		d->name);
	return -EINVAL;
}

static int x8890_cpufreq_probe(struct platform_device *pdev)
{
	const struct asv8890_fuse *fuse = exynos8890_asv_fuse();
	struct x8890_io top;
	int i, ret;

	if (!fuse) {
		dev_err(&pdev->dev, "ASV fuses not read: no voltages, not scaling\n");
		return -ENODEV;
	}
	ret = x_map(&pdev->dev, "samsung,cmu-top", &top);
	if (ret)
		return ret;
	for (i = 0; i < EXYNOS8890_NR_CLUSTERS; i++) {
		x8890_clusters[i].desc = &x8890_descs[i];
		ret = x_cluster_setup(pdev, &x8890_clusters[i], &top, fuse);
		if (ret)
			return ret;
	}

	INIT_DELAYED_WORK(&x8890_cold_work, x8890_cold_fn);
	ret = cpufreq_register_driver(&x8890_cpufreq_driver);
	if (ret)
		return ret;
	register_reboot_notifier(&x8890_reboot_nb);
	queue_delayed_work(system_freezable_wq, &x8890_cold_work, 0);
	debugfs_create_file("state", 0444,
			    debugfs_create_dir("exynos8890-cpufreq", NULL),
			    NULL, &state_fops);
	dev_info(&pdev->dev, "scaling enabled (asv_limit=%d)\n", asv_limit);
	return 0;
}

static const struct of_device_id x8890_cpufreq_of_match[] = {
	{ .compatible = "samsung,exynos8890-cpufreq" },
	{ }
};

static struct platform_driver x8890_cpufreq_platdrv = {
	.probe = x8890_cpufreq_probe,
	.driver = {
		.name = "exynos8890-cpufreq",
		.of_match_table = x8890_cpufreq_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init x8890_cpufreq_init(void)
{
	if (!enable)
		return 0;
	return platform_driver_register(&x8890_cpufreq_platdrv);
}
late_initcall(x8890_cpufreq_init);
