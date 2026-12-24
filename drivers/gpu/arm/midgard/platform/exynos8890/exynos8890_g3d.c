// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 8890: clock and voltage levels of the GPU.
 *
 * The levels are those of Samsung's GPU driver up to its 650 MHz limit
 * (gpu_exynos8890.c). PLL rates, dividers and the voltages of this chip come
 * at run time from the boot loader's ECT and the ASV fuses.
 *
 * Without permission (g3d8890.permit) only levels are used that the rails
 * cover as the boot loader left them, and no voltage register is written.
 * With the permission for vdd_g3d that rail follows the level. From 546 MHz
 * on the GPU's memories need a higher vdd_extra, too. That takes a second
 * permission, and without it vdd_extra is never written.
 *
 * Order of a step, as GPU_SET_CLK_VOL() in Samsung's gpu_dvfs_api.c:
 * vdd_extra, vdd_g3d, then a faster clock; a slower clock, vdd_g3d, then
 * vdd_extra. The clock step is transition() of pwrcal-dfs.c: the GPU moves to
 * a divided BUS0_PLL while G3D_PLL and the divider are changed. The GPU
 * faults if its PLL changes under it.
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/string.h>

#include "exynos8890_g3d.h"

/* Limits of the two permissions: Samsung's values for 650 MHz */
#define G3D8890_MAX_UV		706250
#define G3D8890_MAX_MEM_UV	800000

/*
 * On a cold chip Samsung adds this to vdd_g3d for every level, not to
 * vdd_extra (GPU_VOLTAGE_OFFSET_MARGIN, gpu_tmu_notifier()).
 */
#define G3D8890_COLD_UV		25000

/*
 * The clock during a PLL change: 528 MHz from BUS0_PLL, halved. Samsung's
 * dfsg3d_switches[] takes 528 MHz when 546 MHz or more is involved. The half
 * always does: it is slower than 338 MHz and so needs no more voltage.
 */
#define G3D8890_PARK_HZ		264000000UL

/* CMU_G3D; the status registers show the selected input one-hot */
#define DIV_SCLK_HPM_G3D	0x0408
#define HPM_RATIO		GENMASK(1, 0)
#define STAT_MUX_G3D_PLL_USER	0x0600
#define STAT_MUX_BUS_PLL_USER	0x0604
#define STAT_MUX_G3D		0x060c
#define STAT_MUX_INPUT(n)	BIT(12 + (n))
#define STAT_MUX_MASK		GENMASK(13, 12)

/* CMU_TOP */
#define G3D_PLL_CON0		0x01e0
#define PLL_ENABLE		BIT(31)
#define PLL_LOCKED		BIT(29)
#define DIV_SCLK_BUS_PLL_G3D	0x04fc

/* In both */
#define DIV_BUSY		BIT(25)

#define POLL_TIMEOUT_US		1000

static const unsigned int g3d8890_mhz[G3D8890_NR_LEVELS] = {
	260, 338, 419, 546, 600, 650,
};

/*
 * Dividers behind the mux that no level changes: name in the ECT, register in
 * CMU_G3D, field. The fourth one, HPM, differs from 546 MHz on.
 */
static const struct {
	const char *name;
	u32 reg;
	u32 mask;
} g3d8890_divs[G3D8890_NR_DIVS] = {
	{ "G3D_DIV_ACLK_G3D", 0x0400, 0x7 },
	{ "G3D_DIV_PCLK_G3D", 0x0404, 0x7 },
	{ "G3D_DIV_SCLK_ATE_G3D", 0x040c, 0xf },
};

static int g3d8890_find(const struct exynos8890_domain_table *t, u32 khz)
{
	u32 i;

	for (i = 0; i < t->num_levels; i++)
		if (t->khz[i] == khz)
			return i;
	return -1;
}

/* The setting of one clock at one level, U32_MAX if the table has none */
static u32 g3d8890_setting(const struct exynos8890_domain_table *t, int lv,
			   const char *clock)
{
	const struct ect8890_dvfs_domain *d = t->dvfs;
	u32 i;

	for (i = 0; i < d->num_clocks; i++)
		if (!strcmp(d->clock[i], clock))
			return d->value[lv * d->num_clocks + i];
	return U32_MAX;
}

static enum g3d8890_use g3d8890_judge(const struct g3d8890_level *l,
				      const struct exynos8890_domain_table *g3d,
				      int lv, int base_mem_uv,
				      const struct g3d8890_found *found)
{
	int i;

	if (!g3d->asv_en[lv] || !g3d->dvfs->level_en[lv])
		return G3D8890_NO_ENTRY;
	if (found->mem_uv < base_mem_uv || l->mem_uv > G3D8890_MAX_MEM_UV)
		return G3D8890_NO_MEM;
	for (i = 0; i < G3D8890_NR_DIVS; i++)
		if (g3d8890_setting(g3d, lv, g3d8890_divs[i].name) !=
		    found->div[i])
			return G3D8890_NO_DIV;
	if (l->uv > max(found->uv, G3D8890_MAX_UV))
		return G3D8890_OVER_LIMIT;
	/* Also when a reset left vdd_extra up: these levels stay separate */
	if (l->mem_uv > base_mem_uv)
		return G3D8890_UPPER_MEM;
	return l->uv <= found->uv ? G3D8890_BASE : G3D8890_UPPER;
}

/*
 * Which levels this chip can use with the rails and dividers as found. A rail
 * that could not be read (an error code in @found) covers nothing. The boot
 * loader is taken to leave vdd_extra for the slowest level.
 */
void g3d8890_choose(struct g3d8890_level *level,
		    const struct exynos8890_domain_table *g3d,
		    const struct exynos8890_domain_table *mem,
		    const struct g3d8890_found *found)
{
	int base = g3d8890_find(mem, g3d8890_mhz[0] * 1000);
	int base_mem_uv = base < 0 ? INT_MAX : mem->uv[base];
	int i;

	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		struct g3d8890_level *l = &level[i];
		u32 khz = g3d8890_mhz[i] * 1000;
		int lv = g3d8890_find(g3d, khz);
		int mlv = g3d8890_find(mem, khz);

		*l = (struct g3d8890_level){
			.mhz = g3d8890_mhz[i],
			.use = G3D8890_NO_ENTRY,
		};
		if (lv < 0 || mlv < 0)
			continue;
		l->uv = g3d->uv[lv];
		l->mem_uv = mem->uv[mlv];
		l->hz = g3d8890_setting(g3d, lv, "G3D_PLL") * 1000UL;
		l->hpm = g3d8890_setting(g3d, lv, "G3D_DIV_SCLK_HPM_G3D");
		l->use = g3d8890_judge(l, g3d, lv, base_mem_uv, found);
	}
}

/* Whether the permissions cover the level */
bool g3d8890_allowed(const struct g3d8890 *g, const struct g3d8890_level *l)
{
	switch (l->use) {
	case G3D8890_BASE:
		return true;
	case G3D8890_UPPER:
		return g->permit[G3D8890_PERMIT_VDD] && !g->uv_failed;
	case G3D8890_UPPER_MEM:
		return g->permit[G3D8890_PERMIT_VDD] &&
		       g->permit[G3D8890_PERMIT_VMEM] && !g->uv_failed;
	default:
		return false;
	}
}

/* One line: rails as found, and what became of each level */
int g3d8890_describe(const struct g3d8890 *g, char *buf, size_t size)
{
	int i, n;

	n = scnprintf(buf, size, "vdd_g3d %d uV, vdd_extra %d uV as found;",
		      g->found.uv, g->found.mem_uv);
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		const struct g3d8890_level *l = &g->level[i];

		n += scnprintf(buf + n, size - n, "%s %u MHz ", i ? "," : "",
			       l->mhz);
		switch (l->use) {
		case G3D8890_BASE:
			n += scnprintf(buf + n, size - n, "ok");
			break;
		case G3D8890_UPPER:
			n += scnprintf(buf + n, size - n,
				       "locked (vdd_g3d %d uV)", l->uv);
			break;
		case G3D8890_UPPER_MEM:
			n += scnprintf(buf + n, size - n,
				       "locked (vdd_g3d %d uV, vdd_extra %d uV)",
				       l->uv, l->mem_uv);
			break;
		case G3D8890_OVER_LIMIT:
			n += scnprintf(buf + n, size - n,
				       "off (vdd_g3d %d uV is over the limit)",
				       l->uv);
			break;
		case G3D8890_NO_MEM:
			n += scnprintf(buf + n, size - n,
				       "off (needs vdd_extra %d uV)",
				       l->mem_uv);
			break;
		case G3D8890_NO_DIV:
			n += scnprintf(buf + n, size - n,
				       "off (needs other dividers)");
			break;
		case G3D8890_NO_PLL:
			n += scnprintf(buf + n, size - n, "off (no PLL rate)");
			break;
		case G3D8890_NO_ENTRY:
			n += scnprintf(buf + n, size - n, "off (not in table)");
			break;
		}
	}
	return n;
}

static int g3d8890_wait(void __iomem *reg, u32 mask, u32 want)
{
	u32 val;

	return readl_poll_timeout(reg, val, (val & mask) == want, 1,
				  POLL_TIMEOUT_US);
}

static int g3d8890_wait_pll(struct g3d8890 *g)
{
	return g3d8890_wait(g->cmu_top + G3D_PLL_CON0, PLL_ENABLE | PLL_LOCKED,
			    PLL_ENABLE | PLL_LOCKED);
}

/* The clock framework does not wait until a mux has really switched */
static int g3d8890_set_mux(struct g3d8890 *g, struct clk *parent, int input)
{
	int ret = clk_set_parent(g->mux, parent);

	if (ret)
		return ret;
	return g3d8890_wait(g->cmu_g3d + STAT_MUX_G3D, STAT_MUX_MASK,
			    STAT_MUX_INPUT(input));
}

/* The divider of the process monitor. Only while the GPU is parked. */
static int g3d8890_set_hpm(struct g3d8890 *g, u32 ratio)
{
	void __iomem *reg = g->cmu_g3d + DIV_SCLK_HPM_G3D;
	int ret;

	if ((readl(reg) & HPM_RATIO) == ratio)
		return 0;
	ret = clk_set_rate(g->hpm_div,
			   DIV_ROUND_UP(clk_get_rate(g->mux), ratio + 1));
	if (ret)
		return ret;
	return g3d8890_wait(reg, DIV_BUSY | HPM_RATIO, ratio);
}

/*
 * On an error the GPU stays on the clock it has at that point, and the
 * parking clock stays on: which of the two inputs a mux that does not answer
 * uses is not known.
 */
static int g3d8890_set_clock(struct g3d8890 *g, const struct g3d8890_level *to)
{
	int ret;

	ret = clk_prepare_enable(g->park);
	if (ret)
		return ret;
	ret = g3d8890_set_mux(g, g->park, 1);
	if (ret)
		return ret;

	ret = g3d8890_set_hpm(g, to->hpm);
	if (ret)
		return ret;
	ret = clk_set_rate(g->pll, to->hz);
	if (ret)
		return ret;
	/* Nor does it report a PLL that did not lock */
	ret = g3d8890_wait_pll(g);
	if (ret)
		return ret;
	if (clk_get_rate(g->pll) != to->hz)
		return -EIO;

	ret = g3d8890_set_mux(g, g->pll_user, 0);
	if (ret)
		return ret;
	clk_disable_unprepare(g->park);
	return 0;
}

/* A cold GPU stays at the boot loader's level when its rail may not be raised */
static bool g3d8890_held(const struct g3d8890 *g)
{
	return g->hold ||
	       (g->cold && (!g->permit[G3D8890_PERMIT_VDD] || g->uv_failed));
}

static int g3d8890_margin(const struct g3d8890 *g)
{
	return g->cold && !g3d8890_held(g) ? G3D8890_COLD_UV : 0;
}

/* The regulator core waits for the ramp; the PMIC's register is not cached */
static int g3d8890_set_rail(struct g3d8890 *g, struct g3d8890_rail *rail,
			    int uv)
{
	int ret, now;

	if (uv == rail->uv)
		return 0;
	/* After a failure neither rail is written any more */
	if (g->uv_failed)
		return -EIO;
	if (uv > rail->max + (rail == &g->vdd ? g3d8890_margin(g) : 0))
		return -ERANGE;

	ret = regulator_set_voltage(rail->reg, uv, uv);
	now = regulator_get_voltage(rail->reg);
	if (!ret && now == uv) {
		rail->uv = uv;
		return 0;
	}
	g->uv_failed = true;
	dev_err(g->dev,
		"exynos8890: %s %d -> %d uV failed (%d), reads %d uV: locked until reboot\n",
		rail->name, rail->uv, uv, ret, now);
	return ret ?: -EIO;
}

/* The fastest level not above @hz that may be used now */
static const struct g3d8890_level *g3d8890_pick(const struct g3d8890 *g,
						unsigned long hz)
{
	const struct g3d8890_level *best = g->boot;
	int i;

	if (g3d8890_held(g))
		return best;
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		const struct g3d8890_level *l = &g->level[i];

		if (l->hz <= hz && g3d8890_allowed(g, l))
			best = l;
	}
	return best;
}

/*
 * Go to the fastest usable level not above @hz. Returns the level the GPU is
 * at afterwards; after a failure that is the old one.
 */
const struct g3d8890_level *g3d8890_set_rate(struct g3d8890 *g,
					     unsigned long hz)
{
	/* Without its PLL the GPU is at that level already, but the rails move */
	const struct g3d8890_level *to = g->asleep ? g->boot :
						     g3d8890_pick(g, hz);
	int uv = max(to->uv + g3d8890_margin(g), g->found.uv);
	int mem_uv = max(to->mem_uv, g->found.mem_uv);
	int ret;

	if (g->clk_failed)
		return g->cur;

	if (g3d8890_set_rail(g, &g->vmem, max(mem_uv, g->vmem.uv)) ||
	    g3d8890_set_rail(g, &g->vdd, max(uv, g->vdd.uv)))
		return g->cur;

	/* The same level with another margin: only the rail moves */
	ret = to == g->cur ? 0 : g3d8890_set_clock(g, to);
	if (ret) {
		g->clk_failed = true;
		dev_err(g->dev,
			"exynos8890: clock change to %lu Hz failed (%d), the GPU stays at %lu Hz until reboot\n",
			to->hz, ret, clk_get_rate(g->mux));
		return g->cur;
	}
	g->cur = to;

	/* The memories never lose voltage before the logic has */
	if (!g3d8890_set_rail(g, &g->vdd, uv))
		g3d8890_set_rail(g, &g->vmem, mem_uv);
	return to;
}

/* The input of the block: 0 the oscillator, 1 G3D_PLL */
static int g3d8890_set_input(struct g3d8890 *g, int input)
{
	int ret = clk_set_parent(g->pll_user, input ? g->pll : g->osc);

	if (ret)
		return ret;
	return g3d8890_wait(g->cmu_g3d + STAT_MUX_G3D_PLL_USER, STAT_MUX_MASK,
			    STAT_MUX_INPUT(input));
}

/*
 * For a GPU that is off and at the boot loader's level: the block goes to the
 * 26 MHz oscillator and G3D_PLL stops, the first half of what Samsung's kernel
 * does with an idle GPU (g3d_prev() in S5E8890-pmu.c). The block keeps its
 * power and a clock: its registers answer and nothing in it is lost.
 */
int g3d8890_sleep(struct g3d8890 *g)
{
	int ret;

	if (g->clk_failed || g->cur != g->boot)
		return -EBUSY;

	ret = g3d8890_set_input(g, 0);
	if (ret) {
		/* The PLL still runs, so either input of the mux is alive */
		g->clk_failed = true;
		dev_err(g->dev, "exynos8890: no switch to the oscillator (%d), the clock stays as it is until reboot\n",
			ret);
		return ret;
	}
	clk_disable_unprepare(g->pll);
	g->asleep = true;
	return 0;
}

int g3d8890_wake(struct g3d8890 *g)
{
	int ret;

	ret = clk_prepare_enable(g->pll);
	if (!ret)
		ret = g3d8890_wait_pll(g);
	if (!ret)
		ret = g3d8890_set_input(g, 1);
	g->asleep = false;
	if (ret) {
		g->clk_failed = true;
		dev_err(g->dev, "exynos8890: G3D_PLL does not come back (%d, CON0 %#x), the GPU stays at %lu Hz until reboot\n",
			ret, readl(g->cmu_top + G3D_PLL_CON0),
			clk_get_rate(g->mux));
	}
	return ret;
}

/* The PLL rate behind an ECT value, which has whole kHz only */
static unsigned long g3d8890_pll_rate(struct g3d8890 *g, unsigned long hz)
{
	long rate = clk_round_rate(g->pll, hz + 999);

	return rate >= (long)hz ? rate : 0;
}

/* Sets up the parking clock while nothing uses it */
static int g3d8890_setup_park(struct g3d8890 *g)
{
	int ret;

	ret = clk_prepare_enable(g->park);
	if (ret)
		return ret;
	ret = clk_set_rate(g->park_div, G3D8890_PARK_HZ);
	if (!ret)
		ret = g3d8890_wait(g->cmu_top + DIV_SCLK_BUS_PLL_G3D, DIV_BUSY,
				   0);
	if (!ret)
		ret = g3d8890_wait(g->cmu_g3d + STAT_MUX_BUS_PLL_USER,
				   STAT_MUX_MASK, STAT_MUX_INPUT(1));
	if (!ret && clk_get_rate(g->park) != G3D8890_PARK_HZ)
		ret = -ERANGE;
	clk_disable_unprepare(g->park);
	return ret;
}

/*
 * dfsg3d_set_ema() of S5E8890-asv.c: read timing of the GPU's memories. One
 * value serves every vdd_g3d up to 750 mV, so once is enough here.
 */
static int g3d8890_setup_ema(struct g3d8890 *g, u32 ema)
{
	u32 old;
	int ret;

	ret = clk_prepare_enable(g->sysreg);
	if (ret)
		return ret;
	old = readl(g->ema);
	if (old != ema)
		writel(ema, g->ema);
	dev_info(g->dev, "exynos8890: memory timing %#x, was %#x; G3D_PLL_CON0 %#x\n",
		 readl(g->ema), old, readl(g->cmu_top + G3D_PLL_CON0));
	clk_disable_unprepare(g->sysreg);
	return 0;
}

/*
 * Reads what the boot loader left and chooses the levels. On success the
 * clock can be changed and the GPU is still at the boot loader's level.
 */
int g3d8890_setup(struct g3d8890 *g, const struct exynos8890_domain_table *g3d,
		  const struct exynos8890_domain_table *mem, u32 ema)
{
	unsigned long hz = clk_get_rate(g->mux);
	bool park_ok = false;
	int i, ret, usable = 0;

	g->found.uv = regulator_get_voltage(g->vdd.reg);
	g->found.mem_uv = regulator_get_voltage(g->vmem.reg);
	g->vdd.name = "vdd_g3d";
	g->vdd.max = G3D8890_MAX_UV;
	g->vdd.uv = g->found.uv;
	g->vmem.name = "vdd_extra";
	g->vmem.max = G3D8890_MAX_MEM_UV;
	g->vmem.uv = g->found.mem_uv;
	for (i = 0; i < G3D8890_NR_DIVS; i++)
		g->found.div[i] = readl(g->cmu_g3d + g3d8890_divs[i].reg) &
				  g3d8890_divs[i].mask;

	g3d8890_choose(g->level, g3d, mem, &g->found);
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		struct g3d8890_level *l = &g->level[i];

		if (!g3d8890_usable(l))
			continue;
		l->hz = g3d8890_pll_rate(g, l->hz);
		if (!l->hz) {
			l->use = G3D8890_NO_PLL;
			continue;
		}
		usable++;
		if (l->use != G3D8890_BASE)
			continue;
		if (l->hz == hz)
			g->boot = l;
		if (l->hz >= G3D8890_PARK_HZ)
			park_ok = true;
	}
	/* The parking clock must be safe at the voltage as found, too */
	if (!g->boot || !park_ok || usable < 2)
		return -EOPNOTSUPP;
	g->cur = g->boot;

	/*
	 * On but for g3d8890_sleep(): the framework would stop it whenever the
	 * GPU is parked.
	 */
	ret = clk_prepare_enable(g->pll);
	if (ret)
		return ret;
	ret = g3d8890_setup_park(g);
	if (!ret)
		ret = g3d8890_setup_ema(g, ema);
	if (ret)
		clk_disable_unprepare(g->pll);
	return ret;
}
