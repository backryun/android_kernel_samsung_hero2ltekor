// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Exynos 8890: clock and voltage levels of the GPU.
 *
 * The levels are those of Samsung's GPU driver up to its 650 MHz limit
 * (gpu_exynos8890.c). PLL rates, dividers and the voltages of this chip come
 * at run time from the boot loader's ECT and the ASV fuses.
 *
 * Without permission (g3d8890.unlocked) only levels are used that the rails
 * cover as the boot loader left them, and no voltage register is written.
 * With it vdd_g3d follows the level. vdd_extra, the rail of the GPU's
 * memories, is never written.
 *
 * Order of a step, as GPU_SET_CLK_VOL() in Samsung's gpu_dvfs_api.c: voltage
 * up before a faster clock, voltage down after a slower one. The clock step
 * is transition() of pwrcal-dfs.c: the GPU moves to a divided BUS0_PLL while
 * G3D_PLL is reprogrammed. The GPU faults if its PLL changes under it.
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/string.h>

#include "exynos8890_g3d.h"

/* Limit of the permission to raise vdd_g3d: Samsung's value for 650 MHz */
#define G3D8890_MAX_UV		706250

/*
 * The clock during a PLL change: 528 MHz from BUS0_PLL, halved. Samsung's
 * dfsg3d_switches[] takes 528 MHz when 546 MHz or more is involved. The half
 * always does: it is slower than 338 MHz and so needs no more voltage.
 */
#define G3D8890_PARK_HZ		264000000UL

/* CMU_G3D; the status registers show the selected input one-hot */
#define STAT_MUX_BUS_PLL_USER	0x0604
#define STAT_MUX_G3D		0x060c
#define STAT_MUX_INPUT(n)	BIT(12 + (n))
#define STAT_MUX_MASK		GENMASK(13, 12)

/* CMU_TOP */
#define G3D_PLL_CON0		0x01e0
#define PLL_ENABLE		BIT(31)
#define PLL_LOCKED		BIT(29)
#define DIV_SCLK_BUS_PLL_G3D	0x04fc
#define DIV_BUSY		BIT(25)

#define POLL_TIMEOUT_US		1000

static const unsigned int g3d8890_mhz[G3D8890_NR_LEVELS] = {
	260, 338, 419, 546, 600, 650,
};

/* Dividers behind the mux: name in the ECT, register in CMU_G3D, field */
static const struct {
	const char *name;
	u32 reg;
	u32 mask;
} g3d8890_divs[G3D8890_NR_DIVS] = {
	{ "G3D_DIV_ACLK_G3D", 0x0400, 0x7 },
	{ "G3D_DIV_PCLK_G3D", 0x0404, 0x7 },
	{ "G3D_DIV_SCLK_HPM_G3D", 0x0408, 0x3 },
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
				      int lv,
				      const struct g3d8890_found *found)
{
	int i;

	if (!g3d->asv_en[lv] || !g3d->dvfs->level_en[lv])
		return G3D8890_NO_ENTRY;
	if (l->mem_uv > found->mem_uv)
		return G3D8890_NO_MEM;
	for (i = 0; i < G3D8890_NR_DIVS; i++)
		if (g3d8890_setting(g3d, lv, g3d8890_divs[i].name) !=
		    found->div[i])
			return G3D8890_NO_DIV;
	if (l->uv <= found->uv)
		return G3D8890_BASE;
	return l->uv <= G3D8890_MAX_UV ? G3D8890_UPPER : G3D8890_OVER_LIMIT;
}

/*
 * Which levels this chip can use with the rails and dividers as found. A rail
 * that could not be read (an error code in @found) covers nothing.
 */
void g3d8890_choose(struct g3d8890_level *level,
		    const struct exynos8890_domain_table *g3d,
		    const struct exynos8890_domain_table *mem,
		    const struct g3d8890_found *found)
{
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
		l->use = g3d8890_judge(l, g3d, lv, found);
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

/* The clock framework does not wait until a mux has really switched */
static int g3d8890_set_mux(struct g3d8890 *g, struct clk *parent, int input)
{
	int ret = clk_set_parent(g->mux, parent);

	if (ret)
		return ret;
	return g3d8890_wait(g->cmu_g3d + STAT_MUX_G3D, STAT_MUX_MASK,
			    STAT_MUX_INPUT(input));
}

/*
 * On an error the GPU stays on the clock it has at that point, and the
 * parking clock stays on: which of the two inputs a mux that does not answer
 * uses is not known.
 */
static int g3d8890_set_clock(struct g3d8890 *g, unsigned long hz)
{
	int ret;

	ret = clk_prepare_enable(g->park);
	if (ret)
		return ret;
	ret = g3d8890_set_mux(g, g->park, 1);
	if (ret)
		return ret;

	ret = clk_set_rate(g->pll, hz);
	if (ret)
		return ret;
	/* Nor does it report a PLL that did not lock */
	ret = g3d8890_wait(g->cmu_top + G3D_PLL_CON0, PLL_ENABLE | PLL_LOCKED,
			   PLL_ENABLE | PLL_LOCKED);
	if (ret)
		return ret;
	if (clk_get_rate(g->pll) != hz)
		return -EIO;

	ret = g3d8890_set_mux(g, g->pll_user, 0);
	if (ret)
		return ret;
	clk_disable_unprepare(g->park);
	return 0;
}

/* The regulator core waits for the ramp; the PMIC's register is not cached */
static int g3d8890_set_voltage(struct g3d8890 *g, int uv)
{
	int ret = regulator_set_voltage(g->vdd, uv, uv);
	int now = regulator_get_voltage(g->vdd);

	if (!ret && now == uv) {
		g->uv = uv;
		return 0;
	}
	g->uv_failed = true;
	dev_err(g->dev,
		"exynos8890: vdd_g3d %d -> %d uV failed (%d), reads %d uV: locked until reboot\n",
		g->uv, uv, ret, now);
	return ret ?: -EIO;
}

/* The fastest level not above @hz that may be used now */
static const struct g3d8890_level *g3d8890_pick(const struct g3d8890 *g,
						unsigned long hz)
{
	const struct g3d8890_level *best = g->boot;
	int i;

	if (g->hold)
		return best;
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		const struct g3d8890_level *l = &g->level[i];

		if (l->use == G3D8890_BASE ||
		    (l->use == G3D8890_UPPER && g->unlocked && !g->uv_failed))
			if (l->hz <= hz)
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
	const struct g3d8890_level *to = g3d8890_pick(g, hz);
	int uv = max(to->uv, g->found.uv);
	int ret;

	if (g->clk_failed || to == g->cur)
		return g->cur;

	if (uv > g->uv && g3d8890_set_voltage(g, uv))
		return g->cur;

	ret = g3d8890_set_clock(g, to->hz);
	if (ret) {
		g->clk_failed = true;
		dev_err(g->dev,
			"exynos8890: clock change to %lu Hz failed (%d), the GPU stays at %lu Hz until reboot\n",
			to->hz, ret, clk_get_rate(g->mux));
		return g->cur;
	}
	g->cur = to;

	if (uv < g->uv && !g->uv_failed)
		g3d8890_set_voltage(g, uv);
	return to;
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

	g->found.uv = regulator_get_voltage(g->vdd);
	g->found.mem_uv = regulator_get_voltage(g->vmem);
	for (i = 0; i < G3D8890_NR_DIVS; i++)
		g->found.div[i] = readl(g->cmu_g3d + g3d8890_divs[i].reg) &
				  g3d8890_divs[i].mask;
	g->uv = g->found.uv;

	g3d8890_choose(g->level, g3d, mem, &g->found);
	for (i = 0; i < G3D8890_NR_LEVELS; i++) {
		struct g3d8890_level *l = &g->level[i];

		if (l->use != G3D8890_BASE && l->use != G3D8890_UPPER)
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

	/* Never off: the framework would stop it whenever the GPU is parked */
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
