// SPDX-License-Identifier: GPL-2.0
/*
 * Exynos 8890: speed of the memory (MIF) and of the internal bus (INT), set
 * by hand through debugfs or, with the parameter "automatic", by what the CPUs, the
 * GPU, the display, the video codec and the camera need.
 *
 * The boot loader leaves both at their fastest level.  Each level is one row
 * of the ECT: multiplexers, dividers, PLLs and, for the memory, the settings
 * of controller, PHY and chips for the memory chips of this unit.
 *
 * A change of the memory speed goes over a second clock (936 or 528 MHz from
 * the bus PLLs), so that MIF_PLL can be set again.  Both moves are made by the
 * PSCDC block of the clock controller: it stops the memory, switches clocks
 * and timing set together, and lets it go on.  The CPU that waits for it, the
 * other CPUs and all other bus masters are simply held by the bus for that
 * time; Samsung's kernel makes each move with the interrupts off on one CPU,
 * holds nothing else, and runs from the same memory, and so does this driver.
 *
 * The register writes, their order and the order of clock and voltage are
 * those of Samsung's 3.18 kernel: pwrcal/S5E8890/S5E8890-dfs.c,
 * S5E8890-drampara.c, S5E8890-pll.c, pwrcal-dfs.c, and
 * devfreq/exynos/exynos-devfreq.c with exynos8890_bus_mif.c.
 *
 * As long as /sys/module/exynos8890_busfreq/parameters/on is N, which is the
 * default, nothing is written at all.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/mfd/samsung/s2mps16.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>
#include <linux/soc/samsung/exynos8890-cmu.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#define CMU_TOP			0x10570000
#define CMU_CCORE		0x105b0000
#define PMU			0x105c0000
/* One block of each kind for each of the four memory channels */
#define CMU_MIF(ch)		(0x10850000 + (ch) * 0x100000)
#define SMC(ch)			(0x10800000 + (ch) * 0x100000)
#define PHY(ch)			(0x10820000 + (ch) * 0x100000)
#define MISC(ch)		(0x10890000 + (ch) * 0x100000)
#define NUM_CH			4
#define NUM_BLOCKS		(4 + 4 * NUM_CH)
/* A write to these reaches all four */
#define MISC_ALL		0x10520000
#define PHY_ALL			0x10524000
#define SMC_ALL			0x10528000

/* CMU_TOP */
#define BUS3_PLL		0x0060	/* LOCK; CON0 is 0x100 further */
#define MUX_BUS3_PLL		0x020c
#define MUX_ACLK_CCORE_800	0x0240
#define DIV_ACLK_CCORE_800	0x03a0
#define EN_SCLK_BUS_PLL_MIF	0x0998
#define TOP0_ROOTCLKEN		0x0f10
#define TOP3_ROOTCLKEN		0x0f1c
#define PSCDC_CTRL0		0x1000
#define PSCDC_CTRL0_START	BIT(30)
#define PSCDC_CTRL0_PAUSE	BIT(31)
#define PSCDC_CTRL1		0x1004
#define PSCDC_SCI_FIFO(n)	(0x1010 + 4 * (n))
#define PSCDC_SMC_FIFO(n)	(0x1020 + 4 * (n))
/*
 * MIF_CLK_CTRL0 to 4.  They act on all channels; the result shows in each
 * CMU_MIF.
 */
#define MIF_CLK_CTRL(n)		(0x1080 + 4 * (n))
#define MIF_PLL_CON0		MIF_CLK_CTRL(0)
#define MIF_MUX_PLL		MIF_CLK_CTRL(2)
#define MIF_MUX_BUS_PLL		MIF_CLK_CTRL(3)
#define MIF_MUX_ACLK		MIF_CLK_CTRL(4)

/* CMU_MIF and CMU_CCORE */
#define MIFN_PLL_LOCK		0x0000
#define MIFN_PLL_CON0		0x0100
#define MIFN_STAT_MUX_PLL	0x0600
#define MIFN_STAT_MUX_BUS_PLL	0x0604
#define MIFN_STAT_MUX_ACLK	0x0608
#define MIFN_CG_VAL_DDRPHY	0x0a08
#define MIFN_CG_MAN_DDRPHY	0x1a08
#define PSCDC_CTRL		0x1000
#define MIFN_QCH_LH_AXI_P	0x2000

#define PLL_ENABLE		BIT(31)
#define PLL_LOCKED		BIT(29)
#define PLL_M			GENMASK(25, 16)
#define PLL_P			GENMASK(13, 8)
#define PLL_S			GENMASK(2, 0)
#define MUX_GATE		BIT(21)
#define DIV_BUSY		BIT(25)
#define MUX_SHIFT		12

/* Memory controller */
#define SMC_MODE_ADDR		0x0000
#define SMC_MODE_CTRL		0x0004
#define SMC_MODE_DATA		0x0008
#define SMC_TRN_INTERVAL	0x00c8
#define SMC_SET1		0x00b0	/* from timing set 0 to set 1 */
#define SMC_TRN_CTL		0x01d0
#define SMC_TRN_STATUS		0x01d8
#define MISC_DIRECT_CMD		0x0014
#define MISC_TIMING_SET		0x003c
#define MISC_MRS_DATA1		0x0054

/* Memory PHY */
#define PHY_CAL_CON1		0x0008
#define PHY_CAL_START_ADJ	GENMASK(15, 14)
#define PHY_CAL_PASS_ADJ	GENMASK(19, 16)
#define PHY_OFFSETC_CON1	0x0040
#define PHY_DVFS_CON		0x00b8
#define PHY_DVFS_MODE		GENMASK(31, 30)
#define PHY_DVFSN_CON(set, n)	(0x00bc + 4 * (set) + 8 * (n))
#define PHY_CON2_GATEADJ	GENMASK(11, 8)
#define PHY_ZQ_CON0		0x03c8
#define PHY_ZQ_MODE_TERM	GENMASK(23, 21)

/* PMU: what the boot loader says about the memory */
#define PMU_DREX_CAL1		0x09a4	/* address of its training data */
#define PMU_DREX_CAL2		0x09a8	/* key of the memory chips, high */
#define PMU_DREX_CAL3		0x09ac	/* and low */

/*
 * The training data, struct drampara_config_t of S5E8890-drampara.c: only
 * what a change of the level uses.  It lies in the memory inside the chip.
 */
#define TRAIN_SIZE		SZ_2K
#define TRAIN_PASS_ADJ		0x0167
#define TRAIN_START_ADJ		0x0168
#define TRAIN_MAGIC		0x03e4
#define TRAIN_LOCK		0x03e8
#define TRAIN_GATE		0x0404
#define TRAIN_MAGIC_VALUE	0x74664f40

/* Columns of a memory timing row */
#define T_NUM_SMC		26
#define T_TRN_INTERVAL		19
#define T_TRN_CTL		22
#define T_PHY			26
#define T_MR			31
#define T_COLS			38

/* Columns of the ECT table "PSCDC", kHz and MHz as Samsung uses them */
#define P_RATE			0
#define P_MUX			1
#define P_DIV			2
#define P_SCI			3
#define P_SMC			4
#define P_COLS			5

/* Samsung's lowest levels in use */
#define MIF_MIN_KHZ		421000
#define INT_MIN_KHZ		200000
/* Clocks used while MIF_PLL changes, and the levels that allow the fast one */
#define MIF_SW_FAST_KHZ		936000
#define MIF_SW_SLOW_KHZ		528000
#define MIF_SW_FAST_MIN_KHZ	845000
/* From here on the buck of the memory needs its higher threshold */
#define MIF_VTH_KHZ		1539000
/* At and below this the I/O is CMOS and the switching clock needs more */
#define MIF_CMOS_KHZ		468000
#define MIF_CMOS_EXTRA_UV	56250
#define MIF_FAST_KHZ		962000
/* What Samsung's kernel adds on a cold phone */
#define COLD_EXTRA_UV		25000

/*
 * Asleep.  Samsung sleeps with INT at 200, but holds 255 as long as the PCIe link
 * to the Wi-Fi chip is up, and ours comes up before busfreq_resume_early().
 */
#define SLEEP_MIF_KHZ		421000
#define SLEEP_INT_KHZ		255000

#define POLL_US			1000

/* The automatic control makes at most this many steps in any second */
#define MAX_STEPS		30

/* Slowest INT level for each MIF level, int_min_table[] */
static const u32 int_floor_khz[] = {
	400000, 336000, 336000, 255000, 255000, 200000,
	200000, 200000, 200000, 200000, 200000, 200000,
};

/* Clocks of the tables that this driver moves; status is 0x300 further */
static const struct busfreq_top_clk {
	const char *name;
	u16 mux, div;
	u8 width;	/* of the multiplexer */
} top_clk[] = {
	{ "ACLK_CCORE_528",	0x024c, 0x03ac, 3 },
	{ "ACLK_CCORE_264",	0x0244, 0x03a4, 2 },
	{ "ACLK_CCORE_132",	0x0250, 0x03b0, 2 },
	{ "PCLK_CCORE_66",	0x0254, 0x03b4, 2 },
	{ "ACLK_CCORE_G3D_800",	0x0248, 0x03a8, 3 },
	{ "ACLK_BUS0_528",	0x0258, 0x03b8, 2 },
	{ "ACLK_BUS0_200",	0x025c, 0x03bc, 2 },
	{ "PCLK_BUS0_132",	0x0260, 0x03c0, 2 },
	{ "ACLK_BUS1_528",	0x0264, 0x03c4, 2 },
	{ "PCLK_BUS1_132",	0x0268, 0x03c8, 2 },
	{ "ACLK_MSCL0_528",	0x0280, 0x03e0, 2 },
	{ "ACLK_MSCL1_528",	0x0284, 0x03e4, 2 },
	{ "ACLK_IMEM_266",	0x0288, 0x03e8, 2 },
	{ "ACLK_IMEM_200",	0x028c, 0x03ec, 2 },
	{ "ACLK_IMEM_100",	0x0290, 0x03f0, 2 },
	{ "ACLK_FSYS0_200",	0x0294, 0x03f4, 2 },
	{ "ACLK_FSYS1_200",	0x0298, 0x03f8, 2 },
	{ "ACLK_PERIS_66",	0x029c, 0x03fc, 2 },
	{ "ACLK_PERIC0_66",	0x02a0, 0x0400, 2 },
	{ "ACLK_PERIC1_66",	0x02a4, 0x0404, 2 },
};

/* The same in each CMU_MIF; status is 0x400 further, no gate */
static const struct busfreq_mif_clk {
	const char *name;
	u16 mux, div;
	u8 div_width;
} mif_clk[] = {
	{ "PCLK_MIF",		0x0210, 0x0400, 3 },
	{ "SCLK_HPM_MIF",	0x0214, 0x0408, 2 },
	{ "PCLK_SMC",		0x0218, 0x0404, 3 },
};

/*
 * INT clocks of the video codec and the camera.  Their own drivers set them
 * through the clock framework (s5p_mfc_pm.c, exynos-fimc-is2), so they stay
 * as they are, and vdd_int is at the boot loader's value while one of the
 * blocks is on.
 */
static const char * const others_clk[] = {
	"ACLK_MFC_", "ACLK_ISP0_", "ACLK_ISP1_", "ACLK_CAM1_",
};

/* Their power domains, with the status register in the PMU */
#define OTHERS_CODEC		3	/* the last one, see blocks_ask() */
static const char * const others_pd[] = { "cam1", "isp0", "isp1", "mfc" };
static const u32 others_status[] = {
	PMU + 0x40a4, PMU + 0x4144, PMU + 0x4164, PMU + 0x4184,
};

/* PLLs that a level may use although the clock framework sees no user */
static const char * const pll_clk[] = {
	"bus0_pll", "bus1_pll", "bus2_pll", "bus3_pll",
};

enum busfreq_type { CLK_OTHERS, CLK_MUX, CLK_DIV, CLK_MIF_PLL, CLK_BUS3_PLL };
enum busfreq_moves { MOVE_UP, MOVE_DOWN, MOVE_ALL };

struct busfreq_member {
	enum busfreq_type type;
	u32 reg;
	u32 stat;	/* CLK_MUX: status register */
	u32 gate;	/* register with MUX_GATE, or 0 */
	u32 mask;	/* before the shift */
};

struct busfreq_domain {
	struct busfreq *bf;
	const char *name;
	const struct exynos8890_domain_table *tab;
	struct busfreq_member *m;
	struct regulator *vdd;
	u32 min_khz;
	int boot_lv, lv;	/* -1: the registers match no level */
	int boot_uv, uv;
	int cmos_uv;		/* MIF: for a change to or from a CMOS level */
	u32 changes, fails, longest_us;

	/* Automatic control, with ask_lock */
	int want;		/* level for the requests of this moment */
	int aim;		/* the last choice of auto_step() */
	unsigned long until[ECT8890_MAX_LEVELS];	/* keep it so long */
	/* What it has done, with the lock of struct busfreq */
	u64 level_ns[ECT8890_MAX_LEVELS];
	u32 level_steps[ECT8890_MAX_LEVELS];
};

struct busfreq_guard {
	struct notifier_block nb;
	struct busfreq *bf;
};

struct busfreq {
	struct device *dev;
	/*
	 * One change at a time.  Taken inside the lock of a power domain (see
	 * guard_notify()), which may itself be inside the prepare lock of the
	 * clock framework, so nothing here may prepare a clock or switch a
	 * domain while holding it.
	 */
	struct mutex lock;
	spinlock_t *top_lock;
	struct regmap *pmic;
	void __iomem *base[NUM_BLOCKS];
	struct busfreq_domain mif, intr;
	struct exynos8890_domain_table mif_tab;
	const struct ect8890_gen_table *pscdc;
	const struct ect8890_timing *timing;
	const struct ect8890_pll *mif_pll, *bus3_pll;
	struct clk_bulk_data pll[ARRAY_SIZE(pll_clk)];
	/* For good: a PLL may run although the framework sees no user */
	bool pll_held;
	struct busfreq_guard guard[ARRAY_SIZE(others_pd)];
	unsigned long others_on;	/* bits of others_pd, on or about to be */
	unsigned int codec_blocks;	/* a second, 0: not known */
	bool codec_encodes;
	u64 key;
	u32 train_pa;
	u32 train_magic;
	bool train_ok;
	u8 pass_adj, start_adj;
	u16 dll_lock[NUM_CH];
	s8 gate[NUM_CH][2];
	bool volt;		/* the table's voltages are in use */
	bool volt_asked;	/* and that is what debugfs asked for */
	bool cold;
	bool vth_known;
	unsigned int boot_vth, vth;
	u32 irqs_off_us;	/* longest time */
	const char *stop;	/* why no change is made any more */
	bool asleep;
	bool go_low;		/* sleep_low, for this sleep */
	bool low;		/* at the levels for sleep, or on the way */
	unsigned int lows;
	const char *told;	/* reason that is in the log already */
	struct notifier_block pm_nb, reboot_nb, cpu_nb;

	/* Automatic control */
	bool follow;		/* it runs; changed with both locks held */
	struct delayed_work work;
	unsigned long step[MAX_STEPS];	/* times of the last ones */
	unsigned int steps, most_steps;	/* most in one second */
	ktime_t since;		/* level_ns counts up to here */
	s64 display_us;		/* longest wait of the display */
};

static bool on;
static bool automatic;		/* the parameter */
static bool sleep_low;

/* ---- registers ----------------------------------------------------------- */

static u32 busfreq_block(int i)
{
	static const u32 single[] = { CMU_TOP, CMU_CCORE, PMU, MISC_ALL };

	if (i < ARRAY_SIZE(single))
		return single[i];
	i -= ARRAY_SIZE(single);
	switch (i / NUM_CH) {
	case 0:
		return CMU_MIF(i % NUM_CH);
	case 1:
		return SMC(i % NUM_CH);
	case 2:
		return PHY(i % NUM_CH);
	default:
		return MISC(i % NUM_CH);
	}
}

static void __iomem *busfreq_reg(struct busfreq *bf, u32 pa)
{
	int i;

	for (i = 0; i < NUM_BLOCKS - 1; i++)
		if (busfreq_block(i) == (pa & ~0xffffU))
			break;
	return bf->base[i] + (pa & 0xffff);
}

static u32 rd(struct busfreq *bf, u32 pa)
{
	return readl(busfreq_reg(bf, pa));
}

static void wr(struct busfreq *bf, u32 pa, u32 val)
{
	writel(val, busfreq_reg(bf, pa));
}

static void rmw(struct busfreq *bf, u32 pa, u32 mask, u32 val)
{
	wr(bf, pa, (rd(bf, pa) & ~mask) | val);
}

static int wait_for(struct busfreq *bf, u32 pa, u32 mask, u32 want,
		    const char *what)
{
	u32 v;

	if (!readl_poll_timeout_atomic(busfreq_reg(bf, pa), v,
				       (v & mask) == want, 1, POLL_US))
		return 0;
	dev_err(bf->dev, "%s: %#x still %#x after %u us\n", what, pa, v,
		POLL_US);
	return -ETIMEDOUT;
}

/* ---- multiplexers, dividers, PLLs ----------------------------------------- */

static u32 member_value(const struct busfreq_domain *d, int lv, int i)
{
	return d->tab->dvfs->value[lv * d->tab->dvfs->num_clocks + i];
}

static int member_set(struct busfreq *bf, const struct busfreq_member *m,
		      u32 val)
{
	bool closed = m->gate && !(rd(bf, m->gate) & MUX_GATE);
	int ret;

	/* The status follows only while the clock runs */
	if (closed)
		rmw(bf, m->gate, 0, MUX_GATE);
	if (m->type == CLK_MUX) {
		rmw(bf, m->reg, m->mask << MUX_SHIFT, val << MUX_SHIFT);
		ret = wait_for(bf, m->stat, GENMASK(m->mask, 0) << MUX_SHIFT,
			       BIT(val) << MUX_SHIFT, "multiplexer");
	} else {
		rmw(bf, m->reg, m->mask, val);
		ret = wait_for(bf, m->reg, DIV_BUSY, 0, "divider");
	}
	if (closed && !ret)
		rmw(bf, m->gate, MUX_GATE, 0);
	return ret;
}

/* dfs_trans_div() and dfs_trans_mux() */
static int members_move(struct busfreq *bf, const struct busfreq_domain *d,
			enum busfreq_type type, int from, int to,
			enum busfreq_moves moves)
{
	int i, ret;

	for (i = 0; i < d->tab->dvfs->num_clocks; i++) {
		u32 a = member_value(d, from, i), b = member_value(d, to, i);

		if (d->m[i].type != type || a == b ||
		    (moves == MOVE_UP && a > b) ||
		    (moves == MOVE_DOWN && a < b))
			continue;
		ret = member_set(bf, &d->m[i], b);
		if (ret)
			return ret;
	}
	return 0;
}

/* Slower dividers first, faster ones last: no clock is too fast in between */
static int members_before(struct busfreq *bf, const struct busfreq_domain *d,
			  int from, int to)
{
	return members_move(bf, d, CLK_DIV, from, to, MOVE_UP) ?:
	       members_move(bf, d, CLK_MUX, from, to, MOVE_ALL);
}

static int members_after(struct busfreq *bf, const struct busfreq_domain *d,
			 int from, int to)
{
	return members_move(bf, d, CLK_DIV, from, to, MOVE_DOWN);
}

static u32 level_pll_khz(const struct busfreq_domain *d, int lv,
			 enum busfreq_type type)
{
	int i;

	for (i = 0; i < d->tab->dvfs->num_clocks; i++)
		if (d->m[i].type == type)
			return member_value(d, lv, i);
	return 0;
}

static const struct ect8890_pll_rate *pll_rate(const struct ect8890_pll *pll,
					       u32 khz)
{
	int i;

	for (i = 0; i < pll->num_rates; i++)
		if (pll->rate[i].hz == khz * 1000U)
			return &pll->rate[i];
	return NULL;
}

static u32 pll_pms(const struct ect8890_pll_rate *r)
{
	return FIELD_PREP(PLL_M, r->m) | FIELD_PREP(PLL_P, r->p) |
	       FIELD_PREP(PLL_S, r->s);
}

/* _clk_pll141xx_set_pms(): the PLL keeps running and locks again */
static int bus3_pll_set(struct busfreq *bf, u32 khz)
{
	const struct ect8890_pll_rate *r = pll_rate(bf->bus3_pll, khz);
	u32 con0 = CMU_TOP + BUS3_PLL + 0x100, v;

	v = rd(bf, con0) & ~(PLL_M | PLL_P | PLL_S | BIT(26));
	v |= pll_pms(r) | BIT(5);
	wr(bf, CMU_TOP + BUS3_PLL, r->p * 150);
	wr(bf, con0, v);
	return wait_for(bf, con0, PLL_LOCKED, PLL_LOCKED, "BUS3_PLL");
}

/* One write moves the multiplexer of all four channels */
static int mif_mux_set(struct busfreq *bf, u32 reg, u32 stat, u32 src)
{
	int ch, ret;

	rmw(bf, CMU_TOP + reg, BIT(MUX_SHIFT), src << MUX_SHIFT);
	for (ch = 0; ch < NUM_CH; ch++) {
		ret = wait_for(bf, CMU_MIF(ch) + stat, 3 << MUX_SHIFT,
			       BIT(src) << MUX_SHIFT, "MIF multiplexer");
		if (ret)
			return ret;
	}
	return 0;
}

/* pwrcal_pll_disable(MIF_PLL) */
static int mif_pll_off(struct busfreq *bf)
{
	int ret = mif_mux_set(bf, MIF_MUX_PLL, MIFN_STAT_MUX_PLL, 0);

	if (!ret)
		rmw(bf, CMU_TOP + MIF_PLL_CON0, PLL_ENABLE, 0);
	return ret;
}

/* _clk_pll1419x_set_rate() and the multiplexer behind the PLL */
static int mif_pll_set(struct busfreq *bf, u32 khz)
{
	const struct ect8890_pll_rate *r = pll_rate(bf->mif_pll, khz);
	u32 con0 = CMU_TOP + MIF_PLL_CON0, v;
	int ch, ret;

	rmw(bf, con0, PLL_ENABLE, 0);
	v = (rd(bf, con0) & ~(PLL_M | PLL_P | PLL_S)) | pll_pms(r);
	for (ch = 0; ch < NUM_CH; ch++)
		wr(bf, CMU_MIF(ch) + MIFN_PLL_LOCK, r->p * 150);
	wr(bf, con0, v);
	rmw(bf, con0, 0, PLL_ENABLE);
	for (ch = 0; ch < NUM_CH; ch++) {
		ret = wait_for(bf, CMU_MIF(ch) + MIFN_PLL_CON0, PLL_LOCKED,
			       PLL_LOCKED, "MIF_PLL");
		if (ret)
			return ret;
	}
	return mif_mux_set(bf, MIF_MUX_PLL, MIFN_STAT_MUX_PLL, 1);
}

/* ---- present level --------------------------------------------------------- */

static u32 member_now(struct busfreq *bf, const struct busfreq_member *m)
{
	u32 v;

	switch (m->type) {
	case CLK_MUX:
		return (rd(bf, m->reg) >> MUX_SHIFT) & m->mask;
	case CLK_DIV:
		return rd(bf, m->reg) & m->mask;
	case CLK_MIF_PLL:
	case CLK_BUS3_PLL:
		/* 0 as in the table when the oscillator is chosen instead */
		v = m->type == CLK_MIF_PLL ? MIF_MUX_PLL : MUX_BUS3_PLL;
		if (!(rd(bf, CMU_TOP + v) & BIT(MUX_SHIFT)))
			return 0;
		v = rd(bf, m->reg);
		if (!(v & PLL_ENABLE) || !FIELD_GET(PLL_P, v))
			return 0;
		/* The ECT counts MIF_PLL at twice the memory clock */
		return (m->type == CLK_MIF_PLL ? 52000 : 26000) *
		       FIELD_GET(PLL_M, v) /
		       (FIELD_GET(PLL_P, v) << FIELD_GET(PLL_S, v));
	default:
		return 0;
	}
}

static bool pscdc_busy(struct busfreq *bf)
{
	return rd(bf, CMU_TOP + PSCDC_CTRL0) &
	       (PSCDC_CTRL0_START | PSCDC_CTRL0_PAUSE);
}

/* What the clock table does not say: SCI clock and state of each channel */
static bool mif_channels_fit(struct busfreq *bf, int lv)
{
	const u32 *p = &bf->pscdc->cell[lv * P_COLS];
	u32 khz = level_pll_khz(&bf->mif, lv, CLK_MIF_PLL);
	u32 aclk = khz ? 0 : 1;
	int ch;

	if (((rd(bf, CMU_TOP + MUX_ACLK_CCORE_800) >> MUX_SHIFT) & 7) !=
	    p[P_MUX] ||
	    (rd(bf, CMU_TOP + DIV_ACLK_CCORE_800) & 0xf) != p[P_DIV] ||
	    pscdc_busy(bf))
		return false;
	for (ch = 0; ch < NUM_CH; ch++) {
		u32 v = rd(bf, CMU_MIF(ch) + MIFN_PLL_CON0);

		if (((rd(bf, CMU_MIF(ch) + MIFN_STAT_MUX_ACLK) >> MUX_SHIFT) &
		     3) != BIT(aclk))
			return false;
		if (khz && ((v & (PLL_M | PLL_P | PLL_S)) !=
			    pll_pms(pll_rate(bf->mif_pll, khz)) ||
			    !(v & PLL_ENABLE) || !(v & PLL_LOCKED)))
			return false;
	}
	return true;
}

static bool level_fits(struct busfreq *bf, const struct busfreq_domain *d,
		       int lv)
{
	int i;

	for (i = 0; i < d->tab->dvfs->num_clocks; i++)
		if (d->m[i].type != CLK_OTHERS &&
		    member_now(bf, &d->m[i]) != member_value(d, lv, i))
			return false;
	return d != &bf->mif || mif_channels_fit(bf, lv);
}

/*
 * Several INT levels differ only in the clocks left to other drivers, so ask
 * for the last known level first.
 */
static int level_now(struct busfreq *bf, const struct busfreq_domain *d)
{
	int lv;

	if (d->lv >= 0 && level_fits(bf, d, d->lv))
		return d->lv;
	for (lv = 0; lv < d->tab->num_levels; lv++)
		if (level_fits(bf, d, lv))
			return lv;
	return -1;
}

/* The slowest level that is not slower than khz */
static int level_for(const struct busfreq_domain *d, u32 khz)
{
	int lv;

	for (lv = d->tab->num_levels - 1; lv > 0; lv--)
		if (d->tab->khz[lv] >= khz)
			break;
	return lv;
}

/* ---- voltage ---------------------------------------------------------------- */

/*
 * Samsung opens the clock of the memory PHYs by hand around each change of
 * the voltage (smc_set_qchannel()), then gives it back to the hardware.
 */
static void ddrphy_clock_by_hand(struct busfreq *bf, bool hand)
{
	int i, ch;

	for (i = 0; i < NUM_CH; i++) {
		ch = hand ? i : NUM_CH - 1 - i;
		rmw(bf, CMU_MIF(ch) + (hand ? MIFN_CG_VAL_DDRPHY :
				       MIFN_CG_MAN_DDRPHY), BIT(0), hand);
		rmw(bf, CMU_MIF(ch) + (hand ? MIFN_CG_MAN_DDRPHY :
				       MIFN_CG_VAL_DDRPHY), BIT(0), hand);
	}
}

/* The voltage found at boot is also the upper limit */
static int domain_set_uv(struct busfreq *bf, struct busfreq_domain *d, int uv)
{
	int ret, now;

	if (d == &bf->mif)
		ddrphy_clock_by_hand(bf, true);
	ret = regulator_set_voltage(d->vdd, uv, d->boot_uv);
	if (d == &bf->mif)
		ddrphy_clock_by_hand(bf, false);

	/*
	 * Look at the buck itself: a write that failed may have reached it,
	 * and the regulator core does not write a value it takes for set.
	 */
	now = regulator_get_voltage(d->vdd);
	if (!ret && now < uv)
		ret = now < 0 ? now : -EIO;
	d->uv = ret ? now : uv;
	if (ret)
		dev_err(bf->dev, "%s: %d uV failed (%d), now %d uV\n", d->name,
			uv, ret, now);
	return ret;
}

static int mif_set_vth(struct busfreq *bf, unsigned int val)
{
	int ret = regmap_write(bf->pmic, S2MPS16_REG_VTH_OFFSET, val);

	if (ret)
		dev_err(bf->dev, "threshold of the memory buck failed (%d)\n",
			ret);
	/* After an error it is not known, so it is written again next time */
	bf->vth = ret ? ~0U : val;
	return ret;
}

static const char *others_running(struct busfreq *bf)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(others_pd); i++)
		if (bf->others_on & BIT(i) || rd(bf, others_status[i]) & 0xf)
			return others_pd[i];
	return NULL;
}

/* Asleep nobody measures the temperature: always enough for a cold phone */
static int sleep_uv(struct busfreq *bf, const struct busfreq_domain *d, int uv)
{
	return bf->low ? min(uv + COLD_EXTRA_UV, d->boot_uv) : uv;
}

/*
 * Voltage for a level: the boot loader's, or with volt=1 the table's.
 *
 * Asleep vdd_int stays at the boot loader's.  On the way out of sleep all power
 * domains go on (genpd_finish_resume()), possibly before the I2C bus of the PMIC
 * works, and an error of guard_notify() is not heeded there.
 */
static int level_uv(struct busfreq *bf, const struct busfreq_domain *d, int lv)
{
	if (!bf->volt || (d == &bf->intr && (bf->low || others_running(bf))))
		return d->boot_uv;
	return sleep_uv(bf, d, d->tab->uv[lv]);
}

/* ---- memory controller, PHY and chips --------------------------------------- */

static const u32 *timing_row(struct busfreq *bf, int row)
{
	return &bf->timing->value[row * T_COLS];
}

/*
 * Channels 1 and 2 are wired differently between the PHY's settings and its
 * pads: command bus -> byte 1, byte 0 -> command bus, byte 1 -> byte 0.
 */
static void phy_drive(struct busfreq *bf, int ch, const u32 *phy, int set)
{
	u32 con3 = phy[3], con4 = phy[4], ds0, ds1, ca, term0, term1, v;

	ds0 = con3 & GENMASK(5, 0);
	ds1 = FIELD_GET(GENMASK(11, 6), con3);
	ca = FIELD_GET(GENMASK(17, 12), con3);
	term0 = FIELD_GET(GENMASK(18, 16), con4);
	term1 = FIELD_GET(GENMASK(21, 19), con4);
	v = rd(bf, PHY(ch) + PHY_ZQ_CON0) & ~PHY_ZQ_MODE_TERM;

	con3 &= ~(GENMASK(17, 0) | GENMASK(31, 26));
	con4 &= ~GENMASK(21, 16);
	if (ch == 1 || ch == 2) {
		con3 |= ca | FIELD_PREP(GENMASK(11, 6), ds0) |
			FIELD_PREP(GENMASK(17, 12), ds1);
		con4 |= FIELD_PREP(GENMASK(21, 19), term0);
		v |= FIELD_PREP(PHY_ZQ_MODE_TERM, term1);
	} else {
		con3 |= phy[3] & GENMASK(17, 0);
		con4 |= phy[4] & GENMASK(21, 16);
	}
	/* The reference voltage of byte 0 serves both bytes */
	con3 |= FIELD_PREP(GENMASK(31, 26), FIELD_GET(GENMASK(25, 20), con3));

	wr(bf, PHY(ch) + PHY_DVFSN_CON(set, 0), phy[0]);
	wr(bf, PHY(ch) + PHY_DVFSN_CON(set, 1), phy[1]);
	wr(bf, PHY(ch) + PHY_DVFSN_CON(set, 2), phy[2]);
	wr(bf, PHY(ch) + PHY_DVFSN_CON(set, 3), con3);
	wr(bf, PHY(ch) + PHY_DVFSN_CON(set, 4), con4);
	wr(bf, PHY(ch) + PHY_ZQ_CON0, v);
}

/* Read gate of one channel, from the boot loader's training */
static void phy_gate(struct busfreq *bf, int ch, bool shifted)
{
	u32 offset = 0;
	int byte, d;

	rmw(bf, PHY(ch) + PHY_CAL_CON1, PHY_CAL_PASS_ADJ | PHY_CAL_START_ADJ,
	    FIELD_PREP(PHY_CAL_PASS_ADJ, shifted ? 6 : bf->pass_adj & 0xf) |
	    FIELD_PREP(PHY_CAL_START_ADJ, shifted ? 3 : bf->start_adj & 0x3));
	for (byte = 0; shifted && byte < 2; byte++) {
		d = (bf->dll_lock[ch] >> 1) - bf->gate[ch][byte];
		offset |= ((d & 0x7f) | (d < 0 ? 0x80 : 0)) << (8 * byte);
	}
	wr(bf, PHY(ch) + PHY_OFFSETC_CON1, offset);
}

static void chip_mode(struct busfreq *bf, int mr, u32 val)
{
	wr(bf, SMC_ALL + SMC_MODE_ADDR, 3 << 28 | mr << 20);
	wr(bf, SMC_ALL + SMC_MODE_DATA, val);
	wr(bf, SMC_ALL + SMC_MODE_CTRL, 0x10);
}

/*
 * pwrcal_dmc_set_dvfs(): fill the timing set that is not in use.  Set 1 is
 * for the switching clock, set 0 for the levels.  "now" is the row the
 * running set was filled from.
 */
static int memory_prepare(struct busfreq *bf, int set, int row, int now)
{
	static const u16 smc_reg[T_NUM_SMC] = {
		0x58, 0x5c, 0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x7c,
		0x88, 0x8c, 0x9c, 0xa4, 0xa8, 0xb8, 0xbc, 0xc0, 0xc4,
		SMC_TRN_INTERVAL, 0xe0, 0xe4, 0xcc, 0xd0, 0xd4, 0xd8,
	};
	static const u8 mr[T_COLS - T_MR] = { 1, 2, 3, 11, 12, 14, 22 };
	const u32 *t = timing_row(bf, row), *old = timing_row(bf, now);
	u32 running = SMC_ALL + SMC_TRN_INTERVAL + (set ? 0 : SMC_SET1);
	/* No periodic training on the switching clock */
	u32 trn = set || !t[T_TRN_CTL] ? 0 : BIT(31) | t[T_TRN_CTL];
	u32 trn_old = !set || !old[T_TRN_CTL] ? 0 : BIT(31) | old[T_TRN_CTL];
	bool shifted = false;
	int i, ch, ret;
	u32 v;

	wr(bf, running, 0);
	for (ch = 0; ch < NUM_CH; ch++) {
		ret = readl_poll_timeout_atomic(busfreq_reg(bf, SMC(ch) +
							    SMC_TRN_STATUS),
						v, v == 8 || !v, 1, POLL_US);
		if (ret) {
			/* Nothing has moved yet: let the training go on */
			while (ch--)
				wr(bf, SMC(ch) + SMC_TRN_CTL, trn_old);
			wr(bf, running, old[T_TRN_INTERVAL]);
			dev_err(bf->dev, "memory training busy, status %#x\n",
				v);
			return ret;
		}
		wr(bf, SMC(ch) + SMC_TRN_CTL, trn);
	}

	for (ch = 0; ch < NUM_CH; ch++)
		wr(bf, MISC(ch) + MISC_TIMING_SET, set);
	for (i = 0; i < T_NUM_SMC; i++)
		wr(bf, SMC_ALL + smc_reg[i] + set * SMC_SET1, t[i]);

	v = rd(bf, PHY(0) + PHY_DVFS_CON) & ~PHY_DVFS_MODE;
	wr(bf, PHY_ALL + PHY_DVFS_CON, v | FIELD_PREP(PHY_DVFS_MODE, set + 1));

	for (ch = 0; ch < NUM_CH; ch++) {
		if (!set) {
			/* As in Samsung's code: once set, also for the rest */
			if ((t[T_PHY + 2] & PHY_CON2_GATEADJ) &&
			    (bf->gate[ch][0] || bf->gate[ch][1]))
				shifted = true;
			phy_gate(bf, ch, shifted);
		}
		phy_drive(bf, ch, &t[T_PHY], set);
	}

	/* Mode registers of the set not in use; the PSCDC then swaps them */
	chip_mode(bf, 13, set ? BIT(6) : BIT(7));
	for (i = 0; i < ARRAY_SIZE(mr); i++)
		chip_mode(bf, mr[i], t[T_MR + i]);
	for (ch = 0; ch < NUM_CH; ch++)
		wr(bf, MISC(ch) + MISC_MRS_DATA1, set ? BIT(7) | BIT(6) : 0);
	return 0;
}

/*
 * pscdc_trans(): from here to the end of the wait the memory stands still.
 * If the block does not finish, nothing more may be touched: the state of the
 * memory clock is not known then.
 */
static int memory_switch(struct busfreq *bf, u32 sci_mhz, u32 smc_mhz,
			 u32 bus_mux, u32 pll_mux, u32 aclk_mux, const u32 *p)
{
	u32 div = 0x80010000 | p[P_DIV];
	u32 mux = 0x80000000 | p[P_MUX] << MUX_SHIFT;
	bool mux_first;
	int ch;

	mux_first = (rd(bf, CMU_TOP + DIV_ACLK_CCORE_800) & 0xf) > p[P_DIV];
	for (ch = 0; ch < NUM_CH; ch++)
		wr(bf, CMU_MIF(ch) + PSCDC_CTRL, 1);
	wr(bf, CMU_CCORE + PSCDC_CTRL, 1);
	wr(bf, CMU_TOP + PSCDC_CTRL1, sci_mhz << 16 | smc_mhz);
	wr(bf, CMU_TOP + PSCDC_SMC_FIFO(0), 0x80000000 | bus_mux << MUX_SHIFT);
	wr(bf, CMU_TOP + PSCDC_SMC_FIFO(1), 0x80020000 | pll_mux << MUX_SHIFT);
	wr(bf, CMU_TOP + PSCDC_SMC_FIFO(2), 0x80030000 | BIT(MUX_SHIFT));
	wr(bf, CMU_TOP + PSCDC_SMC_FIFO(3), 0x80040000 | aclk_mux << MUX_SHIFT);
	wr(bf, CMU_TOP + PSCDC_SMC_FIFO(4), 0);
	wr(bf, CMU_TOP + PSCDC_SCI_FIFO(0), mux_first ? mux : div);
	wr(bf, CMU_TOP + PSCDC_SCI_FIFO(1), mux_first ? div : mux);
	wr(bf, CMU_TOP + PSCDC_SCI_FIFO(2), 0x80020000 | BIT(MUX_SHIFT));
	wr(bf, CMU_TOP + PSCDC_SCI_FIFO(3), 0);
	wr(bf, CMU_TOP + PSCDC_CTRL0, PSCDC_CTRL0_START | PSCDC_CTRL0_PAUSE);
	return wait_for(bf, CMU_TOP + PSCDC_CTRL0,
			PSCDC_CTRL0_START | PSCDC_CTRL0_PAUSE, 0, "PSCDC");
}

/* ---- memory level ------------------------------------------------------------ */

static void mif_qch(struct busfreq *bf, u32 val)
{
	int ch;

	for (ch = 0; ch < NUM_CH; ch++)
		wr(bf, CMU_MIF(ch) + MIFN_QCH_LH_AXI_P, val);
}

/* Last part of a change, on the clock of level "to" */
static int mif_finish(struct busfreq *bf, int from, int to)
{
	int ret = members_after(bf, &bf->mif, from, to);

	wr(bf, MISC_ALL + MISC_DIRECT_CMD, 2 << 20);
	mif_qch(bf, 0x003f1001);
	if (level_pll_khz(&bf->mif, to, CLK_MIF_PLL)) {
		ret = ret ?: mif_mux_set(bf, MIF_MUX_BUS_PLL,
					 MIFN_STAT_MUX_BUS_PLL, 0);
		if (!ret)
			rmw(bf, CMU_TOP + EN_SCLK_BUS_PLL_MIF, BIT(0), 0);
	}
	return ret;
}

/* pscdc_switch(): from a level to the switching clock */
static int mif_to_switch(struct busfreq *bf, int from, int sw, u32 sw_khz)
{
	const u32 *p = &bf->pscdc->cell[sw * P_COLS];
	bool pll = level_pll_khz(&bf->mif, from, CLK_MIF_PLL);
	bool fast = sw_khz == MIF_SW_FAST_KHZ;
	int ret = 0;

	rmw(bf, CMU_TOP + TOP0_ROOTCLKEN, BIT(0), 0);
	rmw(bf, CMU_TOP + TOP3_ROOTCLKEN, BIT(2), 0);
	mif_qch(bf, 0x003f0000);
	if (pll) {
		rmw(bf, CMU_TOP + EN_SCLK_BUS_PLL_MIF, 0, BIT(0));
		ret = mif_mux_set(bf, MIF_MUX_BUS_PLL, MIFN_STAT_MUX_BUS_PLL,
				  1);
	}
	wr(bf, MISC_ALL + MISC_DIRECT_CMD, BIT(24) | 2 << 20);
	/* The row after the levels is the one for 936 MHz */
	ret = ret ?: members_before(bf, &bf->mif, from, sw) ?:
	      memory_prepare(bf, 1, fast ? bf->mif.tab->num_levels : sw, from);
	if (ret) {
		/* The memory still runs on the old level: go back to it */
		members_before(bf, &bf->mif, sw, from);
		mif_finish(bf, sw, from);
		return ret;
	}
	ret = memory_switch(bf, p[P_RATE], sw_khz / 2000, fast ? 3 : 0, pll, 1,
			    p);
	if (ret)
		return ret;
	return members_after(bf, &bf->mif, from, sw) ?: mif_pll_off(bf);
}

/* pscdc_trasition(): from the switching clock to a level */
static int mif_from_switch(struct busfreq *bf, int sw, u32 sw_khz, int to)
{
	const u32 *p = &bf->pscdc->cell[to * P_COLS];
	u32 pll = level_pll_khz(&bf->mif, to, CLK_MIF_PLL);
	int row = sw_khz == MIF_SW_FAST_KHZ ? bf->mif.tab->num_levels : sw;
	int ret;

	/*
	 * If one of these fails, the memory stays on the switching clock,
	 * which all voltages from here on are good for.
	 */
	ret = (pll ? mif_pll_set(bf, pll) : 0) ?:
	      bus3_pll_set(bf, level_pll_khz(&bf->mif, to, CLK_BUS3_PLL)) ?:
	      members_before(bf, &bf->mif, sw, to) ?:
	      memory_prepare(bf, 0, to, row) ?:
	      memory_switch(bf, p[P_SCI], p[P_SMC], pll ? 0 : 3, !!pll, !pll,
			    p);
	return ret ?: mif_finish(bf, sw, to);
}

static void irqs_off_done(struct busfreq *bf, ktime_t start)
{
	bf->irqs_off_us = max_t(u32, bf->irqs_off_us,
				ktime_us_delta(ktime_get(), start));
}

static int intr_change(struct busfreq *bf, int to);

/* exynos_devfreq_target() for the memory */
static int mif_change(struct busfreq *bf, int to)
{
	struct busfreq_domain *d = &bf->mif;
	int from = d->lv, sw, ret, err;
	u32 a = d->tab->khz[from], b = d->tab->khz[to];
	int old_uv = d->uv, new_uv = level_uv(bf, d, to), sw_uv;
	bool fast = min(a, b) >= MIF_SW_FAST_MIN_KHZ &&
		    max(a, b) > MIF_SW_FAST_KHZ;
	u32 sw_khz = fast ? MIF_SW_FAST_KHZ : MIF_SW_SLOW_KHZ;
	unsigned long flags;
	ktime_t start;

	ret = level_for(&bf->intr, int_floor_khz[to]);
	if (bf->intr.lv > ret) {
		ret = intr_change(bf, ret);
		if (ret)
			return ret;
	}

	sw = level_for(d, sw_khz);
	if (min(a, b) <= MIF_CMOS_KHZ)
		sw_uv = sleep_uv(bf, d, d->cmos_uv);
	else if (min(a, b) > MIF_FAST_KHZ)
		sw_uv = 0;
	else
		sw_uv = a >= b ? old_uv : new_uv;

	if (bf->volt && sw_uv > old_uv) {
		ret = domain_set_uv(bf, d, sw_uv);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(bf->top_lock, flags);
	start = ktime_get();
	ret = mif_to_switch(bf, from, sw, sw_khz);
	irqs_off_done(bf, start);
	spin_unlock_irqrestore(bf->top_lock, flags);
	if (ret) {
		if (level_now(bf, d) != from)
			bf->stop = "the memory did not reach the switching clock";
		else if (d->uv != old_uv)
			domain_set_uv(bf, d, old_uv);
		return ret;
	}

	/*
	 * If a voltage fails here, go back to the old level, but only when the
	 * buck did not go down in spite of the error.
	 */
	err = 0;
	if (bf->volt) {
		if (a < MIF_VTH_KHZ && b >= MIF_VTH_KHZ)
			err = mif_set_vth(bf, S2MPS16_UP_VTH);
		if (!err && sw_uv && sw_uv < old_uv)
			err = domain_set_uv(bf, d, sw_uv);
		if (!err && sw_uv < new_uv)
			err = domain_set_uv(bf, d, new_uv);
		if (err) {
			to = from;
			b = a;
			if (d->uv < old_uv) {
				bf->stop = "the voltage for the old level is lost";
				return err;
			}
		}
	}

	spin_lock_irqsave(bf->top_lock, flags);
	start = ktime_get();
	ret = mif_from_switch(bf, sw, sw_khz, to);
	irqs_off_done(bf, start);
	spin_unlock_irqrestore(bf->top_lock, flags);
	if (!ret) {
		d->lv = to;
		if (level_now(bf, d) != to)
			ret = -EIO;
	}
	if (ret) {
		bf->stop = "the memory did not leave the switching clock";
		return ret;
	}

	/* Too high a voltage or threshold does no harm */
	if (bf->volt && !err) {
		if (a >= MIF_VTH_KHZ && b < MIF_VTH_KHZ)
			mif_set_vth(bf, S2MPS16_DOWN_VTH);
		if (sw_uv > new_uv)
			domain_set_uv(bf, d, new_uv);
	}
	return err;
}

/* ---- INT level --------------------------------------------------------------- */

static int intr_change(struct busfreq *bf, int to)
{
	struct busfreq_domain *d = &bf->intr;
	int from = d->lv, uv = level_uv(bf, d, to), ret;
	unsigned long flags;
	ktime_t start;

	if (uv > d->uv) {
		ret = domain_set_uv(bf, d, uv);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(bf->top_lock, flags);
	start = ktime_get();
	ret = members_before(bf, d, from, to) ?: members_after(bf, d, from, to);
	if (ret) {
		/* A clock did not follow: put all of them back */
		members_before(bf, d, to, from);
		members_after(bf, d, to, from);
	}
	irqs_off_done(bf, start);
	spin_unlock_irqrestore(bf->top_lock, flags);

	if (!ret) {
		d->lv = to;
		if (level_now(bf, d) != to)
			ret = -EIO;
	}
	if (ret) {
		bf->stop = "the bus did not reach its level";
		return ret;
	}
	if (uv < d->uv)
		domain_set_uv(bf, d, uv);
	return 0;
}

/* ---- rules --------------------------------------------------------------------- */

/* Read the boot loader's training data once, and only when it is needed */
static void train_read(struct busfreq *bf)
{
	void __iomem *p;
	int ch;

	if (bf->train_ok || !bf->train_pa || bf->train_magic ||
	    pfn_valid(PHYS_PFN(bf->train_pa)))
		return;
	p = ioremap(bf->train_pa, TRAIN_SIZE);
	if (!p)
		return;
	bf->train_magic = readl(p + TRAIN_MAGIC);
	bf->train_ok = bf->train_magic == TRAIN_MAGIC_VALUE;
	bf->pass_adj = readb(p + TRAIN_PASS_ADJ);
	bf->start_adj = readb(p + TRAIN_START_ADJ);
	for (ch = 0; ch < NUM_CH; ch++) {
		bf->dll_lock[ch] = readw(p + TRAIN_LOCK + 2 * ch);
		bf->gate[ch][0] = readb(p + TRAIN_GATE + 2 * ch);
		bf->gate[ch][1] = readb(p + TRAIN_GATE + 2 * ch + 1);
	}
	iounmap(p);
}

/* Why no change may be made now, or NULL */
static const char *refusal(struct busfreq *bf)
{
	train_read(bf);
	if (!on)
		return "switched off by the parameter exynos8890_busfreq.on";
	if (bf->stop)
		return bf->stop;
	if (bf->asleep && !bf->low)
		return "on the way to sleep or restart";
	if (!bf->timing)
		return "no memory timing for the key of these memory chips";
	if (!bf->train_ok)
		return "the boot loader's memory training data is not there";
	if (level_now(bf, &bf->mif) != bf->mif.lv || bf->mif.lv < 0)
		return "the MIF clocks match no level, or not the last one";
	if (level_now(bf, &bf->intr) != bf->intr.lv || bf->intr.lv < 0)
		return "the INT clocks match no level, or not the last one";
	return NULL;
}

/* A level that may be used on this unit, all with the voltage found at boot */
static bool level_ok(const struct busfreq_domain *d, int lv)
{
	return d->tab->asv_en[lv] && d->tab->dvfs->level_en[lv] &&
	       d->tab->khz[lv] >= d->min_khz && d->tab->uv[lv] <= d->boot_uv &&
	       (d->tab->khz[lv] > MIF_CMOS_KHZ || d->cmos_uv <= d->boot_uv);
}

static int domain_change(struct busfreq *bf, struct busfreq_domain *d, int lv)
{
	ktime_t start = ktime_get();
	int ret;

	if (lv == d->lv)
		return 0;
	if (!bf->pll_held) {
		ret = clk_bulk_enable(ARRAY_SIZE(bf->pll), bf->pll);
		if (ret)
			return ret;
		bf->pll_held = true;
	}
	ret = d == &bf->mif ? mif_change(bf, lv) : intr_change(bf, lv);
	if (ret) {
		d->fails++;
		dev_err(bf->dev, "%s: change to %u kHz failed (%d)%s%s\n",
			d->name, d->tab->khz[lv], ret,
			bf->stop ? ", no more changes: " : "", bf->stop ?: "");
		return ret;
	}
	d->changes++;
	d->longest_us = max_t(u32, d->longest_us,
			      ktime_us_delta(ktime_get(), start));
	return 0;
}

static int volt_set(struct busfreq *bf, bool volt)
{
	unsigned int vth;
	int ret, uv;

	if (volt == bf->volt)
		return 0;
	if (!bf->vth_known) {
		ret = regmap_read(bf->pmic, S2MPS16_REG_VTH_OFFSET,
				  &bf->boot_vth);
		if (ret)
			return ret;
		bf->vth = bf->boot_vth;
		bf->vth_known = true;
	}
	bf->volt = volt;

	/* The threshold first both ways, as in a change of the level */
	vth = volt && bf->mif.tab->khz[bf->mif.lv] < MIF_VTH_KHZ ?
	      S2MPS16_DOWN_VTH : bf->boot_vth;
	ret = vth == bf->vth ? 0 : mif_set_vth(bf, vth);
	uv = level_uv(bf, &bf->mif, bf->mif.lv);
	if (!ret && uv != bf->mif.uv)
		ret = domain_set_uv(bf, &bf->mif, uv);
	uv = level_uv(bf, &bf->intr, bf->intr.lv);
	if (!ret && uv != bf->intr.uv)
		ret = domain_set_uv(bf, &bf->intr, uv);
	/* Not all at the boot loader's value: a change must still set them */
	if (ret)
		bf->volt = true;
	return ret;
}

static int levels_home(struct busfreq *bf)
{
	return domain_change(bf, &bf->mif, bf->mif.boot_lv) ?:
	       domain_change(bf, &bf->intr, bf->intr.boot_lv);
}

/* Back to the boot loader's levels and voltages */
static int busfreq_home(struct busfreq *bf)
{
	if (!bf->stop && !bf->volt && bf->mif.lv == bf->mif.boot_lv &&
	    bf->intr.lv == bf->intr.boot_lv)
		return 0;
	if (refusal(bf))
		return -EIO;
	return levels_home(bf) ?: volt_set(bf, false);
}

static int refused(struct busfreq *bf)
{
	const char *why = refusal(bf);

	if (!why)
		return 0;
	if (bf->told != why)
		dev_warn(bf->dev, "no change: %s\n", why);
	bf->told = why;
	return -EPERM;
}

/* ---- automatic control ------------------------------------------------------------- */

/*
 * As in Samsung's kernel no load is measured.  Each user of the memory asks
 * for a lowest speed, the highest request wins.
 *
 * Up at once: the display and the power domains wait for it, because a picture
 * or a frame of the camera is lost without it.  The CPUs and the GPU only leave
 * their request, in contexts that must not wait, and a work serves it.
 *
 * Down only when nobody has asked for a level for hold_ms.  A change stops the
 * whole memory for a moment, and frames, videos and the polls of the GPU's
 * governor come every 16 to 42 ms: with 100 ms a load that repeats ten times a
 * second or more is served without a change in between.
 */
static unsigned int hold_ms = 100;
module_param(hold_ms, uint, 0600);
MODULE_PARM_DESC(hold_ms, "Automatic control: time without a request before the speed goes down (default 100)");

enum { ASK_LITTLE, ASK_BIG, ASK_GPU, ASK_DISPLAY, ASK_BLOCKS, ASK_AWAKE };

#define ASK_FASTEST		U32_MAX

/* Protects the requests and follow, want, aim and until */
static DEFINE_SPINLOCK(ask_lock);

/* Lowest speeds in kHz, kept also while nothing acts on them */
static struct busfreq_ask {
	const char *name;
	u32 mif, intr;
} ask[] = {
	/* Until the first change of their speed is seen */
	[ASK_LITTLE]	= { "little cores", ASK_FASTEST },
	[ASK_BIG]	= { "big cores", ASK_FASTEST },
	[ASK_GPU]	= { "GPU" },
	/* The boot loader has left it on */
	[ASK_DISPLAY]	= { "display", 676000, 200000 },
	[ASK_BLOCKS]	= { "codec, camera" },
	/*
	 * Always: 546 MHz is what Samsung's kernel takes for two sound streams,
	 * 255 MHz what it takes for storage, USB and Wi-Fi.
	 */
	[ASK_AWAKE]	= { "awake", 546000, 255000 },
};

/*
 * With the GPU at 650 MHz or more Samsung's kernel keeps the memory at 1539 MHz
 * or less.  Here that holds for the requests of the CPUs and the GPU.
 */
#define GPU_CAP_MHZ		650
#define GPU_CAP_KHZ		1539000

/* Memory for the speeds of the GPU, gpu_dvfs_table_default[] with that limit */
static const struct {
	u16 mhz;
	u32 mif;
} gpu_mif[] = {
	{ 600, 1539000 }, { 419, 1144000 }, { 338, 546000 }, { 0, 421000 },
};

static bool gpu_on;
static unsigned int gpu_mhz;

static struct busfreq *busfreq;	/* set at the end of the probe */

/* The slowest usable level for a request, never faster than at boot */
static int level_up(const struct busfreq_domain *d, u32 khz)
{
	int lv;

	for (lv = d->tab->num_levels - 1; lv > d->boot_lv; lv--)
		if (d->tab->khz[lv] >= khz && level_ok(d, lv))
			break;
	return lv;
}

static void want_set(struct busfreq_domain *d, int lv)
{
	if (lv != d->want)
		d->until[d->want] = jiffies +
				    msecs_to_jiffies(READ_ONCE(hold_ms));
	d->want = lv;
}

/* With ask_lock held */
static void want_update(struct busfreq *bf)
{
	u32 mif = max(ask[ASK_LITTLE].mif, ask[ASK_BIG].mif), intr = 0;
	int i;

	if (gpu_on && gpu_mhz >= GPU_CAP_MHZ)
		mif = min(mif, GPU_CAP_KHZ);
	for (i = ASK_GPU; i < ARRAY_SIZE(ask); i++) {
		mif = max(mif, ask[i].mif);
		intr = max(intr, ask[i].intr);
	}
	want_set(&bf->mif, level_up(&bf->mif, mif));
	want_set(&bf->intr, level_up(&bf->intr, intr));
}

/* Leaves a request, with ask_lock held.  True if the automatic control runs */
static bool __ask_set(int who, u32 mif, u32 intr)
{
	struct busfreq *bf = busfreq;

	ask[who].mif = mif;
	ask[who].intr = intr;
	if (!bf || !bf->follow)
		return false;
	want_update(bf);
	if (bf->mif.want < bf->mif.aim || bf->intr.want < bf->intr.aim)
		mod_delayed_work(system_highpri_wq, &bf->work, 0);
	else if (bf->mif.want > bf->mif.aim || bf->intr.want > bf->intr.aim)
		queue_delayed_work(system_highpri_wq, &bf->work,
				   msecs_to_jiffies(READ_ONCE(hold_ms)));
	return true;
}

/* Never waits */
static bool ask_set(int who, u32 mif, u32 intr)
{
	guard(spinlock_irqsave)(&ask_lock);
	return __ask_set(who, mif, intr);
}

/* The fastest level that was asked for in the last hold_ms */
static int held_level(const struct busfreq_domain *d, unsigned long now,
		      unsigned long *next)
{
	int lv;

	for (lv = d->boot_lv; lv < d->want; lv++) {
		if (time_before(now, d->until[lv])) {
			*next = min(*next, d->until[lv] - now);
			break;
		}
	}
	return lv;
}

/* Adds the time since the last call to the present levels */
static void time_spent(struct busfreq *bf)
{
	ktime_t now = ktime_get();
	s64 ns = ktime_to_ns(ktime_sub(now, bf->since));

	bf->mif.level_ns[bf->mif.lv] += ns;
	bf->intr.level_ns[bf->intr.lv] += ns;
	bf->since = now;
}

static void auto_stop(struct busfreq *bf)
{
	if (!bf->follow)
		return;
	time_spent(bf);
	guard(spinlock_irqsave)(&ask_lock);
	bf->follow = false;
}

/*
 * What is needed now, without a change.  The last step that a second has room
 * for goes to the fastest level, where no request can need another one.
 */
static unsigned long auto_aim(struct busfreq *bf, unsigned long now)
{
	struct busfreq_domain *const mif = &bf->mif, *const intr = &bf->intr;
	unsigned long next = MAX_JIFFY_OFFSET;
	unsigned long room = bf->step[(bf->steps + 1) % MAX_STEPS] + HZ;
	int m, i;

	guard(spinlock_irqsave)(&ask_lock);
	m = held_level(mif, now, &next);
	/* The bus is never slower than the memory needs it */
	i = min(held_level(intr, now, &next),
		level_up(intr, int_floor_khz[m]));
	if (time_before(now, room)) {
		if (m < mif->aim || i < intr->aim) {
			m = mif->boot_lv;
			i = intr->boot_lv;
		} else {
			m = mif->aim;
			i = intr->aim;
		}
		next = room - now;
	}
	mif->aim = m;
	intr->aim = i;
	return next;
}

static void step_count(struct busfreq *bf, unsigned long now)
{
	unsigned int n;

	bf->mif.level_steps[bf->mif.aim] += bf->mif.aim != bf->mif.lv;
	bf->intr.level_steps[bf->intr.aim] += bf->intr.aim != bf->intr.lv;
	bf->step[bf->steps++ % MAX_STEPS] = now;
	for (n = 1; n < min(bf->steps, MAX_STEPS); n++)
		if (!time_before(now, HZ +
				 bf->step[(bf->steps - 1 - n) % MAX_STEPS]))
			break;
	bf->most_steps = max(bf->most_steps, n);
}

/* Goes to the levels that are needed now.  With the lock held */
static void auto_step(struct busfreq *bf)
{
	struct busfreq_domain *const mif = &bf->mif, *const intr = &bf->intr;
	unsigned long now = jiffies, next;

	if (!bf->follow)
		return;
	if (refused(bf)) {
		auto_stop(bf);
		return;
	}

	next = auto_aim(bf, now);
	if (mif->aim != mif->lv || intr->aim != intr->lv) {
		time_spent(bf);
		step_count(bf, now);
		if (domain_change(bf, mif, mif->aim) ||
		    domain_change(bf, intr, intr->aim))
			next = HZ / 10;	/* try again */
	}
	if (next != MAX_JIFFY_OFFSET)
		queue_delayed_work(system_highpri_wq, &bf->work, next);
}

static void auto_work(struct work_struct *work)
{
	struct busfreq *bf = container_of(to_delayed_work(work),
					  struct busfreq, work);

	guard(mutex)(&bf->lock);
	auto_step(bf);
}

/* Samsung's mfc_qos_table.  Blocks are 16 x 16 pixels, counted for a second */
static const struct {
	u32 blocks;		/* up to */
	u32 mif, enc_mif;	/* enc_mif: an encoder is among them */
	u32 intr;
} codec_ask[] = {
	{  489600,  286000,  286000, 127000 },
	{  979200,  676000,  845000, 200000 },
	{ 1468800, 1144000, 1144000, 336000 },
	{ 1958400, 1144000, 1716000, 690000 },
	{ U32_MAX, 1716000, 1716000, 690000 },
};

/*
 * The camera, or a codec whose load is not known: the fastest.  A codec alone:
 * its table.  others_running() names the first that runs, the codec last.
 */
static void blocks_ask(struct busfreq *bf)
{
	const char *who = others_running(bf);
	u32 mif = who ? ASK_FASTEST : 0, intr = mif;
	int i;

	if (who == others_pd[OTHERS_CODEC] && bf->codec_blocks) {
		for (i = 0; bf->codec_blocks > codec_ask[i].blocks; i++)
			;
		mif = bf->codec_encodes ? codec_ask[i].enc_mif : codec_ask[i].mif;
		intr = codec_ask[i].intr;
	}
	ask_set(ASK_BLOCKS, mif, intr);
}

/* Whenever one of the conditions may have become true.  With the lock held */
static void auto_start(struct busfreq *bf)
{
	if (!on || !automatic || bf->follow || refused(bf))
		return;
	/* They were given back for the sleep */
	volt_set(bf, bf->volt_asked && !bf->cold);
	blocks_ask(bf);
	bf->since = ktime_get();
	guard(spinlock_irqsave)(&ask_lock);
	bf->mif.want = bf->mif.lv;
	bf->mif.aim = bf->mif.lv;
	bf->intr.want = bf->intr.lv;
	bf->intr.aim = bf->intr.lv;
	want_update(bf);
	bf->follow = true;
	mod_delayed_work(system_highpri_wq, &bf->work, 0);
}

/* 1 to 4 full layers need 559 MHz, 5 to 8 need 1117 and a bus of 279 */
static const struct {
	u32 mif, intr;
} display_ask[] = { { 0, 0 }, { 676000, 200000 }, { 1144000, 336000 } };

/* Both are called by one thread at a time */
void exynos8890_busfreq_display_need(unsigned int layers)
{
	int i = min(DIV_ROUND_UP(layers, 4), 2);
	struct busfreq *bf;
	ktime_t start;

	if (display_ask[i].mif <= ask[ASK_DISPLAY].mif)
		return;
	start = ktime_get();
	if (!ask_set(ASK_DISPLAY, display_ask[i].mif, display_ask[i].intr))
		return;
	bf = busfreq;
	guard(mutex)(&bf->lock);
	auto_step(bf);
	bf->display_us = max(bf->display_us, ktime_us_delta(ktime_get(), start));
}

void exynos8890_busfreq_display_now(unsigned int layers)
{
	int i = min(DIV_ROUND_UP(layers, 4), 2);

	if (display_ask[i].mif != ask[ASK_DISPLAY].mif)
		ask_set(ASK_DISPLAY, display_ask[i].mif, display_ask[i].intr);
}

static void gpu_ask(void)
{
	int i;

	for (i = 0; gpu_mhz < gpu_mif[i].mhz; i++)
		;
	__ask_set(ASK_GPU, gpu_on ? gpu_mif[i].mif : 0, 0);
}

void exynos8890_busfreq_gpu_clock(unsigned int mhz)
{
	guard(spinlock_irqsave)(&ask_lock);
	gpu_mhz = mhz;
	gpu_ask();
}

void exynos8890_busfreq_gpu_power(bool on)
{
	guard(spinlock_irqsave)(&ask_lock);
	gpu_on = on;
	gpu_ask();
}

void exynos8890_busfreq_codec(unsigned int blocks, bool encodes)
{
	/* With the store at the end of the probe */
	struct busfreq *bf = smp_load_acquire(&busfreq);

	if (!bf)
		return;
	guard(mutex)(&bf->lock);
	bf->codec_blocks = blocks;
	bf->codec_encodes = encodes;
	if (bf->follow) {
		blocks_ask(bf);
		auto_step(bf);
	}
}
EXPORT_SYMBOL_GPL(exynos8890_busfreq_codec);

/* In the thread of the governor */
static int busfreq_cpu(struct notifier_block *nb, unsigned long event, void *v)
{
	const struct cpufreq_freqs *f = v;
	/* cpu0 to cpu3 are the little ones */
	bool big = f->policy->cpu > 3;
	const struct ect8890_minlock *t;
	u32 khz = f->new, mif = ASK_FASTEST;
	int i;

	/* The higher request comes before the higher speed */
	if (event == CPUFREQ_PRECHANGE)
		khz = max(khz, f->old);
	t = ect8890_find_minlock(exynos8890_ect(),
				 big ? "dvfs_big" : "dvfs_little");
	for (i = 0; t && i < t->num_levels && t->level[i].main_khz >= khz; i++)
		mif = t->level[i].sub_khz;
	ask_set(big ? ASK_BIG : ASK_LITTLE, mif, 0);
	return NOTIFY_OK;
}

/* ---- debugfs --------------------------------------------------------------------- */

static int level_set(void *data, u64 khz)
{
	struct busfreq_domain *d = data;
	struct busfreq *bf = d->bf;
	int lv, ret;

	guard(mutex)(&bf->lock);
	ret = refused(bf);
	if (ret)
		return ret;
	if (bf->follow)
		return -EBUSY;
	for (lv = 0; lv < d->tab->num_levels; lv++)
		if (d->tab->khz[lv] == khz)
			break;
	if (lv == d->tab->num_levels || !level_ok(d, lv)) {
		dev_warn(bf->dev, "%s: %llu kHz is not a level for this unit\n",
			 d->name, khz);
		return -EINVAL;
	}
	if (d == &bf->intr && khz < int_floor_khz[bf->mif.lv]) {
		dev_warn(bf->dev, "INT: the memory at %u kHz needs %u kHz\n",
			 bf->mif.tab->khz[bf->mif.lv],
			 int_floor_khz[bf->mif.lv]);
		return -EINVAL;
	}
	return domain_change(bf, d, lv);
}

static int level_get(void *data, u64 *khz)
{
	struct busfreq_domain *d = data;
	int lv;

	guard(mutex)(&d->bf->lock);
	lv = level_now(d->bf, d);
	*khz = lv < 0 ? 0 : d->tab->khz[lv];
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(level_fops, level_get, level_set, "%llu\n");

static int volt_write(void *data, u64 val)
{
	struct busfreq *bf = data;
	int ret;

	if (val > 1)
		return -EINVAL;
	guard(mutex)(&bf->lock);
	ret = refused(bf);
	if (ret)
		return ret;
	bf->volt_asked = val;
	return volt_set(bf, val && !bf->cold);
}

static int volt_read(void *data, u64 *val)
{
	*val = ((struct busfreq *)data)->volt;
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(volt_fops, volt_read, volt_write, "%llu\n");

static void domain_show(struct seq_file *s, struct busfreq *bf,
			struct busfreq_domain *d)
{
	int lv = level_now(bf, d);

	seq_printf(s, "%s: level %d, %u kHz, %d uV (table %u uV); at boot level %d, %d uV\n",
		   d->name, lv, lv < 0 ? 0 : d->tab->khz[lv],
		   regulator_get_voltage(d->vdd), lv < 0 ? 0 : d->tab->uv[lv],
		   d->boot_lv, d->boot_uv);
	seq_printf(s, "  %u changes, %u failed, longest %u us\n", d->changes,
		   d->fails, d->longest_us);
}

/*
 * One line that says whether all is as a change needs it.  At the boot
 * loader's level the voltage must be the table's; at another level the boot
 * loader's voltage is right as well.
 */
static void check_show(struct seq_file *s, struct busfreq *bf)
{
	struct busfreq_domain *const all[] = { &bf->mif, &bf->intr };
	bool good = true;
	int i;

	seq_puts(s, "check:");
	for (i = 0; i < ARRAY_SIZE(all); i++) {
		struct busfreq_domain *d = all[i];
		int lv = level_now(bf, d), uv = regulator_get_voltage(d->vdd);

		if (lv < 0) {
			seq_printf(s, " %s clocks match no level;", d->name);
			good = false;
		} else if (uv != d->tab->uv[lv] &&
			   (lv == d->boot_lv || uv != d->boot_uv)) {
			seq_printf(s, " %s level %d has %d uV, not %u;",
				   d->name, lv, uv, d->tab->uv[lv]);
			good = false;
		}
	}
	if (!bf->timing) {
		seq_puts(s, " no timing for these memory chips;");
		good = false;
	}
	if (!bf->train_ok) {
		seq_printf(s, " training magic %#x;", bf->train_magic);
		good = false;
	}
	if (pscdc_busy(bf)) {
		seq_puts(s, " PSCDC busy;");
		good = false;
	}
	if (bf->stop) {
		seq_printf(s, " %s;", bf->stop);
		good = false;
	}
	seq_puts(s, good ? " OK\n" : "\n");
}

static int state_show(struct seq_file *s, void *unused)
{
	static const struct {
		const char *name;
		u16 reg;
	} top[] = {
		{ "MIF_CLK_CTRL0", MIF_CLK_CTRL(0) },
		{ "MIF_CLK_CTRL1", MIF_CLK_CTRL(1) },
		{ "MIF_CLK_CTRL2", MIF_CLK_CTRL(2) },
		{ "MIF_CLK_CTRL3", MIF_CLK_CTRL(3) },
		{ "MIF_CLK_CTRL4", MIF_CLK_CTRL(4) },
		{ "BUS3_PLL_CON0", BUS3_PLL + 0x100 },
		{ "MUX_BUS3_PLL", MUX_BUS3_PLL },
		{ "MUX_ACLK_CCORE_800", MUX_ACLK_CCORE_800 },
		{ "DIV_ACLK_CCORE_800", DIV_ACLK_CCORE_800 },
		{ "ENABLE_SCLK_BUS_PLL_MIF", EN_SCLK_BUS_PLL_MIF },
		{ "PSCDC_CTRL0", PSCDC_CTRL0 },
		{ "PSCDC_CTRL1", PSCDC_CTRL1 },
	};
	struct busfreq *bf = s->private;
	unsigned int vth;
	const char *why;
	int i, ret;

	guard(mutex)(&bf->lock);
	why = refusal(bf);
	seq_printf(s, "changes: %s\n", why ?: "possible");
	domain_show(s, bf, &bf->mif);
	domain_show(s, bf, &bf->intr);
	seq_printf(s, "interrupts off for at most %u us\n", bf->irqs_off_us);
	why = others_running(bf);
	seq_printf(s, "volt %d%s; clocks left to other drivers, one is on: %s\n",
		   bf->volt, bf->cold ? " (cold)" : "", why ?: "none");
	seq_printf(s, "memory chips %#llx: timing %s, extra voltage %s\n",
		   bf->key, bf->timing ? "found" : "missing",
		   ect8890_find_timing(exynos8890_ect(),
				       (bf->key & ~0xffULL) | 3) ?
		   "found" : "missing");
	seq_printf(s, "training data at %#x: magic %#x, adjust %u %u\n",
		   bf->train_pa, bf->train_magic, bf->pass_adj, bf->start_adj);
	for (i = 0; i < NUM_CH; i++)
		seq_printf(s, "  channel %d: lock %u, gate %d %d\n", i,
			   bf->dll_lock[i], bf->gate[i][0], bf->gate[i][1]);
	for (i = 0; i < ARRAY_SIZE(top); i++)
		seq_printf(s, "%s (%#x) = 0x%08x\n", top[i].name,
			   CMU_TOP + top[i].reg, rd(bf, CMU_TOP + top[i].reg));
	ret = regmap_read(bf->pmic, S2MPS16_REG_VTH_OFFSET, &vth);
	if (ret)
		seq_printf(s, "S2MPS16 0xff cannot be read (%d)\n", ret);
	else
		seq_printf(s, "S2MPS16 0xff = 0x%02x\n", vth);
	check_show(s, bf);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(state);

static void table_show(struct seq_file *s, struct busfreq *bf,
		       struct busfreq_domain *d)
{
	const struct ect8890_dvfs_domain *dvfs = d->tab->dvfs;
	int i, lv;

	seq_printf(s, "%s, ASV group %u:\n", d->name, d->tab->group);
	for (lv = 0; lv < d->tab->num_levels; lv++)
		seq_printf(s, "  L%-2d %7u kHz %7u uV%s\n", lv,
			   d->tab->khz[lv], d->tab->uv[lv],
			   level_ok(d, lv) ? "" : " not used");
	for (i = 0; i < dvfs->num_clocks; i++) {
		seq_printf(s, "  %-42s", dvfs->clock[i]);
		if (d->m[i].type == CLK_OTHERS)
			seq_puts(s, " left alone");
		else
			seq_printf(s, " now %u:", member_now(bf, &d->m[i]));
		for (lv = 0; lv < d->tab->num_levels; lv++)
			seq_printf(s, " %u", member_value(d, lv, i));
		seq_putc(s, '\n');
	}
}

static int tables_show(struct seq_file *s, void *unused)
{
	struct busfreq *bf = s->private;

	guard(mutex)(&bf->lock);
	table_show(s, bf, &bf->mif);
	table_show(s, bf, &bf->intr);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tables);

static void ask_show(struct seq_file *s, u32 khz)
{
	if (khz == ASK_FASTEST)
		seq_puts(s, " fastest");
	else
		seq_printf(s, " %7u", khz);
}

static int auto_show(struct seq_file *s, void *unused)
{
	struct busfreq *bf = s->private;
	struct busfreq_domain *const all[] = { &bf->mif, &bf->intr };
	struct busfreq_ask now[ARRAY_SIZE(ask)];
	unsigned int mhz;
	bool power;
	int i, lv;

	guard(mutex)(&bf->lock);
	if (bf->follow)
		time_spent(bf);
	scoped_guard(spinlock_irqsave, &ask_lock) {
		memcpy(now, ask, sizeof(now));
		mhz = gpu_mhz;
		power = gpu_on;
	}
	seq_printf(s, "%s, hold %u ms\n", bf->follow ? "running" : "not running",
		   READ_ONCE(hold_ms));
	seq_puts(s, "requests, kHz      MIF     INT\n");
	for (i = 0; i < ARRAY_SIZE(now); i++) {
		seq_printf(s, "%-14s", now[i].name);
		ask_show(s, now[i].mif);
		ask_show(s, now[i].intr);
		seq_putc(s, '\n');
	}
	seq_printf(s, "GPU %u MHz, %s\n", mhz, power ? "on" : "off");
	seq_printf(s, "codec %u blocks a second%s\n", bf->codec_blocks,
		   bf->codec_encodes ? ", encodes" : "");
	for (i = 0; i < ARRAY_SIZE(all); i++) {
		struct busfreq_domain *d = all[i];

		seq_printf(s, "%s now %u kHz\n", d->name,
			   d->lv < 0 ? 0 : d->tab->khz[d->lv]);
		for (lv = 0; lv < d->tab->num_levels; lv++)
			if (d->level_ns[lv])
				seq_printf(s, "  %7u kHz %10llu ms, %u times\n",
					   d->tab->khz[lv],
					   div_u64(d->level_ns[lv],
						   NSEC_PER_MSEC),
					   d->level_steps[lv]);
	}
	seq_printf(s, "%u steps, at most %u in a second (limit %u)\n",
		   bf->steps, bf->most_steps, MAX_STEPS);
	seq_printf(s, "longest wait of the display %lld us\n",
		   bf->display_us);
	seq_printf(s, "%u sleeps at the levels for sleep\n", bf->lows);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(auto);

/* ---- the parameters "on" and "automatic" -------------------------------------------- */

/*
 * On a cold chip Samsung's kernel adds 25 mV to every level.  Here all levels
 * get the boot loader's voltage then, which is never less than that, except
 * at the levels that have the boot loader's voltage anyway.
 */
void exynos8890_busfreq_cold(bool cold)
{
	/* With the store at the end of the probe */
	struct busfreq *bf = smp_load_acquire(&busfreq);
	bool volt;

	if (!bf)
		return;
	guard(mutex)(&bf->lock);
	bf->cold = cold;
	volt = bf->volt_asked && !cold;
	if (volt != bf->volt && !refusal(bf))
		volt_set(bf, volt);
}

/* Off again only when the boot loader's levels and voltages are back */
static int on_set(const char *val, const struct kernel_param *kp)
{
	struct busfreq *bf = busfreq;
	bool new;
	int ret;

	ret = kstrtobool(val, &new);
	if (ret)
		return ret;
	if (!bf) {
		on = new;
		return 0;
	}
	guard(mutex)(&bf->lock);
	if (on && !new) {
		bf->volt_asked = false;
		auto_stop(bf);
		ret = busfreq_home(bf);
		if (ret) {
			auto_start(bf);
			return ret;
		}
	}
	on = new;
	auto_start(bf);
	return 0;
}

static const struct kernel_param_ops on_ops = {
	.set = on_set,
	.get = param_get_bool,
};
module_param_cb(on, &on_ops, &on, 0600);
MODULE_PARM_DESC(on, "Allow changes of the memory and bus speed, through debugfs or automatically (default off: nothing is written)");

/* Off again only when the boot loader's levels are back */
static int auto_set(const char *val, const struct kernel_param *kp)
{
	struct busfreq *bf = busfreq;
	bool new;
	int ret;

	ret = kstrtobool(val, &new);
	if (ret)
		return ret;
	if (!bf) {
		automatic = new;
		return 0;
	}
	guard(mutex)(&bf->lock);
	if (bf->follow && !new) {
		auto_stop(bf);
		ret = refused(bf) ?: levels_home(bf);
		if (ret) {
			auto_start(bf);
			return ret;
		}
	}
	automatic = new;
	auto_start(bf);
	return 0;
}

static const struct kernel_param_ops auto_ops = {
	.set = auto_set,
	.get = param_get_bool,
};
/* Not "auto": that is a macro of the kernel */
module_param_cb(automatic, &auto_ops, &automatic, 0600);
MODULE_PARM_DESC(automatic, "While on is Y: set the speeds by what CPUs, GPU, display, codec and camera need (default off)");

module_param(sleep_low, bool, 0600);
MODULE_PARM_DESC(sleep_low, "While automatic control runs: sleep at 421 / 255 MHz, not at the speeds found at boot (default off)");

/* ---- sleep, restart, probe --------------------------------------------------------- */

static int busfreq_pm(struct notifier_block *nb, unsigned long event, void *v)
{
	struct busfreq *bf = container_of(nb, struct busfreq, pm_nb);
	int ret = 0;

	guard(mutex)(&bf->lock);
	if (event == PM_SUSPEND_PREPARE || event == PM_HIBERNATION_PREPARE) {
		bf->go_low = sleep_low && bf->follow;
		/* The automatic control brings the voltages back */
		bf->volt_asked &= bf->follow;
		auto_stop(bf);
		ret = busfreq_home(bf);
		bf->asleep = !ret;
		if (ret)
			auto_start(bf);
	} else if (event == PM_POST_SUSPEND || event == PM_POST_HIBERNATION) {
		bf->asleep = false;
		auto_start(bf);
	}
	return notifier_from_errno(ret);
}

static int sleep_end(struct busfreq *bf)
{
	int ret = busfreq_home(bf);

	bf->low = false;
	return ret;
}

/*
 * The last phase in which the PMIC can be reached.  User space is frozen, and
 * storage, Wi-Fi and display have stopped.
 */
static int busfreq_suspend_late(struct device *dev)
{
	struct busfreq *bf = dev_get_drvdata(dev);

	guard(mutex)(&bf->lock);
	/* Somebody may send the phone to sleep with the picture on */
	if (!bf->go_low || ask[ASK_DISPLAY].mif)
		return 0;
	bf->low = true;
	if (refused(bf) || volt_set(bf, bf->volt_asked && !bf->cold) ||
	    domain_change(bf, &bf->mif, level_up(&bf->mif, SLEEP_MIF_KHZ)) ||
	    domain_change(bf, &bf->intr, level_up(&bf->intr, SLEEP_INT_KHZ)))
		return sleep_end(bf);
	bf->lows++;
	return 0;
}

/* Before anybody can ask for more, also when something else ends the sleep */
static int busfreq_resume_early(struct device *dev)
{
	struct busfreq *bf = dev_get_drvdata(dev);

	guard(mutex)(&bf->lock);
	return bf->low ? sleep_end(bf) : 0;
}

/* Not for hibernation */
static const struct dev_pm_ops busfreq_pm_ops = {
	.suspend_late = busfreq_suspend_late,
	.resume_early = busfreq_resume_early,
};

static int busfreq_reboot(struct notifier_block *nb, unsigned long event,
			  void *v)
{
	struct busfreq *bf = container_of(nb, struct busfreq, reboot_nb);

	guard(mutex)(&bf->lock);
	auto_stop(bf);
	busfreq_home(bf);
	bf->asleep = true;
	return NOTIFY_DONE;
}

/* Find the registers of one clock of the ECT by its name */
static int member_init(struct busfreq_member *m, const char *name)
{
	const char *n;
	int i, ch;

	if (!strcmp(name, "MIF_PLL") || !strcmp(name, "BUS3_PLL")) {
		m->type = name[0] == 'M' ? CLK_MIF_PLL : CLK_BUS3_PLL;
		m->reg = CMU_TOP + (name[0] == 'M' ? MIF_PLL_CON0 :
				    BUS3_PLL + 0x100);
		return 0;
	}
	if (!strcmp(name, "MFC_PLL_DVFS"))
		return 0;	/* CLK_OTHERS */

	n = strchr(name, '_');
	if (!n || (strncmp(n, "_MUX_", 5) && strncmp(n, "_DIV_", 5)))
		return -EINVAL;
	m->type = n[1] == 'M' ? CLK_MUX : CLK_DIV;
	n += 5;
	if (sscanf(name, "MIF%d_", &ch) == 1 && ch >= 0 && ch < NUM_CH) {
		for (i = 0; i < ARRAY_SIZE(mif_clk); i++) {
			if (strcmp(n, mif_clk[i].name))
				continue;
			m->reg = CMU_MIF(ch) + (m->type == CLK_MUX ?
						mif_clk[i].mux : mif_clk[i].div);
			m->stat = m->reg + 0x400;
			m->mask = m->type == CLK_MUX ? 3 :
				  BIT(mif_clk[i].div_width) - 1;
			return 0;
		}
	} else if (!strncmp(name, "TOP_", 4)) {
		for (i = 0; i < ARRAY_SIZE(top_clk); i++) {
			if (strcmp(n, top_clk[i].name))
				continue;
			m->gate = CMU_TOP + top_clk[i].mux;
			m->reg = m->type == CLK_MUX ? m->gate :
				 CMU_TOP + top_clk[i].div;
			m->stat = m->reg + 0x300;
			m->mask = m->type == CLK_MUX ?
				  BIT(top_clk[i].width) - 1 : 0xf;
			return 0;
		}
		for (i = 0; i < ARRAY_SIZE(others_clk); i++) {
			if (!str_has_prefix(n, others_clk[i]))
				continue;
			m->type = CLK_OTHERS;
			return 0;
		}
	}
	return -EINVAL;
}

static int domain_init(struct busfreq *bf, struct busfreq_domain *d)
{
	const struct ect8890_dvfs_domain *dvfs = d->tab->dvfs;
	int i, lv, ret;

	d->m = devm_kcalloc(bf->dev, dvfs->num_clocks, sizeof(*d->m),
			    GFP_KERNEL);
	if (!d->m)
		return -ENOMEM;
	for (i = 0; i < dvfs->num_clocks; i++) {
		ret = member_init(&d->m[i], dvfs->clock[i]);
		if (ret)
			return dev_err_probe(bf->dev, ret,
					     "%s: unknown clock %s\n", d->name,
					     dvfs->clock[i]);
		for (lv = 0; lv < dvfs->num_levels; lv++) {
			u32 v = member_value(d, lv, i);

			if (d->m[i].type == CLK_MIF_PLL ?
			    v && !pll_rate(bf->mif_pll, v) :
			    d->m[i].type == CLK_BUS3_PLL ?
			    !pll_rate(bf->bus3_pll, v) :
			    d->m[i].type != CLK_OTHERS && v > d->m[i].mask)
				return dev_err_probe(bf->dev, -EINVAL,
						     "%s: value of %s\n",
						     d->name, dvfs->clock[i]);
		}
	}
	d->boot_uv = regulator_get_voltage(d->vdd);
	if (d->boot_uv <= 0)
		return d->boot_uv ?: -EINVAL;
	d->uv = d->boot_uv;
	d->lv = -1;
	d->lv = level_now(bf, d);
	d->boot_lv = d->lv;
	return 0;
}

/*
 * A block of others_pd gets power: first give it the voltage its clocks may
 * need.  A level change that is under way is finished before.  An error here
 * keeps the block off.  When it goes off, the voltage waits for the next
 * change.
 */
static int guard_notify(struct notifier_block *nb, unsigned long event, void *v)
{
	struct busfreq_guard *g = container_of(nb, struct busfreq_guard, nb);
	struct busfreq *bf = g->bf;
	int i = g - bf->guard, ret = 0, uv;

	if (event != GENPD_NOTIFY_PRE_ON && event != GENPD_NOTIFY_OFF)
		return NOTIFY_DONE;

	guard(mutex)(&bf->lock);
	if (event == GENPD_NOTIFY_PRE_ON && bf->intr.uv < bf->intr.boot_uv)
		ret = domain_set_uv(bf, &bf->intr, bf->intr.boot_uv);
	/* Off also comes when switching it on has failed */
	if (event == GENPD_NOTIFY_PRE_ON && !ret)
		bf->others_on |= BIT(i);
	else
		bf->others_on &= ~BIT(i);
	/* Their speed, too, before they get power */
	if (bf->follow) {
		blocks_ask(bf);
		auto_step(bf);
	}
	/*
	 * With a load of the codec that is known the bus may be slow already.
	 * Then no change of the level follows that takes the voltage back.
	 */
	if (bf->follow && event == GENPD_NOTIFY_OFF && bf->codec_blocks) {
		uv = level_uv(bf, &bf->intr, bf->intr.lv);
		if (uv != bf->intr.uv)
			domain_set_uv(bf, &bf->intr, uv);
	}
	return notifier_from_errno(ret);
}

static void guard_remove(void *pd)
{
	dev_pm_genpd_remove_notifier(pd);
}

/*
 * Follow the power domains of others_pd.  Attached like this, none of them is
 * switched on, now or later.
 */
static int guard_init(struct busfreq *bf)
{
	static const struct dev_pm_domain_attach_data data = {
		.pd_names = others_pd,
		.num_pd_names = ARRAY_SIZE(others_pd),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct dev_pm_domain_list *list;
	int i, ret;

	ret = devm_pm_domain_attach_list(bf->dev, &data, &list);
	if (ret != ARRAY_SIZE(others_pd))
		return dev_err_probe(bf->dev, ret < 0 ? ret : -ENODEV,
				     "power domains\n");
	for (i = 0; i < ARRAY_SIZE(others_pd); i++) {
		bf->guard[i].bf = bf;
		bf->guard[i].nb.notifier_call = guard_notify;
		ret = dev_pm_genpd_add_notifier(list->pd_devs[i],
						&bf->guard[i].nb);
		ret = ret ?: devm_add_action_or_reset(bf->dev, guard_remove,
						      list->pd_devs[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int busfreq_probe(struct platform_device *pdev)
{
	const struct asv8890_fuse *fuse = exynos8890_asv_fuse();
	const struct ect8890 *ect = exynos8890_ect();
	struct device *dev = &pdev->dev;
	struct busfreq *bf;
	struct dentry *dir;
	const char *why;
	u32 ver;
	int i, ret;

	bf = devm_kzalloc(dev, sizeof(*bf), GFP_KERNEL);
	if (!bf)
		return -ENOMEM;
	bf->dev = dev;
	platform_set_drvdata(pdev, bf);
	bf->boot_vth = -1;
	bf->mif.bf = bf;
	bf->mif.name = "MIF";
	bf->mif.min_khz = MIF_MIN_KHZ;
	bf->intr.bf = bf;
	bf->intr.name = "INT";
	bf->intr.min_khz = INT_MIN_KHZ;
	mutex_init(&bf->lock);
	INIT_DELAYED_WORK(&bf->work, auto_work);

	bf->mif.vdd = devm_regulator_get(dev, "vdd-mif");
	if (IS_ERR(bf->mif.vdd))
		return dev_err_probe(dev, PTR_ERR(bf->mif.vdd), "vdd-mif\n");
	bf->pmic = regulator_get_regmap(bf->mif.vdd);
	if (IS_ERR(bf->pmic))
		return dev_err_probe(dev, PTR_ERR(bf->pmic), "no PMIC\n");
	bf->intr.vdd = devm_regulator_get(dev, "vdd-int");
	if (IS_ERR(bf->intr.vdd))
		return dev_err_probe(dev, PTR_ERR(bf->intr.vdd), "vdd-int\n");
	/* This writes nothing: these clocks have no prepare step */
	for (i = 0; i < ARRAY_SIZE(pll_clk); i++) {
		bf->pll[i].clk = devm_clk_get_prepared(dev, pll_clk[i]);
		if (IS_ERR(bf->pll[i].clk))
			return dev_err_probe(dev, PTR_ERR(bf->pll[i].clk),
					     "%s\n", pll_clk[i]);
	}
	bf->top_lock = exynos8890_cmu_top_lock();
	bf->intr.tab = exynos8890_ect_domain("dvfs_int");
	if (!bf->top_lock || !ect || !fuse || !bf->intr.tab ||
	    asv8890_table_version(ect, fuse, &ver))
		return dev_err_probe(dev, -ENODEV,
				     "no tables from the boot loader\n");
	for (i = 0; i < NUM_BLOCKS; i++) {
		bf->base[i] = devm_ioremap(dev, busfreq_block(i), SZ_64K);
		if (!bf->base[i])
			return -ENOMEM;
	}

	bf->key = (u64)rd(bf, PMU + PMU_DREX_CAL2) << 32 |
		  rd(bf, PMU + PMU_DREX_CAL3);
	bf->train_pa = rd(bf, PMU + PMU_DREX_CAL1);
	ret = asv8890_mif_table(ect, fuse, ver, bf->key, &bf->mif_tab);
	if (ret)
		return dev_err_probe(dev, ret, "no voltages for the memory\n");
	bf->mif.tab = &bf->mif_tab;
	bf->mif.cmos_uv = bf->mif_tab.uv[level_for(&bf->mif, MIF_SW_SLOW_KHZ)] +
			  MIF_CMOS_EXTRA_UV;
	bf->mif_pll = ect8890_find_pll(ect, "MIF_PLL");
	bf->bus3_pll = ect8890_find_pll(ect, "BUS3_PLL");
	bf->pscdc = ect8890_find_gen(ect, "PSCDC");
	if (!bf->mif_pll || !bf->bus3_pll || !bf->pscdc ||
	    bf->pscdc->num_cols != P_COLS ||
	    bf->pscdc->num_rows < bf->mif_tab.num_levels ||
	    bf->mif_tab.num_levels > ARRAY_SIZE(int_floor_khz))
		return dev_err_probe(dev, -EINVAL,
				     "the memory tables are incomplete\n");
	/* One row for each level and one for 936 MHz */
	bf->timing = bf->key ? ect8890_find_timing(ect, bf->key | 1) : NULL;
	if (bf->timing && (bf->timing->num_params != T_COLS ||
			   bf->timing->num_levels <= bf->mif_tab.num_levels))
		bf->timing = NULL;

	ret = domain_init(bf, &bf->mif) ?: domain_init(bf, &bf->intr) ?:
	      guard_init(bf);
	if (ret)
		return ret;

	bf->pm_nb.notifier_call = busfreq_pm;
	ret = register_pm_notifier(&bf->pm_nb);
	if (ret)
		return ret;
	bf->reboot_nb.notifier_call = busfreq_reboot;
	ret = devm_register_reboot_notifier(dev, &bf->reboot_nb);
	if (ret) {
		unregister_pm_notifier(&bf->pm_nb);
		return ret;
	}

	dir = debugfs_create_dir("exynos8890-busfreq", NULL);
	debugfs_create_file("state", 0400, dir, bf, &state_fops);
	debugfs_create_file("tables", 0400, dir, bf, &tables_fops);
	debugfs_create_file("auto", 0400, dir, bf, &auto_fops);
	debugfs_create_file_unsafe("mif_level", 0600, dir, &bf->mif,
				   &level_fops);
	debugfs_create_file_unsafe("int_level", 0600, dir, &bf->intr,
				   &level_fops);
	debugfs_create_file_unsafe("volt", 0600, dir, bf, &volt_fops);
	/* From here on the other drivers find it */
	smp_store_release(&busfreq, bf);
	/* If this fails, the requests of the CPUs stay at the fastest level */
	bf->cpu_nb.notifier_call = busfreq_cpu;
	cpufreq_register_notifier(&bf->cpu_nb, CPUFREQ_TRANSITION_NOTIFIER);
	scoped_guard(mutex, &bf->lock)
		auto_start(bf);

	why = !on ? "off" : !bf->timing ? "memory chips not in the table" :
	      bf->mif.lv < 0 || bf->intr.lv < 0 ? "clocks match no level" :
	      "changes through debugfs";
	dev_info(dev, "MIF %u kHz at %d uV, INT %u kHz at %d uV, memory chips %#llx: %s\n",
		 bf->mif.lv < 0 ? 0 : bf->mif.tab->khz[bf->mif.lv],
		 bf->mif.uv, bf->intr.lv < 0 ? 0 :
		 bf->intr.tab->khz[bf->intr.lv], bf->intr.uv, bf->key, why);
	return 0;
}

static const struct of_device_id busfreq_of_match[] = {
	{ .compatible = "samsung,exynos8890-busfreq" },
	{ }
};

static struct platform_driver busfreq_driver = {
	.probe = busfreq_probe,
	.driver = {
		.name = "exynos8890-busfreq",
		.of_match_table = busfreq_of_match,
		.pm = pm_sleep_ptr(&busfreq_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(busfreq_driver);
