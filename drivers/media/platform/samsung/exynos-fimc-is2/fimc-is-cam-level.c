// SPDX-License-Identifier: GPL-2.0
/*
 * HERO2: the camera clock level of this kernel (not Samsung's code).
 *
 * CMU_TOP makes seven clocks for the CAM0 block (a mux and a divider each:
 * TREX_528, CSIS0_414, CSIS1_168, CSIS2_234, 3AA0_414, 3AA1_414,
 * CSIS3_132), the "dvfs_cam" domain of the boot loader's ECT. Their voltage
 * is vdd_dispcam (S2MPS16 BUCK5), the rail the display shares. The boot
 * loader leaves them at the fastest ECT level, for which this unit needs
 * more than the rail has (712.5 mV against the display's 687.5 mV). This
 * kernel sets no voltage (user decision 2026-12-08): only the ECT levels
 * whose voltage for this unit is not above what the rail has are used.
 *
 * - The levels, their clock settings and this unit's voltage for each come
 *   from the ECT at run time (exynos8890_ect_domain()). The limit is
 *   687.5 mV, or what the rail reads if that is less. "The cap" below is
 *   the fastest level within the limit.
 * - debugfs "lower" (fimc_is_cam_level_lower()) moves the clocks to the
 *   cap if any of them is faster than the cap, and changes nothing
 *   otherwise.
 * - The camera's own frequency requests (Samsung's per-scenario CAM
 *   levels, fimc_is_cam_level_request()) get the slowest level within the
 *   limit that is at least as fast as asked for, the cap if none is (one
 *   log line for each such request), the slowest level within the limit
 *   when the camera lets go. Moving from one such level to another may
 *   make a clock faster, never faster than the cap allows.
 * - The order is Samsung's transition() (pwrcal-dfs.c; dvfs_cam has no
 *   switching PLL): dividers that grow first, then the muxes, then the
 *   dividers that shrink. In between, no clock is faster than it is
 *   before or after the move.
 *   Everything goes through the clock framework (clk_set_parent(),
 *   clk_set_rate() on the dividers); no register is written here.
 * - ISP_PLL: Samsung's kernel sets it to 425.75 MHz whenever dvfs_cam is
 *   enabled (dfscam_en_list in S5E8890-dfs.c), so every ECT level is
 *   specified with it at that rate. The rate the boot loader leaves
 *   (409.5 MHz) is kept; a faster one refuses the level.
 * - The INT-domain camera clocks of CMU_TOP stay where the boot loader
 *   left them (the fastest INT level); the level is refused if vdd_int is
 *   below what the fastest INT level of the ECT needs for this unit.
 *
 * The rails are only read. Nothing here goes back to the boot loader's
 * level: that would need the voltage this kernel does not set.
 */
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos8890-ect.h>
#include <linux/string.h>

#include "fimc-is-cam-level.h"

#define CAM_LEVEL_DOMAIN	"dvfs_cam"
#define CAM_LEVEL_INT_DOMAIN	"dvfs_int"
/* vdd_dispcam as the boot loader leaves it (the display's 400 MHz level) */
#define CAM_LEVEL_LIMIT_UV	687500
/* ISP_PLL whenever Samsung's kernel has dvfs_cam enabled */
#define CAM_LEVEL_ISP_PLL_HZ	425750000UL
/* 4-bit dividers in CMU_TOP */
#define CAM_LEVEL_MAX_RATIO	16

struct cam_level_clk {
	const char *ect_name;
	struct clk *clk;
	struct clk_hw *hw;
	bool mux;
	int pair;		/* the other half: mux <-> divider, -1: none */
	/* the plan for the chosen level */
	u32 val;		/* ECT value: parent index, or ratio - 1 */
	int cur;		/* now: parent index, or ratio */
	unsigned long rate_now;
	unsigned long rate_new;
};

struct cam_level {
	struct mutex lock;
	bool ready;
	const struct exynos8890_domain_table *t;
	unsigned int n;
	struct cam_level_clk c[ECT8890_MAX_CLOCKS];
	struct clk *isp_pll;
	struct clk_bulk_data hold[2];
	u32 last_capped;	/* last request above the cap that was logged */
};

/* what a plan aims at: the cap, the slowest level, or a frequency */
#define CAM_LEVEL_CAP		U32_MAX
#define CAM_LEVEL_SLOWEST	0

static struct cam_level cam_level = {
	.lock = __MUTEX_INITIALIZER(cam_level.lock),
	/* one clock of CMU_CAM0, one of CMU_CAM1 */
	.hold = { { .id = "gate_csis0" }, { .id = "gate_mcuctl_isp" } },
};

/* The clocks, by the ECT's names in lower case ("top_mux_aclk_cam0_...") */
static int cam_level_get_clocks(struct device *dev, struct cam_level *cl)
{
	const struct exynos8890_domain_table *t;
	char name[ECT8890_NAME_LEN], other[ECT8890_NAME_LEN];
	unsigned int i, j;
	char *p;
	int ret;

	t = exynos8890_ect_domain(CAM_LEVEL_DOMAIN);
	if (!t) {
		dev_err(dev, "cam level: no %s table from the ECT\n",
			CAM_LEVEL_DOMAIN);
		return -ENODEV;
	}
	if (!t->dvfs->num_clocks || t->dvfs->num_clocks > ECT8890_MAX_CLOCKS)
		return -EINVAL;

	for (i = 0; i < t->dvfs->num_clocks; i++) {
		struct cam_level_clk *c = &cl->c[i];

		c->ect_name = t->dvfs->clock[i];
		strscpy(name, c->ect_name, sizeof(name));
		for (p = name; *p; p++)
			*p = tolower(*p);
		if (strstr(name, "_mux_")) {
			c->mux = true;
		} else if (!strstr(name, "_div_")) {
			dev_err(dev, "cam level: %s is neither a mux nor a divider\n",
				c->ect_name);
			return -EINVAL;
		}
		c->clk = devm_clk_get(dev, name);
		if (IS_ERR(c->clk)) {
			dev_err(dev, "cam level: no clock \"%s\" in the device tree (%ld)\n",
				name, PTR_ERR(c->clk));
			return PTR_ERR(c->clk);
		}
		c->hw = __clk_get_hw(c->clk);
		c->pair = -1;
	}
	cl->n = t->dvfs->num_clocks;

	/* TOP_MUX_X <-> TOP_DIV_X */
	for (i = 0; i < cl->n; i++) {
		if (!cl->c[i].mux)
			continue;
		strscpy(other, cl->c[i].ect_name, sizeof(other));
		p = strstr(other, "_MUX_");
		if (!p)
			continue;
		memcpy(p, "_DIV_", 5);
		for (j = 0; j < cl->n; j++)
			if (!cl->c[j].mux && !strcmp(cl->c[j].ect_name, other)) {
				cl->c[i].pair = j;
				cl->c[j].pair = i;
			}
	}

	cl->isp_pll = devm_clk_get(dev, "isp_pll");
	if (IS_ERR(cl->isp_pll)) {
		dev_err(dev, "cam level: no clock \"isp_pll\" in the device tree (%ld)\n",
			PTR_ERR(cl->isp_pll));
		return PTR_ERR(cl->isp_pll);
	}

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cl->hold), cl->hold);
	if (ret)
		return ret;

	cl->t = t;
	cl->ready = true;
	return 0;
}

static int cam_level_read_rail(struct device *dev, const char *id, int *uv)
{
	struct regulator *r;

	r = regulator_get_optional(dev, id);
	if (IS_ERR(r))
		return PTR_ERR(r);
	*uv = regulator_get_voltage(r);
	regulator_put(r);

	return *uv < 0 ? *uv : 0;
}

/* A level enabled in both the DVFS and the ASV table, within the limit */
static bool cam_level_usable(const struct exynos8890_domain_table *t, int lv,
			     u32 limit_uv)
{
	return t->asv_en[lv] && t->dvfs->level_en[lv] && t->uv[lv] <= limit_uv;
}

/* Fastest usable level, -1: none */
static int cam_level_fastest(const struct exynos8890_domain_table *t,
			     u32 limit_uv)
{
	int lv, best = -1;

	for (lv = 0; lv < t->num_levels; lv++) {
		if (!cam_level_usable(t, lv, limit_uv))
			continue;
		if (best < 0 || t->khz[lv] > t->khz[best])
			best = lv;
	}
	return best;
}

/*
 * Slowest usable level at least as fast as want_khz (CAM_LEVEL_SLOWEST:
 * the slowest usable level), -1: none
 */
static int cam_level_at_least(const struct exynos8890_domain_table *t,
			      u32 limit_uv, u32 want_khz)
{
	int lv, best = -1;

	for (lv = 0; lv < t->num_levels; lv++) {
		if (!cam_level_usable(t, lv, limit_uv) || t->khz[lv] < want_khz)
			continue;
		if (best < 0 || t->khz[lv] < t->khz[best])
			best = lv;
	}
	return best;
}

struct cam_level_state {
	int disp_uv;		/* vdd_dispcam as read */
	int int_uv;		/* vdd_int as read */
	u32 int_need_uv;	/* fastest INT level of the ECT, this unit */
	u32 limit_uv;
	u32 want_khz;		/* what the plan aims at, see CAM_LEVEL_* */
	int cap;		/* fastest usable level, -1: none */
	int level;		/* chosen dvfs_cam level, -1: none */
	bool capped;		/* want_khz is above the cap */
	unsigned long isp_pll_hz;
	int raise;		/* clocks the level would make faster */
	int above;		/* clocks now faster than the level */
	int change;		/* clocks that change */
	const char *refused;	/* why the level must not be used, or NULL */
};

/*
 * The rails, the level for them and what it means for every clock now.
 * want_khz: CAM_LEVEL_CAP, CAM_LEVEL_SLOWEST or a frequency in kHz.
 * Called with the lock held. Returns 0, or an error if the plan cannot be
 * made at all; st->refused says why a plan must not be applied.
 */
static int cam_level_plan(struct device *dev, struct cam_level *cl,
			  struct cam_level_state *st, u32 want_khz)
{
	const struct exynos8890_domain_table *ti;
	unsigned int i;
	int ret, lv;

	memset(st, 0, sizeof(*st));
	st->want_khz = want_khz;
	st->cap = -1;
	st->level = -1;

	if (!cl->ready) {
		ret = cam_level_get_clocks(dev, cl);
		if (ret)
			return ret;
	}

	ret = cam_level_read_rail(dev, "vdd_dispcam", &st->disp_uv);
	if (ret) {
		st->refused = "vdd_dispcam cannot be read";
		return 0;
	}
	ret = cam_level_read_rail(dev, "vdd_int", &st->int_uv);
	if (ret) {
		st->refused = "vdd_int cannot be read";
		return 0;
	}

	ti = exynos8890_ect_domain(CAM_LEVEL_INT_DOMAIN);
	lv = ti ? cam_level_fastest(ti, U32_MAX) : -1;
	if (lv < 0) {
		st->refused = "no dvfs_int table from the ECT";
		return 0;
	}
	st->int_need_uv = ti->uv[lv];

	st->limit_uv = min_t(u32, CAM_LEVEL_LIMIT_UV, st->disp_uv);
	st->cap = cam_level_fastest(cl->t, st->limit_uv);
	if (want_khz == CAM_LEVEL_CAP) {
		st->level = st->cap;
	} else {
		st->level = cam_level_at_least(cl->t, st->limit_uv, want_khz);
		if (st->level < 0 && st->cap >= 0) {
			st->level = st->cap;
			st->capped = true;
		}
	}
	st->isp_pll_hz = clk_get_rate(cl->isp_pll);

	if ((u32)st->int_uv < st->int_need_uv)
		st->refused = "vdd_int is below the fastest INT level";
	else if (st->level < 0)
		st->refused = "no dvfs_cam level fits the rail";
	else if (st->isp_pll_hz > CAM_LEVEL_ISP_PLL_HZ)
		st->refused = "ISP_PLL is faster than 425.75 MHz";
	if (st->level < 0)
		return 0;

	/* Muxes first: a divider's new rate depends on its mux */
	for (i = 0; i < cl->n; i++) {
		struct cam_level_clk *c = &cl->c[i];
		struct clk_hw *p;

		c->val = cl->t->dvfs->value[st->level * cl->n + i];
		if (!c->mux)
			continue;
		c->cur = clk_hw_get_parent_index(c->hw);
		p = clk_hw_get_parent_by_index(c->hw, c->val);
		if (c->cur < 0 || !p) {
			dev_err(dev, "cam level: %s: parent %d now, no parent %u\n",
				c->ect_name, c->cur, c->val);
			return -EINVAL;
		}
		c->rate_now = clk_hw_get_rate(c->hw);
		c->rate_new = clk_hw_get_rate(p);
	}

	for (i = 0; i < cl->n; i++) {
		struct cam_level_clk *c = &cl->c[i];
		struct clk_hw *ph;
		unsigned long prate, prate_new;
		int r;

		if (c->mux)
			continue;
		ph = clk_hw_get_parent(c->hw);
		if (!ph)
			return -EINVAL;
		prate = clk_hw_get_rate(ph);
		c->rate_now = clk_hw_get_rate(c->hw);
		c->cur = -1;
		for (r = 1; r <= CAM_LEVEL_MAX_RATIO; r++)
			if (DIV_ROUND_UP_ULL(prate, r) == c->rate_now) {
				c->cur = r;
				break;
			}
		if (c->cur < 0 || c->val >= CAM_LEVEL_MAX_RATIO) {
			dev_err(dev, "cam level: %s: ratio now unknown (%lu of %lu Hz) or new ratio %u\n",
				c->ect_name, c->rate_now, prate, c->val + 1);
			return -EINVAL;
		}

		prate_new = prate;
		if (c->pair >= 0) {
			struct cam_level_clk *m = &cl->c[c->pair];

			/* the divider hangs on the mux, through its gate */
			if (ph != m->hw && clk_hw_get_parent(ph) != m->hw) {
				dev_err(dev, "cam level: %s does not hang on %s\n",
					c->ect_name, m->ect_name);
				return -EINVAL;
			}
			prate_new = m->rate_new;
		}
		c->rate_new = DIV_ROUND_UP_ULL(prate_new, c->val + 1);
	}

	/*
	 * What leaves CMU_TOP for the block is the divider (or an unpaired
	 * mux). A mux in front of a divider is inside CMU_TOP, which runs at
	 * the INT level the boot loader set.
	 */
	for (i = 0; i < cl->n; i++) {
		struct cam_level_clk *c = &cl->c[i];

		if (c->mux ? c->val != c->cur : c->val + 1 != c->cur)
			st->change++;
		if (c->mux && c->pair >= 0)
			continue;
		if (c->rate_new > c->rate_now)
			st->raise++;
		if (c->rate_now > c->rate_new)
			st->above++;
	}

	return 0;
}

static void cam_level_print(struct device *dev, struct cam_level *cl,
			    struct cam_level_state *st, struct seq_file *s)
{
	const struct exynos8890_domain_table *t = cl->t;
	unsigned int i;
	int lv;

#define CL_OUT(fmt, ...)						\
	do {								\
		if (s)							\
			seq_printf(s, fmt "\n", ##__VA_ARGS__);		\
		else							\
			dev_info(dev, "cam level: " fmt "\n", ##__VA_ARGS__); \
	} while (0)

	CL_OUT("ECT %s: table version %u, group %u (%s fuses), margin up to %u uV",
	       t->name, t->table_ver, t->group, t->fuse_name, t->margin_uv_max);
	if (s)
		for (lv = 0; lv < t->num_levels; lv++)
			CL_OUT("  L%d %u kHz %u uV%s%s%s", lv, t->khz[lv],
			       t->uv[lv], t->asv_en[lv] ? "" : " (off in ASV)",
			       t->dvfs->level_en[lv] ? "" : " (off in DVFS)",
			       lv == st->level ? " <- chosen" : "");
	CL_OUT("vdd_dispcam %d uV, limit %u uV; vdd_int %d uV, fastest INT level needs %u uV",
	       st->disp_uv, st->limit_uv, st->int_uv, st->int_need_uv);
	CL_OUT("ISP_PLL %lu Hz (kept; refused above %lu Hz)", st->isp_pll_hz,
	       CAM_LEVEL_ISP_PLL_HZ);
	if (st->level < 0) {
		CL_OUT("no level: %s", st->refused ?: "-");
		return;
	}
	if (st->want_khz == CAM_LEVEL_CAP)
		CL_OUT("level L%d (the fastest the rail allows): %u kHz, %u uV for this unit",
		       st->level, t->khz[st->level], t->uv[st->level]);
	else
		CL_OUT("level L%d for %u kHz%s: %u kHz, %u uV for this unit",
		       st->level, st->want_khz,
		       st->capped ? " (capped)" : "", t->khz[st->level],
		       t->uv[st->level]);
	for (i = 0; i < cl->n; i++) {
		struct cam_level_clk *c = &cl->c[i];

		if (c->mux)
			CL_OUT("  %-28s parent %d -> %u (%s), %lu -> %lu Hz",
			       c->ect_name, c->cur, c->val,
			       clk_hw_get_name(clk_hw_get_parent_by_index(c->hw,
									  c->val)),
			       c->rate_now, c->rate_new);
		else
			CL_OUT("  %-28s ratio %d -> %u, %lu -> %lu Hz%s",
			       c->ect_name, c->cur, c->val + 1, c->rate_now,
			       c->rate_new,
			       c->rate_new > c->rate_now ? " FASTER" : "");
	}
	CL_OUT("%d clocks change, %d would get faster, %d are faster now: %s",
	       st->change, st->raise, st->above,
	       st->refused ? st->refused :
	       !st->change ? "at this level" :
	       st->want_khz == CAM_LEVEL_CAP && !st->above ?
	       "nothing is faster than this level: lower leaves the clocks" :
	       "may be applied");
#undef CL_OUT
}

int fimc_is_cam_level_show(struct device *dev, struct seq_file *s)
{
	struct cam_level *cl = &cam_level;
	struct cam_level_state st;
	int ret;

	mutex_lock(&cl->lock);
	ret = cam_level_plan(dev, cl, &st, CAM_LEVEL_CAP);
	if (!ret)
		cam_level_print(dev, cl, &st, s);
	else
		seq_printf(s, "no plan (%d)\n", ret);
	mutex_unlock(&cl->lock);

	return 0;
}

static int cam_level_set_div(struct device *dev, struct cam_level_clk *c)
{
	unsigned long prate = clk_hw_get_rate(clk_hw_get_parent(c->hw));
	unsigned long want = DIV_ROUND_UP_ULL(prate, c->val + 1);
	unsigned long got;
	int ret;

	dev_info(dev, "cam level: %s: ratio %u next (%lu Hz)\n", c->ect_name,
		 c->val + 1, want);
	ret = clk_set_rate(c->clk, want);
	/* Samsung polls the divider's status here; the clock driver does not */
	udelay(10);
	got = clk_get_rate(c->clk);
	if (!ret && got != want)
		ret = -EIO;
	if (ret)
		dev_err(dev, "cam level: %s: %d, %lu Hz\n", c->ect_name, ret,
			got);
	return ret;
}

static int cam_level_set_mux(struct device *dev, struct cam_level_clk *c)
{
	struct clk_hw *p = clk_hw_get_parent_by_index(c->hw, c->val);
	struct clk *pc;
	int ret;

	dev_info(dev, "cam level: %s: parent %u (%s) next\n", c->ect_name,
		 c->val, clk_hw_get_name(p));
	pc = clk_hw_get_clk(p, "cam-level");
	if (IS_ERR(pc))
		return PTR_ERR(pc);
	ret = clk_set_parent(c->clk, pc);
	clk_put(pc);
	/* Samsung polls the mux's status here; the clock driver does not */
	udelay(10);
	if (!ret && clk_hw_get_parent_index(c->hw) != c->val)
		ret = -EIO;
	if (ret)
		dev_err(dev, "cam level: %s: %d\n", c->ect_name, ret);
	return ret;
}

/*
 * Move the clocks to the planned level, which is within the limit.
 * Samsung's transition() order (pwrcal-dfs.c): dividers that grow
 * (TRANS_HIGH), muxes, dividers that shrink (TRANS_LOW). For each
 * mux/divider pair the rate in between is at most what it is before or
 * after the move, so nothing runs faster than one of two usable levels.
 * Called with the lock held.
 */
static int cam_level_apply(struct device *dev, struct cam_level *cl,
			   struct cam_level_state *st, const char *why)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < cl->n && !ret; i++)
		if (!cl->c[i].mux && cl->c[i].val + 1 > cl->c[i].cur)
			ret = cam_level_set_div(dev, &cl->c[i]);
	for (i = 0; i < cl->n && !ret; i++)
		if (cl->c[i].mux && cl->c[i].val != cl->c[i].cur)
			ret = cam_level_set_mux(dev, &cl->c[i]);
	for (i = 0; i < cl->n && !ret; i++)
		if (!cl->c[i].mux && cl->c[i].val + 1 < cl->c[i].cur)
			ret = cam_level_set_div(dev, &cl->c[i]);
	if (ret) {
		dev_err(dev, "cam level: stopped half way (%d): every clock is at most as fast as before or after\n",
			ret);
		return ret;
	}

	for (i = 0; i < cl->n; i++) {
		struct cam_level_clk *c = &cl->c[i];

		if (clk_get_rate(c->clk) != c->rate_new) {
			dev_err(dev, "cam level: %s at %lu Hz, not %lu Hz\n",
				c->ect_name, clk_get_rate(c->clk), c->rate_new);
			ret = -EIO;
		}
	}
	if (!ret)
		dev_info(dev, "cam level: %sL%d (%u kHz, %u uV) applied, %d clocks changed\n",
			 why, st->level, cl->t->khz[st->level],
			 cl->t->uv[st->level], st->change);
	return ret;
}

/*
 * debugfs: if any dvfs_cam clock is faster than the fastest ECT level the
 * rail allows, move them all to that level. Returns 0 when no clock is
 * faster than that level (also if none was), -EPERM if the level may not
 * be applied.
 */
int fimc_is_cam_level_lower(struct device *dev)
{
	struct cam_level *cl = &cam_level;
	struct cam_level_state st;
	int ret;

	mutex_lock(&cl->lock);
	ret = cam_level_plan(dev, cl, &st, CAM_LEVEL_CAP);
	if (ret)
		goto out;
	cam_level_print(dev, cl, &st, NULL);
	if (st.refused) {
		ret = -EPERM;
		goto out;
	}
	if (st.change && st.above)
		ret = cam_level_apply(dev, cl, &st, "");
out:
	mutex_unlock(&cl->lock);
	return ret;
}

/*
 * The camera's own requests (Samsung's per-scenario CAM levels, kHz): the
 * slowest level within the limit that is at least that fast, the fastest
 * one within the limit if none is (logged once per such request value).
 * khz 0: the camera lets go, the slowest level within the limit.
 * Returns 0 when the clocks are at that level, -EPERM if no level may be
 * used (the camera must not start then), another error if a clock could
 * not be set.
 */
int fimc_is_cam_level_request(struct device *dev, u32 khz)
{
	struct cam_level *cl = &cam_level;
	struct cam_level_state st;
	char why[48];
	bool held = false;
	int ret;

	mutex_lock(&cl->lock);
	if (!cl->ready) {
		ret = cam_level_get_clocks(dev, cl);
		if (ret)
			goto out;
	}

	/*
	 * Every clock that changes in CMU_TOP makes the clock core work out
	 * the rates of its children in CAM0 and CAM1, each with a power-up
	 * and power-down of the domain. Keep the two domains on meanwhile:
	 * one of each instead of 15 to 18.
	 */
	held = !clk_bulk_prepare(ARRAY_SIZE(cl->hold), cl->hold);
	ret = cam_level_plan(dev, cl, &st, khz);	/* 0: CAM_LEVEL_SLOWEST */
	if (ret)
		goto out;
	if (st.refused || st.level < 0) {
		cam_level_print(dev, cl, &st, NULL);
		dev_err(dev, "cam level: request %u kHz refused: %s\n", khz,
			st.refused ?: "no level");
		ret = -EPERM;
		goto out;
	}
	if (!st.capped) {
		cl->last_capped = 0;
	} else if (cl->last_capped != khz) {
		dev_info(dev, "cam level: request %u kHz is above what the rail allows: L%d, %u kHz\n",
			 khz, st.level, cl->t->khz[st.level]);
		cl->last_capped = khz;
	}
	if (!st.change)
		goto out;

	if (khz)
		snprintf(why, sizeof(why), "request %u kHz: ", khz);
	else
		snprintf(why, sizeof(why), "released: ");
	ret = cam_level_apply(dev, cl, &st, why);
out:
	if (held)
		clk_bulk_unprepare(ARRAY_SIZE(cl->hold), cl->hold);
	mutex_unlock(&cl->lock);
	return ret;
}

/*
 * Before the camera is started: is no dvfs_cam clock faster than the level
 * the rail allows, with the rails and ISP_PLL as checked above? Returns 0
 * if so, -EPERM if not (lower first), another error if it cannot be told.
 */
int fimc_is_cam_level_check(struct device *dev)
{
	struct cam_level *cl = &cam_level;
	struct cam_level_state st;
	int ret;

	mutex_lock(&cl->lock);
	ret = cam_level_plan(dev, cl, &st, CAM_LEVEL_CAP);
	if (!ret && (st.refused || st.above)) {
		cam_level_print(dev, cl, &st, NULL);
		ret = -EPERM;
	}
	mutex_unlock(&cl->lock);

	return ret;
}
