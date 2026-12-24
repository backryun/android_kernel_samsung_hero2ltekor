/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Exynos 8890: clock and voltage levels of the GPU.
 */
#ifndef _EXYNOS8890_G3D_H_
#define _EXYNOS8890_G3D_H_

#include <linux/types.h>

struct clk;
struct device;
struct regulator;
struct exynos8890_domain_table;

#define G3D8890_NR_LEVELS	6
#define G3D8890_NR_DIVS		3

/* Whether a level can be used (the first three), and if not, why */
enum g3d8890_use {
	G3D8890_BASE,		/* the voltages as found are enough */
	G3D8890_UPPER,		/* needs a higher vdd_g3d */
	G3D8890_UPPER_MEM,	/* needs a higher vdd_extra as well */
	G3D8890_NO_ENTRY,	/* missing or switched off in the tables */
	G3D8890_OVER_LIMIT,	/* needs more vdd_g3d than allowed */
	G3D8890_NO_MEM,		/* needs more vdd_extra than allowed */
	G3D8890_NO_DIV,		/* needs other clock dividers */
	G3D8890_NO_PLL,		/* the PLL has no setting for it */
};

struct g3d8890_level {
	unsigned int mhz;	/* Samsung's name for the level */
	unsigned long hz;	/* the GPU clock, straight from G3D_PLL */
	int uv;			/* vdd_g3d this chip needs */
	int mem_uv;		/* vdd_extra (GPU memories) it needs */
	u32 hpm;		/* field of the HPM divider */
	enum g3d8890_use use;
};

/* What root has to permit, each on its own */
enum g3d8890_permit {
	G3D8890_PERMIT_VDD,	/* raise vdd_g3d */
	G3D8890_PERMIT_VMEM,	/* raise vdd_extra */
	G3D8890_NR_PERMITS,
};

struct g3d8890_rail {
	struct regulator *reg;
	const char *name;
	int max;		/* never asked for more */
	int uv;			/* now */
};

/* What the boot loader left */
struct g3d8890_found {
	int uv;			/* vdd_g3d */
	int mem_uv;		/* vdd_extra */
	u32 div[G3D8890_NR_DIVS];
};

struct g3d8890 {
	struct device *dev;
	struct clk *mux;	/* what the GPU runs from: pll_user or park */
	struct clk *pll_user;
	struct clk *osc;
	struct clk *park;
	struct clk *park_div;
	struct clk *pll;
	struct clk *hpm_div;
	struct clk *sysreg;
	void __iomem *cmu_g3d;
	void __iomem *cmu_top;
	void __iomem *ema;
	struct g3d8890_rail vdd;	/* vdd_g3d */
	struct g3d8890_rail vmem;	/* vdd_extra */

	struct g3d8890_found found;
	struct g3d8890_level level[G3D8890_NR_LEVELS];	/* slowest first */
	const struct g3d8890_level *boot;
	const struct g3d8890_level *cur;

	bool hold;		/* stay at the boot loader's level */
	bool cold;		/* every level needs more vdd_g3d */
	bool permit[G3D8890_NR_PERMITS];
	bool uv_failed;		/* a voltage write failed: no more of them */
	bool clk_failed;	/* a clock step failed: hands off */
	bool asleep;		/* on the oscillator, G3D_PLL off */
};

static inline bool g3d8890_usable(const struct g3d8890_level *l)
{
	return l->use <= G3D8890_UPPER_MEM;
}

void g3d8890_choose(struct g3d8890_level *level,
		    const struct exynos8890_domain_table *g3d,
		    const struct exynos8890_domain_table *mem,
		    const struct g3d8890_found *found);
bool g3d8890_allowed(const struct g3d8890 *g, const struct g3d8890_level *l);
int g3d8890_describe(const struct g3d8890 *g, char *buf, size_t size);
int g3d8890_setup(struct g3d8890 *g, const struct exynos8890_domain_table *g3d,
		  const struct exynos8890_domain_table *mem, u32 ema);
const struct g3d8890_level *g3d8890_set_rate(struct g3d8890 *g,
					     unsigned long hz);
int g3d8890_sleep(struct g3d8890 *g);
int g3d8890_wake(struct g3d8890 *g);

#endif
