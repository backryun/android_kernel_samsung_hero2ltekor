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
#define G3D8890_NR_DIVS		4

/* Whether a level can be used, and if not, why */
enum g3d8890_use {
	G3D8890_BASE,		/* the voltages as found are enough */
	G3D8890_UPPER,		/* needs a higher vdd_g3d: while unlocked */
	G3D8890_NO_ENTRY,	/* missing or switched off in the tables */
	G3D8890_OVER_LIMIT,	/* needs more than G3D8890_MAX_UV */
	G3D8890_NO_MEM,		/* needs a higher vdd_extra */
	G3D8890_NO_DIV,		/* needs other clock dividers */
	G3D8890_NO_PLL,		/* the PLL has no setting for it */
};

struct g3d8890_level {
	unsigned int mhz;	/* Samsung's name for the level */
	unsigned long hz;	/* the GPU clock, straight from G3D_PLL */
	int uv;			/* vdd_g3d this chip needs */
	int mem_uv;		/* vdd_extra (GPU memories) it needs */
	enum g3d8890_use use;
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
	struct clk *park;
	struct clk *park_div;
	struct clk *pll;
	struct clk *sysreg;
	void __iomem *cmu_g3d;
	void __iomem *cmu_top;
	void __iomem *ema;
	struct regulator *vdd;
	struct regulator *vmem;

	struct g3d8890_found found;
	struct g3d8890_level level[G3D8890_NR_LEVELS];	/* slowest first */
	const struct g3d8890_level *boot;
	const struct g3d8890_level *cur;
	int uv;			/* vdd_g3d now */

	bool hold;		/* stay at the boot loader's level */
	bool unlocked;		/* vdd_g3d may be raised */
	bool uv_failed;		/* a voltage write failed: no more of them */
	bool clk_failed;	/* a clock step failed: hands off */
};

void g3d8890_choose(struct g3d8890_level *level,
		    const struct exynos8890_domain_table *g3d,
		    const struct exynos8890_domain_table *mem,
		    const struct g3d8890_found *found);
int g3d8890_describe(const struct g3d8890 *g, char *buf, size_t size);
int g3d8890_setup(struct g3d8890 *g, const struct exynos8890_domain_table *g3d,
		  const struct exynos8890_domain_table *mem, u32 ema);
const struct g3d8890_level *g3d8890_set_rate(struct g3d8890 *g,
					     unsigned long hz);

#endif
