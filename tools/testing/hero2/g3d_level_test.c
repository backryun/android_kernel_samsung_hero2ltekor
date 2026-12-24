// SPDX-License-Identifier: GPL-2.0
/*
 * Host test of drivers/gpu/arm/midgard/platform/exynos8890/exynos8890_g3d.c
 *
 * Runs the real level choice and the real clock and voltage steps against a
 * small model of the hardware: the G3D clocks, their status registers and the
 * two rails. The model writes down what is done to it, in order.
 *
 * Tables: ECT 005r of the firmware G935KKKU3EVG2, ASV table 8, group 10, as
 * the SM-G935K has it. Rails: as its boot loader leaves them.
 */

#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos8890-ect.h>

#include "../../../drivers/gpu/arm/midgard/platform/exynos8890/exynos8890_g3d.h"

#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))

#define NR_TABLE	10
#define NR_CLOCKS	5
#define EMA		5

struct clk {
	const char *name;
	struct clk *parent;
	unsigned long hz;
	int on;
};

struct regulator {
	int uv;
	int max_asked;
	unsigned int writes;
};

static struct {
	struct clk pll, pll_user, park, park_div, mux, hpm_div, sysreg;
	struct regulator vdd, vmem;
	u32 cmu_g3d[0x800 / 4];
	u32 cmu_top[0x800 / 4];
	u32 ema;
	/* Faults */
	struct regulator *uv_bad;	/* this rail fails: */
	int uv_error;		/* writes return this */
	int uv_stuck;		/* or succeed and leave this voltage */
	bool pll_no_lock;
	bool mux_stuck;
	bool watch;		/* check the rails after every write */
	bool was_cold;		/* the chip has been cold at some time */
	int margin;		/* what vdd_g3d needs on top */
	char log[512];
} hw;

static struct exynos8890_domain_table g3d_table, mem_table;
static struct ect8890_dvfs_domain g3d_dvfs;
static struct g3d8890 g;
static int failures;

#define CHECK(cond, ...)						\
	do {								\
		if (!(cond)) {						\
			failures++;					\
			printf("FAIL %s:%d: ", __func__, __LINE__);	\
			printf(__VA_ARGS__);				\
			printf("\n");					\
		}							\
	} while (0)

static void hw_log(const char *fmt, ...)
{
	size_t n = strlen(hw.log);
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(hw.log + n, sizeof(hw.log) - n, fmt, ap);
	va_end(ap);
}

static void hw_mux_status(void)
{
	hw.cmu_g3d[0x60c / 4] = hw.mux.parent == &hw.park ? BIT(13) : BIT(12);
}

/*
 * What has to hold after every single write: both rails cover the clock the
 * GPU has at that moment, the memories stay above the logic by what Samsung's
 * steps have at most and at least, and the divided clock is not over Samsung's
 * 650 MHz / 3. On a chip that is cold before and after a request vdd_g3d also
 * covers the margin all the time (hw.margin).
 */
static void hw_check(void)
{
	unsigned long hz = clk_get_rate(&hw.mux);
	unsigned int hpm = hw.cmu_g3d[0x408 / 4] + 1;
	int distance = hw.vmem.uv - hw.vdd.uv;
	int i;

	if (!hw.watch)
		return;
	for (i = NR_TABLE - 1; i > 0; i--)
		if (g3d_dvfs.value[i * NR_CLOCKS] >= hz / 1000)
			break;
	CHECK(hw.vdd.uv >= (int)g3d_table.uv[i] + hw.margin &&
	      hw.vmem.uv >= (int)mem_table.uv[i],
	      "%lu Hz with %d and %d uV after \"%s\"", hz, hw.vdd.uv,
	      hw.vmem.uv, hw.log);
	CHECK(distance >= 93750 - 25000 * hw.was_cold && distance <= 200000,
	      "%d uV apart after \"%s\"", distance, hw.log);
	CHECK(hz / hpm <= 216666667, "divided clock %lu Hz after \"%s\"",
	      hz / hpm, hw.log);
}

int clk_prepare_enable(struct clk *clk)
{
	clk->on++;
	return 0;
}

void clk_disable_unprepare(struct clk *clk)
{
	clk->on--;
}

int clk_set_parent(struct clk *clk, struct clk *parent)
{
	/* The mux needs both of its inputs running to switch */
	if (clk != &hw.mux || !hw.park.on || !hw.pll.on)
		return -EINVAL;
	clk->parent = parent;
	if (!hw.mux_stuck)
		hw_mux_status();
	hw_log("mux %s;", parent->name);
	hw_check();
	return 0;
}

unsigned long clk_get_rate(struct clk *clk)
{
	if (clk == &hw.mux)
		clk = clk->parent;
	if (clk == &hw.pll_user)
		clk = &hw.pll;
	if (clk == &hw.park)
		clk = &hw.park_div;
	return clk->hz;
}

long clk_round_rate(struct clk *clk, unsigned long hz)
{
	static const unsigned long rates[] = {
		260000000, 338000000, 419250000, 455000000, 546000000,
		572000000, 600166666, 650000000,
	};
	long best = -EINVAL;
	unsigned int i;

	(void)clk;
	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rates[i] <= hz)
			best = rates[i];
	return best;
}

int clk_set_rate(struct clk *clk, unsigned long hz)
{
	if (clk == &hw.park_div) {
		clk->hz = 528000000 / (528000000 / hz);
		return 0;
	}
	/* The fault of the 5.10 port: the PLL moves under the running GPU */
	CHECK(hw.cmu_g3d[0x60c / 4] == BIT(13), "clock changed under the GPU");
	if (clk == &hw.hpm_div) {
		/* As the clock framework: the smallest divider not above hz */
		unsigned long ratio = (clk_get_rate(&hw.mux) + hz - 1) / hz;

		hw.cmu_g3d[0x408 / 4] = ratio - 1;
		hw_log("hpm %lu;", ratio);
		hw_check();
		return 0;
	}
	if (clk != &hw.pll)
		return -EINVAL;
	clk->hz = hz;
	hw.cmu_top[0x1e0 / 4] = BIT(31) | (hw.pll_no_lock ? 0 : BIT(29));
	hw_log("pll %lu;", hz);
	return 0;
}

int regulator_get_voltage(struct regulator *regulator)
{
	return regulator->uv;
}

int regulator_set_voltage(struct regulator *regulator, int min_uv, int max_uv)
{
	CHECK(min_uv == max_uv, "a range");
	regulator->writes++;
	if (max_uv > regulator->max_asked)
		regulator->max_asked = max_uv;
	hw_log("%s %d;", regulator == &hw.vmem ? "mem" : "uv", max_uv);
	if (hw.uv_bad == regulator && hw.uv_error)
		return hw.uv_error;
	regulator->uv = hw.uv_bad == regulator ? hw.uv_stuck : max_uv;
	hw_check();
	return 0;
}

static void set_tables(void)
{
	static const struct {
		u32 khz, pll, hpm, uv, mem_uv;
	} rows[NR_TABLE] = {
		{ 806000, 806000, 3, 756250, 850000 },
		{ 702000, 702000, 2, 737500, 850000 },
		{ 650000, 650000, 2, 706250, 800000 },
		{ 600000, 600166, 2, 687500, 800000 },
		{ 572000, 572000, 2, 675000, 800000 },
		{ 546000, 546000, 2, 668750, 800000 },
		{ 455000, 455000, 1, 631250, 750000 },
		{ 419000, 419250, 1, 618750, 750000 },
		{ 338000, 338000, 1, 600000, 750000 },
		{ 260000, 260000, 1, 600000, 750000 },
	};
	static char names[NR_CLOCKS][ECT8890_NAME_LEN] = {
		"G3D_PLL", "G3D_DIV_ACLK_G3D", "G3D_DIV_PCLK_G3D",
		"G3D_DIV_SCLK_HPM_G3D", "G3D_DIV_SCLK_ATE_G3D",
	};
	static u32 value[NR_TABLE * NR_CLOCKS];
	static s32 level_en[NR_TABLE];
	int i;

	for (i = 0; i < NR_TABLE; i++) {
		u32 *v = &value[i * NR_CLOCKS];

		v[0] = rows[i].pll;
		v[1] = 0;
		v[2] = 4;
		v[3] = rows[i].hpm;
		v[4] = 3;
		level_en[i] = 1;
		g3d_table.khz[i] = rows[i].khz;
		mem_table.khz[i] = rows[i].khz;
		g3d_table.uv[i] = rows[i].uv;
		mem_table.uv[i] = rows[i].mem_uv;
		g3d_table.asv_en[i] = true;
		/* The ECT has 260 MHz switched off here, Samsung ignores it */
		mem_table.asv_en[i] = rows[i].khz != 260000;
	}
	g3d_dvfs.num_clocks = NR_CLOCKS;
	g3d_dvfs.num_levels = NR_TABLE;
	g3d_dvfs.clock = names;
	g3d_dvfs.level_en = level_en;
	g3d_dvfs.value = value;
	g3d_table.dvfs = &g3d_dvfs;
	g3d_table.num_levels = NR_TABLE;
	mem_table.num_levels = NR_TABLE;
}

/* The phone after the boot loader, with the rails given */
static int start(int uv, int mem_uv)
{
	set_tables();
	memset(&hw, 0, sizeof(hw));
	hw.pll = (struct clk){ .name = "g3d_pll", .hz = 260000000 };
	hw.pll_user = (struct clk){ .name = "pll" };
	hw.park = (struct clk){ .name = "park" };
	hw.park_div = (struct clk){ .name = "park_div", .hz = 528000000 };
	hw.mux.parent = &hw.pll_user;
	hw_mux_status();
	hw.cmu_g3d[0x604 / 4] = BIT(13);
	hw.cmu_g3d[0x404 / 4] = 4;
	hw.cmu_g3d[0x408 / 4] = 1;
	hw.cmu_g3d[0x40c / 4] = 3;
	hw.cmu_top[0x1e0 / 4] = BIT(31) | BIT(29);
	hw.vdd.uv = uv;
	hw.vmem.uv = mem_uv;

	g = (struct g3d8890){
		.mux = &hw.mux,
		.pll_user = &hw.pll_user,
		.park = &hw.park,
		.park_div = &hw.park_div,
		.pll = &hw.pll,
		.hpm_div = &hw.hpm_div,
		.sysreg = &hw.sysreg,
		.cmu_g3d = hw.cmu_g3d,
		.cmu_top = hw.cmu_top,
		.ema = &hw.ema,
		.vdd.reg = &hw.vdd,
		.vmem.reg = &hw.vmem,
	};
	return g3d8890_setup(&g, &g3d_table, &mem_table, EMA);
}

/* Asks for @hz and expects the level @mhz, done in the steps @log */
static void step(unsigned long hz, unsigned int mhz, const char *log)
{
	const struct g3d8890_level *l;

	hw.log[0] = '\0';
	l = g3d8890_set_rate(&g, hz);
	CHECK(l->mhz == mhz, "%lu Hz gives %u MHz, not %u", hz, l->mhz, mhz);
	CHECK(!strcmp(hw.log, log), "steps \"%s\", not \"%s\"", hw.log, log);
}

static void uses(const enum g3d8890_use *want)
{
	int i;

	for (i = 0; i < G3D8890_NR_LEVELS; i++)
		CHECK(g.level[i].use == want[i], "%u MHz: use %d, not %d",
		      g.level[i].mhz, g.level[i].use, want[i]);
}

/* Default: 260 and 338 MHz, whatever is asked for, and no voltage write */
static void test_default(void)
{
	static const enum g3d8890_use want[] = {
		G3D8890_BASE, G3D8890_BASE, G3D8890_UPPER,
		G3D8890_UPPER_MEM, G3D8890_UPPER_MEM, G3D8890_UPPER_MEM,
	};
	unsigned long hz;
	char buf[480];

	CHECK(!start(600000, 750000), "setup fails");
	uses(want);
	g3d8890_describe(&g, buf, sizeof(buf));
	printf("  %s\n", buf);
	CHECK(hw.ema == EMA, "memory timing not set");

	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	step(ULONG_MAX, 338, "");
	step(300000000, 260, "mux park;pll 260000000;mux pll;");
	for (hz = 0; hz < 900000000; hz += 1000000)
		g3d8890_set_rate(&g, hz);
	CHECK(g.cur->mhz == 338, "ends at %u MHz", g.cur->mhz);
	CHECK(!hw.vdd.writes && !hw.vmem.writes, "voltage written");
	CHECK(!hw.park.on, "parking clock left on");
}

/* Unlocked: voltage up first and down last; locking undoes both */
static void test_unlocked(void)
{
	unsigned long hz;

	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	step(ULONG_MAX, 419, "uv 618750;mux park;pll 419250000;mux pll;");
	step(338000000, 338, "mux park;pll 338000000;mux pll;uv 600000;");
	step(ULONG_MAX, 419, "uv 618750;mux park;pll 419250000;mux pll;");
	g.permit[G3D8890_PERMIT_VDD] = false;
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;uv 600000;");
	CHECK(hw.vdd.uv == 600000, "rail left at %d uV", hw.vdd.uv);

	g.permit[G3D8890_PERMIT_VDD] = true;
	for (hz = 0; hz < 900000000; hz += 1000000)
		g3d8890_set_rate(&g, hz);
	CHECK(hw.vdd.max_asked == 618750, "asked for %d uV", hw.vdd.max_asked);
}

/* Both permissions: vdd_extra, vdd_g3d, clock; and back the other way */
static void test_mem_unlocked(void)
{
	CHECK(!start(600000, 750000), "setup fails");
	hw.watch = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	g.permit[G3D8890_PERMIT_VDD] = true;
	step(ULONG_MAX, 650,
	     "mem 800000;uv 706250;mux park;hpm 3;pll 650000000;mux pll;");
	step(600166666, 600, "mux park;pll 600166666;mux pll;uv 687500;");
	step(546000000, 546, "mux park;pll 546000000;mux pll;uv 668750;");
	step(419250000, 419,
	     "mux park;hpm 2;pll 419250000;mux pll;uv 618750;mem 750000;");
	step(546000000, 546,
	     "mem 800000;uv 668750;mux park;hpm 3;pll 546000000;mux pll;");

	/* Without the second permission as with the first alone */
	g.permit[G3D8890_PERMIT_VMEM] = false;
	step(ULONG_MAX, 419,
	     "mux park;hpm 2;pll 419250000;mux pll;uv 618750;mem 750000;");

	/* Without the first nothing is left of the second */
	g.permit[G3D8890_PERMIT_VMEM] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	g.permit[G3D8890_PERMIT_VDD] = false;
	step(ULONG_MAX, 338,
	     "mux park;hpm 2;pll 338000000;mux pll;uv 600000;mem 750000;");
	CHECK(hw.vdd.uv == 600000 && hw.vmem.uv == 750000,
	      "rails left at %d and %d uV", hw.vdd.uv, hw.vmem.uv);
}

static void test_mem_failure(void)
{
	/* vdd_extra does not go up: vdd_g3d is not touched */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	hw.uv_bad = &hw.vmem;
	hw.uv_error = -EIO;
	step(ULONG_MAX, 260, "mem 800000;");
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	step(0, 260, "mux park;pll 260000000;mux pll;");
	CHECK(!hw.vdd.writes && hw.vmem.writes == 1, "written again");

	/* vdd_extra is up, vdd_g3d fails: no level above, no more writes */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	hw.uv_bad = &hw.vdd;
	hw.uv_stuck = 650000;
	step(ULONG_MAX, 260, "mem 800000;uv 706250;");
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	step(0, 260, "mux park;pll 260000000;mux pll;");

	/* vdd_g3d does not come down: vdd_extra must stay above it */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	hw.uv_bad = &hw.vdd;
	hw.uv_error = -EIO;
	step(0, 260, "mux park;hpm 2;pll 260000000;mux pll;uv 600000;");
	CHECK(hw.vmem.uv == 800000, "vdd_extra at %d uV", hw.vmem.uv);
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");

	/* vdd_extra does not come down */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	hw.uv_bad = &hw.vmem;
	hw.uv_error = -EIO;
	step(0, 260,
	     "mux park;hpm 2;pll 260000000;mux pll;uv 600000;mem 750000;");
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");

	/* No lock on the way to 650 MHz: parked, with the rails up */
	CHECK(!start(600000, 750000), "setup fails");
	hw.watch = true;
	g.permit[G3D8890_PERMIT_VDD] = true;
	g.permit[G3D8890_PERMIT_VMEM] = true;
	hw.pll_no_lock = true;
	step(ULONG_MAX, 260,
	     "mem 800000;uv 706250;mux park;hpm 3;pll 650000000;");
	CHECK(hw.mux.parent == &hw.park && hw.park.on, "no running clock");
	step(0, 260, "");
}

/*
 * Random requests, holds, permissions and faults. @mem: the second permission
 * may be given, too. Without it vdd_extra must never be written.
 */
static void random_run(unsigned int seed, bool mem, bool faults)
{
	unsigned int i, top = 0;
	int before = 0, now;

	CHECK(!start(600000, 750000), "setup fails");
	hw.watch = !faults;
	srand(seed);
	for (i = 0; i < 2000; i++) {
		hw.log[0] = '\0';
		switch (rand() % 8) {
		case 0:
			g.permit[G3D8890_PERMIT_VDD] = rand() % 4;
			break;
		case 1:
			g.permit[G3D8890_PERMIT_VMEM] = mem && rand() % 4;
			break;
		case 2:
			g.hold = !(rand() % 4);
			break;
		case 3:
			if (faults && !(rand() % 50)) {
				hw.uv_bad = rand() % 2 ? &hw.vdd : &hw.vmem;
				hw.uv_error = rand() % 2 ? -EIO : 0;
				hw.uv_stuck = 600000 + 6250 * (rand() % 40);
			}
			break;
		case 4:
			g.cold = rand() % 2;
			hw.was_cold |= g.cold;
			break;
		}
		now = g.cold && !g.hold && g.permit[G3D8890_PERMIT_VDD] ? 25000 : 0;
		hw.margin = before && now ? now : 0;
		g3d8890_set_rate(&g, rand() % 700 * 1000000UL);
		CHECK(faults || hw.vdd.uv == max(g.cur->uv + now, 600000),
		      "%u MHz at %d uV, margin %d", g.cur->mhz, hw.vdd.uv, now);
		CHECK(faults || !g.cold || now || g.cur == g.boot,
		      "cold at %u MHz without the margin", g.cur->mhz);
		before = now;
		if (g.cur->mhz > top)
			top = g.cur->mhz;
	}
	CHECK(top <= (mem ? 650 : 419), "reached %u MHz", top);
	CHECK(faults || top == (mem ? 650 : 419), "only %u MHz", top);
	CHECK(mem || !hw.vmem.writes, "vdd_extra written %u times",
	      hw.vmem.writes);
	CHECK(hw.vdd.max_asked <= (mem ? 731250 : 643750) &&
	      hw.vmem.max_asked <= 800000,
	      "asked for %d and %d uV", hw.vdd.max_asked, hw.vmem.max_asked);
	if (faults)
		return;

	/* Locked again: both rails as the boot loader left them */
	hw.margin = 0;
	g.permit[G3D8890_PERMIT_VDD] = false;
	g.permit[G3D8890_PERMIT_VMEM] = false;
	g3d8890_set_rate(&g, ULONG_MAX);
	CHECK(hw.vdd.uv == 600000 && hw.vmem.uv == 750000,
	      "rails left at %d and %d uV", hw.vdd.uv, hw.vmem.uv);
}

static void test_random(void)
{
	unsigned int seed;

	for (seed = 0; seed < 400; seed++)
		random_run(seed, seed & 1, seed & 2);
}

static void test_hold(void)
{
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	g.hold = true;
	step(ULONG_MAX, 260, "mux park;pll 260000000;mux pll;uv 600000;");
	step(ULONG_MAX, 260, "");
}

static void test_cold(void)
{
	/* No permission: the boot loader's level and no voltage write */
	CHECK(!start(600000, 750000), "setup fails");
	hw.was_cold = true;
	hw.watch = true;
	g.cold = true;
	step(ULONG_MAX, 260, "");

	/* With it every level gets 25 mV more, vdd_extra does not */
	g.permit[G3D8890_PERMIT_VDD] = true;
	step(0, 260, "uv 625000;");
	step(ULONG_MAX, 419, "uv 643750;mux park;pll 419250000;mux pll;");
	g.permit[G3D8890_PERMIT_VMEM] = true;
	step(ULONG_MAX, 650,
	     "mem 800000;uv 731250;mux park;hpm 3;pll 650000000;mux pll;");
	step(ULONG_MAX, 650, "");

	/* Warm and cold again: only the rail moves */
	g.cold = false;
	step(ULONG_MAX, 650, "uv 706250;");
	g.cold = true;
	step(ULONG_MAX, 650, "uv 731250;");

	/* The restart and the lock give the boot loader's voltage back */
	g.hold = true;
	step(ULONG_MAX, 260,
	     "mux park;hpm 2;pll 260000000;mux pll;uv 600000;mem 750000;");
	g.hold = false;
	step(ULONG_MAX, 650,
	     "mem 800000;uv 731250;mux park;hpm 3;pll 650000000;mux pll;");
	g.permit[G3D8890_PERMIT_VDD] = false;
	step(ULONG_MAX, 260,
	     "mux park;hpm 2;pll 260000000;mux pll;uv 600000;mem 750000;");

	/* The rail refuses the margin: no faster level, no second write */
	CHECK(!start(600000, 750000), "setup fails");
	g.cold = true;
	g.permit[G3D8890_PERMIT_VDD] = true;
	hw.uv_bad = &hw.vdd;
	hw.uv_error = -EIO;
	step(ULONG_MAX, 260, "uv 643750;");
	hw.uv_bad = NULL;
	step(ULONG_MAX, 260, "");
	CHECK(hw.vdd.writes == 1, "%u writes", hw.vdd.writes);
}

static void test_voltage_failure(void)
{
	/* The write fails */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	hw.uv_bad = &hw.vdd;
	hw.uv_error = -EIO;
	step(ULONG_MAX, 260, "uv 618750;");
	hw.uv_bad = NULL;
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	step(ULONG_MAX, 338, "");
	CHECK(hw.vdd.writes == 1, "%u writes", hw.vdd.writes);

	/* The rail does not take the value */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	hw.uv_bad = &hw.vdd;
	hw.uv_stuck = 612500;
	step(ULONG_MAX, 260, "uv 618750;");
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	CHECK(hw.vdd.writes == 1, "%u writes", hw.vdd.writes);

	/* The way down fails: the clock is slow already, the rail stays up */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	hw.uv_bad = &hw.vdd;
	hw.uv_error = -EIO;
	step(0, 260, "mux park;pll 260000000;mux pll;uv 600000;");
	step(ULONG_MAX, 338, "mux park;pll 338000000;mux pll;");
	CHECK(hw.vdd.writes == 2, "%u writes", hw.vdd.writes);
}

static void test_clock_failure(void)
{
	/* No lock: the GPU keeps the parking clock, and that keeps running */
	CHECK(!start(600000, 750000), "setup fails");
	hw.pll_no_lock = true;
	step(ULONG_MAX, 260, "mux park;pll 338000000;");
	CHECK(hw.mux.parent == &hw.park && hw.park.on, "no running clock");
	CHECK(clk_get_rate(&hw.mux) == 264000000, "GPU at %lu Hz",
	      clk_get_rate(&hw.mux));
	hw.pll_no_lock = false;
	step(0, 260, "");

	/* Same on the way down: the voltage of the old level stays */
	CHECK(!start(600000, 750000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	g3d8890_set_rate(&g, ULONG_MAX);
	hw.pll_no_lock = true;
	step(0, 419, "mux park;pll 260000000;");
	CHECK(hw.vdd.uv == 618750, "rail lowered to %d uV", hw.vdd.uv);

	/* A mux that does not answer: the PLL is not touched */
	CHECK(!start(600000, 750000), "setup fails");
	hw.mux_stuck = true;
	step(ULONG_MAX, 260, "mux park;");
	CHECK(hw.park.on && hw.pll.on, "an input of the mux was stopped");
	step(ULONG_MAX, 260, "");
}

/* Found states that leave less, or more, to choose from */
static void test_found(void)
{
	static const enum g3d8890_use unread[] = {
		G3D8890_NO_MEM, G3D8890_NO_MEM, G3D8890_NO_MEM,
		G3D8890_NO_MEM, G3D8890_NO_MEM, G3D8890_NO_MEM,
	};
	static const enum g3d8890_use hungry[] = {
		G3D8890_BASE, G3D8890_UPPER, G3D8890_OVER_LIMIT,
		G3D8890_NO_MEM, G3D8890_UPPER_MEM, G3D8890_UPPER_MEM,
	};
	static const enum g3d8890_use other_div[] = {
		G3D8890_NO_DIV, G3D8890_NO_DIV, G3D8890_NO_DIV,
		G3D8890_NO_DIV, G3D8890_NO_DIV, G3D8890_NO_DIV,
	};
	struct g3d8890_found found = {
		.uv = 600000, .mem_uv = 750000, .div = { 0, 4, 3 },
	};

	CHECK(start(600000, -EIO), "vdd_extra unreadable, but scaling on");
	uses(unread);
	CHECK(start(-EIO, 750000), "vdd_g3d unreadable, but scaling on");
	CHECK(!hw.pll.on && !hw.log[0], "clocks touched");

	/* Rail left up by a reset: no write is needed for 419 MHz */
	CHECK(!start(618750, 750000), "setup fails");
	step(ULONG_MAX, 419, "mux park;pll 419250000;mux pll;");
	step(0, 260, "mux park;pll 260000000;mux pll;");
	CHECK(!hw.vdd.writes, "voltage written");

	/*
	 * vdd_extra left up by a reset: the first permission still does not
	 * open the levels that need it, and nothing lowers it.
	 */
	CHECK(!start(600000, 800000), "setup fails");
	g.permit[G3D8890_PERMIT_VDD] = true;
	step(ULONG_MAX, 419, "uv 618750;mux park;pll 419250000;mux pll;");
	g.permit[G3D8890_PERMIT_VMEM] = true;
	step(ULONG_MAX, 650,
	     "uv 706250;mux park;hpm 3;pll 650000000;mux pll;");
	step(0, 260, "mux park;hpm 2;pll 260000000;mux pll;uv 600000;");
	CHECK(!hw.vmem.writes, "vdd_extra written");

	/* A chip that needs more than the limit allows */
	set_tables();
	g3d_table.uv[8] = 706250;
	g3d_table.uv[7] = 712500;
	mem_table.uv[5] = 806250;
	g3d8890_choose(g.level, &g3d_table, &mem_table, &found);
	uses(hungry);

	set_tables();
	found.div[1] = 3;
	g3d8890_choose(g.level, &g3d_table, &mem_table, &found);
	uses(other_div);
}

int main(void)
{
	test_default();
	test_unlocked();
	test_mem_unlocked();
	test_mem_failure();
	test_hold();
	test_cold();
	test_voltage_failure();
	test_clock_failure();
	test_found();
	test_random();
	printf("g3d_level_test: %s\n", failures ? "FAILED" : "ok");
	return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
