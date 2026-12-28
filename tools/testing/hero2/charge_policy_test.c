// SPDX-License-Identifier: GPL-2.0
/*
 * Host test of drivers/power/supply/hero2_charge_policy.c
 *
 * Feeds the policy with temperatures, battery voltages and times and compares
 * its state and the three charger registers that follow from it.  The
 * registers are computed as max77854_charger.c does: the fields of
 * include/linux/mfd/max77854.h, cut down to what the chip held at probe.
 * Probe values are those seen on the SM-G935K: CNFG_00 0x05, CNFG_02 0x6a
 * (2100 mA), CNFG_04 0x98 (4.35 V).
 */

#include <stdio.h>
#include <stdlib.h>

#include "../../../drivers/power/supply/hero2_charge_policy.h"
#include "../../../include/linux/mfd/max77854.h"

#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))

#define PROBE_CNFG_00	0x05
#define PROBE_CNFG_02	0x6a
#define PROBE_CNFG_04	0x98

struct regs {
	unsigned int cnfg_00, cnfg_02, cnfg_04;
};

static unsigned int min_u(unsigned int a, unsigned int b)
{
	return a < b ? a : b;
}

/* What hero2_battery.c asks the charger for, and what the charger makes of it */
static struct regs apply(const struct hero2_policy_output *out)
{
	unsigned int cc_max = PROBE_CNFG_02 & MAX77854_CNFG_02_CC;
	unsigned int cv_max = PROBE_CNFG_04 & MAX77854_CNFG_04_CV_PRM;
	unsigned int cc = cc_max, cv = cv_max;
	struct regs r;

	if (out->cc_ma)
		cc = min_u(max77854_cc_to_field(out->cc_ma * 1000), cc_max);
	if (out->cv_mv)
		cv = min_u(max77854_cv_to_field(out->cv_mv * 1000), cv_max);

	r.cnfg_00 = PROBE_CNFG_00 & ~MAX77854_CNFG_00_CHG;
	if (out->charge)
		r.cnfg_00 |= MAX77854_CNFG_00_CHG;
	r.cnfg_02 = (PROBE_CNFG_02 & ~MAX77854_CNFG_02_CC) | cc;
	r.cnfg_04 = (PROBE_CNFG_04 & ~MAX77854_CNFG_04_CV_PRM) | cv;

	return r;
}

static int failures;

#define CHECK(cond, ...)						\
	do {								\
		if (!(cond)) {						\
			failures++;					\
			printf("FAIL %s:%d: ", __FILE__, __LINE__);	\
			printf(__VA_ARGS__);				\
			printf("\n");					\
		}							\
	} while (0)

struct step {
	const char *what;
	int temp;		/* tenths of a degree; NO_TEMP: no reading */
	int vbat_mv;
	bool full;
	/* expected */
	enum hero2_policy_state state;
	unsigned int cnfg_00, cnfg_02, cnfg_04;
};

#define NO_TEMP		9999
#define UNPLUG		9998

#define N	HERO2_POLICY_NORMAL
#define COOL	HERO2_POLICY_COOL
#define SW	HERO2_POLICY_SWELLING
#define SWW	HERO2_POLICY_SWELLING_WAIT
#define HOT	HERO2_POLICY_OVERHEAT
#define COLD	HERO2_POLICY_COLD
#define NOT	HERO2_POLICY_NO_TEMP

/* 1620 mA -> 0x20 (1600 mA), 1080 mA -> 0x15 (1050 mA), 4.15 V -> 0x08 */
static const struct step steps[] = {
	{ "room temperature",		 278, 3900, false, N,    0x05, 0x6a, 0x98 },
	{ "just below swelling",	 409, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* swelling, hot */
	{ "41.0 C at 4.1 V: wait",	 410, 4100, false, SWW,  0x04, 0x6a, 0x98 },
	{ "still 4.0 V",		 420, 4000, false, SWW,  0x04, 0x6a, 0x98 },
	{ "below 4.0 V: 4.15 V",	 420, 3999, false, SW,   0x05, 0x60, 0x88 },
	{ "voltage up, goes on",	 420, 4100, false, SW,   0x05, 0x60, 0x88 },
	{ "39.1 C: still swelling",	 391, 4100, false, SW,   0x05, 0x60, 0x88 },
	{ "charger full: wait",		 420, 4140, true,  SWW,  0x04, 0x6a, 0x98 },
	{ "below 4.0 V again",		 420, 3950, false, SW,   0x05, 0x60, 0x88 },
	{ "39.0 C: normal",		 390, 3950, false, N,    0x05, 0x6a, 0x98 },
	/* overheat */
	{ "49.9 C at 3.9 V: swelling",	 499, 3900, false, SW,   0x05, 0x60, 0x88 },
	{ "50.0 C: off",		 500, 3900, false, HOT,  0x04, 0x6a, 0x98 },
	{ "90.0 C: off",		 900, 3900, false, HOT,  0x04, 0x6a, 0x98 },
	{ "45.1 C: still off",		 451, 3900, false, HOT,  0x04, 0x6a, 0x98 },
	{ "45.0 C: swelling",		 450, 3900, false, SW,   0x05, 0x60, 0x88 },
	{ "30.0 C: normal",		 300, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* overheat straight from normal, recovery at 4.2 V */
	{ "55.0 C: off",		 550, 4200, false, HOT,  0x04, 0x6a, 0x98 },
	{ "44.0 C at 4.2 V: wait",	 440, 4200, false, SWW,  0x04, 0x6a, 0x98 },
	{ "38.0 C: normal",		 380, 4200, false, N,    0x05, 0x6a, 0x98 },
	/* cool */
	{ "15.1 C",			 151, 3900, false, N,    0x05, 0x6a, 0x98 },
	{ "15.0 C: 1050 mA",		 150, 3900, false, COOL, 0x05, 0x55, 0x98 },
	{ "19.9 C: still",		 199, 3900, false, COOL, 0x05, 0x55, 0x98 },
	{ "20.0 C: normal",		 200, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* swelling, cold */
	{ "10.1 C: cool",		 101, 3900, false, COOL, 0x05, 0x55, 0x98 },
	{ "10.0 C at 3.9 V",		 100, 3900, false, SW,   0x05, 0x55, 0x88 },
	{ "14.9 C: still swelling",	 149, 3900, false, SW,   0x05, 0x55, 0x88 },
	{ "no battery voltage: as is",	 250,    0, false, SW,   0x05, 0x55, 0x88 },
	{ "15.0 C: cool",		 150, 3900, false, COOL, 0x05, 0x55, 0x98 },
	{ "10.0 C at 4.2 V: wait",	 100, 4200, false, SWW,  0x04, 0x6a, 0x98 },
	{ "17.0 C: cool",		 170, 4200, false, COOL, 0x05, 0x55, 0x98 },
	{ "25.0 C: normal",		 250, 4200, false, N,    0x05, 0x6a, 0x98 },
	/* cold */
	{ "0.1 C at 3.9 V: swelling",	   1, 3900, false, SW,   0x05, 0x55, 0x88 },
	{ "0.0 C: off",			   0, 3900, false, COLD, 0x04, 0x6a, 0x98 },
	{ "-20.0 C: off",		-200, 3900, false, COLD, 0x04, 0x6a, 0x98 },
	{ "4.9 C: still off",		  49, 3900, false, COLD, 0x04, 0x6a, 0x98 },
	{ "5.0 C: swelling",		  50, 3900, false, SW,   0x05, 0x55, 0x88 },
	{ "25.0 C: normal",		 250, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* from one swelling band straight into the other */
	{ "43.0 C: swelling, hot",	 430, 3900, false, SW,   0x05, 0x60, 0x88 },
	{ "8.0 C: swelling, cold",	  80, 3900, false, SW,   0x05, 0x55, 0x88 },
	{ "43.0 C: hot again",		 430, 3900, false, SW,   0x05, 0x60, 0x88 },
	{ "8.0 C at 4.2 V: charging on", 80, 4200, false, SW,   0x05, 0x55, 0x88 },
	{ "25.0 C: normal",		 250, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* thermistor gone */
	{ "no reading 1",	     NO_TEMP, 3900, false, N,    0x05, 0x6a, 0x98 },
	{ "no reading 2",	     NO_TEMP, 3900, false, N,    0x05, 0x6a, 0x98 },
	{ "no reading 3: off",	     NO_TEMP, 3900, false, NOT,  0x04, 0x6a, 0x98 },
	{ "no reading 4: off",	     NO_TEMP, 3900, false, NOT,  0x04, 0x6a, 0x98 },
	{ "reading back",		 250, 3900, false, N,    0x05, 0x6a, 0x98 },
	/* cable pulled in a state */
	{ "55.0 C: off",		 550, 3900, false, HOT,  0x04, 0x6a, 0x98 },
	{ "cable pulled",	      UNPLUG, 3900, false, N,    0x05, 0x6a, 0x98 },
	{ "plugged in at 43.0 C",	 430, 3900, false, SW,   0x05, 0x60, 0x88 },
	{ "cable pulled",	      UNPLUG, 3900, false, N,    0x05, 0x6a, 0x98 },
};

static void input(struct hero2_policy_input *in, int temp, int vbat_mv,
		  bool full)
{
	in->charger = temp != UNPLUG;
	in->temp_valid = temp != NO_TEMP && temp != UNPLUG;
	in->temp = in->temp_valid ? temp : 0;
	in->vbat_mv = vbat_mv;
	in->discharging = false;
	in->full = full;
	in->cc_ma = 2100;
	in->input_ma = 1800;
	in->elapsed = 10;
	in->soc = 50;
	in->limit_start = 0;
	in->limit_end = 100;
	in->done = false;
	in->cycles = 1659;
	in->wall = true;
	in->chg_temp_valid = true;
	in->chg_temp = 300;
}

static void test_table(void)
{
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	struct regs r;
	unsigned int i;

	hero2_policy_init(&p);
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		const struct step *s = &steps[i];

		input(&in, s->temp, s->vbat_mv, s->full);
		hero2_policy_step(&p, &in, &out);
		r = apply(&out);
		CHECK(out.state == s->state, "step %u (%s): state %s, want %s",
		      i, s->what, hero2_policy_state_name(out.state),
		      hero2_policy_state_name(s->state));
		CHECK(r.cnfg_00 == s->cnfg_00 && r.cnfg_02 == s->cnfg_02 &&
		      r.cnfg_04 == s->cnfg_04,
		      "step %u (%s): registers %02x %02x %02x, want %02x %02x %02x",
		      i, s->what, r.cnfg_00, r.cnfg_02, r.cnfg_04,
		      s->cnfg_00, s->cnfg_02, s->cnfg_04);
	}
}

/* Seconds of charging until the time is up, in steps of ten seconds */
static unsigned int run_until_timeout(struct hero2_policy *p, int cc_ma,
				      int input_ma, int temp,
				      unsigned int limit)
{
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	unsigned int t;

	for (t = 0; t < limit; t += 10) {
		input(&in, temp, 3900, false);
		in.cc_ma = cc_ma;
		in.input_ma = input_ma;
		hero2_policy_step(p, &in, &out);
		if (out.state == HERO2_POLICY_TIMEOUT)
			return t + 10;
	}

	return 0;
}

static void test_time(void)
{
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	struct regs r;
	unsigned int t, i;

	/* an input that carries the whole 2100 mA: 3 h * 2600 / 2100 = 13371 s */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 3000, 250, 100000);
	CHECK(t == 13380, "2100 mA: time up after %u s, want 13380", t);

	/*
	 * wall charger: 1800 mA * 5 V is less than 2100 mA * 4.35 V, so
	 * 1800 * 5 / 4.35 * 0.9 = 1861 mA count -> 15089 s
	 */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 1800, 250, 100000);
	CHECK(t == 15090, "wall charger: time up after %u s, want 15090", t);

	/* stays off, at any temperature, until the cable is pulled */
	input(&in, 250, 3900, false);
	hero2_policy_step(&p, &in, &out);
	r = apply(&out);
	CHECK(out.state == HERO2_POLICY_TIMEOUT && r.cnfg_00 == 0x04 &&
	      r.cnfg_02 == 0x6a && r.cnfg_04 == 0x98, "time up: not off");
	input(&in, 430, 3900, false);
	hero2_policy_step(&p, &in, &out);
	CHECK(out.state == HERO2_POLICY_TIMEOUT && !out.charge,
	      "time up: charging again at 43.0 C");
	input(&in, UNPLUG, 3900, false);
	hero2_policy_step(&p, &in, &out);
	input(&in, 250, 3900, false);
	hero2_policy_step(&p, &in, &out);
	CHECK(out.state == HERO2_POLICY_NORMAL && out.charge,
	      "time up: still off after the cable was pulled");

	/* PC port: 500 mA * 5 V / 4.35 V * 0.9 = 516 mA -> 54419 s */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 500, 250, 100000);
	CHECK(t == 54420, "500 mA input: time up after %u s, want 54420", t);

	/* cool: 1080 mA count, not the 1050 mA the register can hold */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 1800, 150, 100000);
	CHECK(t == 26000, "cool: time up after %u s, want 26000", t);

	/* five discharging steps in a row give the whole time back */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 1800, 250, 13000);
	CHECK(t == 0, "time up too early");
	for (i = 0; i < 5; i++) {
		input(&in, 250, 3900, false);
		in.discharging = true;
		hero2_policy_step(&p, &in, &out);
	}
	t = run_until_timeout(&p, 2100, 1800, 250, 100000);
	CHECK(t == 15090, "after discharging: time up after %u s, want 15090", t);

	/*
	 * Full, eight hours of sleep without a step, then the charger starts
	 * again by itself: the sleep does not count, and the new charge gets
	 * the time of a recharge, 5400 s * 2600 / 1861 = 7544 s.
	 */
	hero2_policy_init(&p);
	t = run_until_timeout(&p, 2100, 1800, 250, 12000);
	CHECK(t == 0, "time up too early");
	input(&in, 250, 4340, true);
	hero2_policy_step(&p, &in, &out);
	input(&in, 250, 4250, false);
	in.input_ma = 1800;
	in.elapsed = 8 * 3600;
	hero2_policy_step(&p, &in, &out);
	CHECK(out.state == HERO2_POLICY_NORMAL && out.charge,
	      "recharge after a sleep: off");
	t = run_until_timeout(&p, 2100, 1800, 250, 100000);
	CHECK(t == 7550, "recharge: time up after %u s, want 7550", t);

	/* no time passes while the charger is full or charging is off */
	hero2_policy_init(&p);
	for (t = 0; t < 100000; t += 10) {
		input(&in, 250, 4300, true);
		hero2_policy_step(&p, &in, &out);
		input(&in, 550, 4300, false);
		hero2_policy_step(&p, &in, &out);
		input(&in, 300, 4300, false);
		in.elapsed = 0;
		hero2_policy_step(&p, &in, &out);
	}
	CHECK(out.state == HERO2_POLICY_NORMAL &&
	      p.budget == (long long)HERO2_RECHARGE_TIME_S * HERO2_TIME_STANDARD_MA,
	      "time passed while not charging");
}

/* The user's limit: off at the end, on again at the start, never more */
static void test_limit(void)
{
	static const struct {
		int soc, start, end, temp;
		enum hero2_policy_state state;
	} s[] = {
		{ 79, 70, 80, 250, HERO2_POLICY_NORMAL },
		{ 80, 70, 80, 250, HERO2_POLICY_LIMIT },
		{ 79, 70, 80, 250, HERO2_POLICY_LIMIT },
		{ 71, 70, 80, 250, HERO2_POLICY_LIMIT },
		{ -1, 70, 80, 250, HERO2_POLICY_LIMIT },	/* no level */
		{ 70, 70, 80, 250, HERO2_POLICY_NORMAL },
		{ 75, 70, 80, 250, HERO2_POLICY_NORMAL },
		{ 100, 70, 80, 250, HERO2_POLICY_LIMIT },
		{ 100, 70, 80, 550, HERO2_POLICY_OVERHEAT },	/* heat first */
		{ 100, 0, 100, 300, HERO2_POLICY_NORMAL },	/* limit gone */
		{ 60, 80, 60, 250, HERO2_POLICY_LIMIT },	/* wrong order */
		{ 60, 80, 60, 250, HERO2_POLICY_LIMIT },
		{ 59, 80, 60, 250, HERO2_POLICY_NORMAL },
		{ 90, 70, 80, UNPLUG, HERO2_POLICY_NORMAL },
		{ 75, 70, 80, 250, HERO2_POLICY_NORMAL },	/* plugged in again */
		{ 85, 70, 80, 420, HERO2_POLICY_LIMIT },
		{ 60, 70, 80, 420, HERO2_POLICY_SWELLING_WAIT },
	};
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	unsigned int i;

	hero2_policy_init(&p);
	for (i = 0; i < ARRAY_SIZE(s); i++) {
		input(&in, s[i].temp, 4100, false);
		in.soc = s[i].soc;
		in.limit_start = s[i].start;
		in.limit_end = s[i].end;
		hero2_policy_step(&p, &in, &out);
		CHECK(out.state == s[i].state,
		      "limit step %u: state %s, want %s", i,
		      hero2_policy_state_name(out.state),
		      hero2_policy_state_name(s[i].state));
		CHECK(out.charge == (s[i].state == HERO2_POLICY_NORMAL),
		      "limit step %u: charge %d", i, out.charge);
	}

	/* weeks on the cable: every charge from 70 to 80 has its own time */
	hero2_policy_init(&p);
	for (i = 0; i < 100000; i++) {
		input(&in, 250, 4100, false);
		in.soc = i / 100 % 2 ? 70 : 80;
		in.limit_start = 70;
		in.limit_end = 80;
		hero2_policy_step(&p, &in, &out);
		CHECK(out.charge == (in.soc == 70), "weeks, step %u: %s", i,
		      hero2_policy_state_name(out.state));
		if (failures > 20)
			return;
	}
}

/* sec_bat_mix_temperature_check(): the input current when both are hot */
static void test_mix(void)
{
	static const struct {
		int temp, chg_temp;
		bool valid, wall;
		int input_ma;
	} s[] = {
		{ 399, 600, true, true, 0 },
		{ 400, 499, true, true, 0 },
		{ 400, 500, false, true, 0 },
		{ 400, 500, true, false, 0 },	/* only at a wall charger */
		{ 400, 500, true, true, 100 },
		{ 380, 300, true, true, 100 },	/* the battery decides the end */
		{ 370, 300, false, true, 100 },
		{ NO_TEMP, 300, true, true, 100 },
		{ 369, 600, true, true, 0 },
		{ 450, 550, true, true, 100 },	/* also in swelling mode */
		{ 450, 550, true, false, 0 },
	};
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	unsigned int i;

	hero2_policy_init(&p);
	for (i = 0; i < ARRAY_SIZE(s); i++) {
		input(&in, s[i].temp, 4100, false);
		in.chg_temp = s[i].chg_temp;
		in.chg_temp_valid = s[i].valid;
		in.wall = s[i].wall;
		hero2_policy_step(&p, &in, &out);
		CHECK(out.input_ma == s[i].input_ma,
		      "mix step %u: input %d mA, want %d", i, out.input_ma,
		      s[i].input_ma);
	}
	input(&in, 450, 4100, false);
	in.chg_temp = 550;
	hero2_policy_step(&p, &in, &out);
	input(&in, UNPLUG, 4100, false);
	hero2_policy_step(&p, &in, &out);
	CHECK(!out.input_ma && !p.mix, "mix stays without a cable");
}

/* The charger's thermistor: the points, between them and outside */
static void test_chg_temp(void)
{
	static const struct {
		int adc, temp;
		bool ok;
	} t[] = {
		{ 0, 0, false }, { -5, 0, false }, { 1, 800, true },
		{ 368, 800, true }, { 972, 500, true }, { 3672, -200, true },
		{ 3673, 0, false }, { 4095, 0, false },
		{ 1351, 386, true },	/* 370 + 61 * 30 / 111 */
	};
	/* battery,chg_temp_table_adc and _data of the stock device tree */
	static const struct {
		int adc, temp;
	} stock[] = {
		{ 368, 800 }, { 433, 750 }, { 509, 700 }, { 600, 650 },
		{ 708, 600 }, { 779, 570 }, { 829, 550 }, { 879, 530 },
		{ 972, 500 }, { 1067, 470 }, { 1132, 450 }, { 1200, 430 },
		{ 1301, 400 }, { 1412, 370 }, { 1501, 350 }, { 1583, 330 },
		{ 1710, 300 }, { 1843, 270 }, { 1937, 250 }, { 2175, 200 },
		{ 2408, 150 }, { 2634, 100 }, { 2856, 50 }, { 2944, 30 },
		{ 3066, 0 }, { 3176, -30 }, { 3249, -50 }, { 3316, -70 },
		{ 3407, -100 }, { 3547, -150 }, { 3672, -200 },
	};
	unsigned int i;
	int adc, temp, last = 801;
	bool ok;

	for (i = 0; i < ARRAY_SIZE(t); i++) {
		temp = 0;
		ok = hero2_policy_chg_temp(t[i].adc, &temp);
		CHECK(ok == t[i].ok && temp == t[i].temp,
		      "adc %d: %d %d, want %d %d", t[i].adc, ok, temp, t[i].ok,
		      t[i].temp);
	}
	for (i = 0; i < ARRAY_SIZE(stock); i++)
		CHECK(hero2_policy_chg_temp(stock[i].adc, &temp) &&
		      temp == stock[i].temp, "adc %d: %d, stock %d",
		      stock[i].adc, temp, stock[i].temp);
	for (adc = 368; adc <= 3672; adc++) {
		CHECK(hero2_policy_chg_temp(adc, &temp) && temp <= last &&
		      last - temp <= 2, "adc %d: %d after %d", adc, temp, last);
		last = temp;
	}
}

/* sec_bat_check_recharge(): off for one step, then a new charge */
static void test_recharge(void)
{
	static const struct {
		int cycles, mv;
	} age[] = {
		{ -1, 4167 }, { 0, 4280 }, { 200, 4255 }, { 250, 4242 },
		{ 300, 4217 }, { 1000, 4167 },
	};
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	unsigned int i, step, off;

	for (i = 0; i < ARRAY_SIZE(age); i++) {
		hero2_policy_init(&p);
		input(&in, 250, age[i].mv + 1, true);
		in.cycles = age[i].cycles;
		in.done = true;
		for (step = 0; step < 100; step++) {
			hero2_policy_step(&p, &in, &out);
			CHECK(out.charge, "recharge above %d mV", age[i].mv);
		}
		/* once is not enough, and not while the charger still works */
		in.vbat_mv = age[i].mv;
		hero2_policy_step(&p, &in, &out);
		CHECK(out.charge, "recharge after one reading");
		in.vbat_mv++;
		hero2_policy_step(&p, &in, &out);
		in.vbat_mv--;
		hero2_policy_step(&p, &in, &out);
		CHECK(out.charge, "recharge after readings apart");
		in.done = false;
		for (step = 0; step < 5; step++) {
			hero2_policy_step(&p, &in, &out);
			CHECK(out.charge, "recharge in top-off");
		}
		in.done = true;
		in.vbat_mv = 0;
		for (step = 0; step < 5; step++) {
			hero2_policy_step(&p, &in, &out);
			CHECK(out.charge, "recharge without a voltage");
		}
		in.vbat_mv = age[i].mv;
		hero2_policy_step(&p, &in, &out);
		hero2_policy_step(&p, &in, &out);
		CHECK(out.state == HERO2_POLICY_RECHARGE && !out.charge,
		      "no recharge at %d mV", age[i].mv);
		/* the charger is off, then it charges */
		in.done = false;
		in.full = false;
		for (step = 0, off = 0; step < 20; step++) {
			hero2_policy_step(&p, &in, &out);
			off += !out.charge;
		}
		CHECK(!off, "charging off for %u steps more", off);
	}

	/* cool: 150 mV below the float voltage; hot: swelling mode decides */
	hero2_policy_init(&p);
	input(&in, 140, 4088, true);
	in.done = true;
	for (step = 0; step < 5; step++) {
		hero2_policy_step(&p, &in, &out);
		CHECK(out.charge, "cool: recharge at 4088 mV");
	}
	in.vbat_mv = 4087;
	hero2_policy_step(&p, &in, &out);
	hero2_policy_step(&p, &in, &out);
	CHECK(out.state == HERO2_POLICY_RECHARGE, "cool: no recharge");
	hero2_policy_init(&p);
	input(&in, 420, 4100, true);
	in.done = true;
	for (step = 0; step < 5; step++) {
		hero2_policy_step(&p, &in, &out);
		CHECK(out.state == HERO2_POLICY_SWELLING_WAIT, "hot: recharge");
	}
}

/* battery,age_data, and what CNFG_04 becomes with it */
static void test_age(void)
{
	static const struct {
		int cycles;
		int uv;
		unsigned int cnfg_04;
	} age[] = {
		{ -1, 4237500, 0x8f },	/* not known: as an old battery */
		{ -1000, 4237500, 0x8f },
		{ 0, 4350000, 0x98 },
		{ 199, 4350000, 0x98 },
		{ 200, 4325000, 0x96 },
		{ 249, 4325000, 0x96 },
		{ 250, 4312500, 0x95 },
		{ 299, 4312500, 0x95 },
		{ 300, 4287500, 0x93 },
		{ 999, 4287500, 0x93 },
		{ 1000, 4237500, 0x8f },
		{ 1659, 4237500, 0x8f },
		{ 2147483647, 4237500, 0x8f },
	};
	unsigned int i, reg;
	int uv;

	for (i = 0; i < ARRAY_SIZE(age); i++) {
		uv = hero2_policy_float_uv(age[i].cycles);
		reg = (PROBE_CNFG_04 & ~MAX77854_CNFG_04_CV_PRM) |
		      max77854_cv_to_field(uv);
		CHECK(uv == age[i].uv && reg == age[i].cnfg_04,
		      "%d cycles: %d uV, CNFG_04 %02x, want %d, %02x",
		      age[i].cycles, uv, reg, age[i].uv, age[i].cnfg_04);
		CHECK(uv > HERO2_SWELL_FLOAT_MV * 1000,
		      "%d cycles: below the swelling voltage", age[i].cycles);
	}
}

/* Whatever comes in: never more than at probe, only bit 0 of CNFG_00 moves */
static void test_random(void)
{
	struct hero2_policy_output out;
	struct hero2_policy_input in;
	struct hero2_policy p;
	struct regs r;
	int temp = 250;
	unsigned int i;

	srand(1);
	hero2_policy_init(&p);
	for (i = 0; i < 2000000; i++) {
		int what = rand() % 100;

		temp += rand() % 41 - 20;
		if (temp < -300 || temp > 950)
			temp = 250;
		input(&in, what < 2 ? UNPLUG : what < 5 ? NO_TEMP : temp,
		      rand() % 3 ? 3600 + rand() % 800 : 0, rand() % 10 == 0);
		in.discharging = rand() % 4 == 0;
		in.elapsed = rand() % 30;
		in.soc = rand() % 102 - 1;
		in.limit_start = rand() % 101;
		in.done = in.full && rand() % 2;
		in.cycles = rand() % 1500 - 1;
		in.wall = rand() % 2;
		in.chg_temp = 200 + rand() % 400;
		in.limit_end = rand() % 4 ? 100 : 1 + rand() % 100;
		hero2_policy_step(&p, &in, &out);
		r = apply(&out);

		CHECK((r.cnfg_00 | MAX77854_CNFG_00_CHG) == PROBE_CNFG_00,
		      "random %u: CNFG_00 %02x", i, r.cnfg_00);
		CHECK(r.cnfg_02 <= PROBE_CNFG_02 && (r.cnfg_02 & 0xc0) == 0x40,
		      "random %u: CNFG_02 %02x", i, r.cnfg_02);
		CHECK(r.cnfg_04 <= PROBE_CNFG_04 && (r.cnfg_04 & 0xc0) == 0x80,
		      "random %u: CNFG_04 %02x", i, r.cnfg_04);
		CHECK(out.cc_ma >= 0 && out.cv_mv >= 0, "random %u: limits", i);
		CHECK(out.input_ma == 0 || out.input_ma == HERO2_MIX_INPUT_MA,
		      "random %u: input %d mA", i, out.input_ma);
		if (in.charger && in.soc >= in.limit_end && in.limit_end < 100)
			CHECK(!out.charge, "random %u: charging at %d %%, limit %d",
			      i, in.soc, in.limit_end);
		/* charging in the open only between the stop temperatures */
		if (in.charger && in.temp_valid && out.charge)
			CHECK(temp > HERO2_TEMP_LOW && temp < HERO2_TEMP_HIGH,
			      "random %u: charging at %d", i, temp);
		/* full values only in the range Samsung charges at 4.35 V */
		if (in.charger && in.temp_valid && out.charge && !out.cv_mv)
			CHECK(temp > HERO2_SWELL_LOW && temp < HERO2_SWELL_HIGH,
			      "random %u: 4.35 V at %d", i, temp);
		if (in.charger && in.temp_valid && out.charge && !out.cc_ma)
			CHECK(temp > HERO2_COOL && temp < HERO2_SWELL_HIGH,
			      "random %u: full current at %d", i, temp);
		if (failures > 20)
			return;
	}
}

/* Currents by cable: CNFG_09 as max77854_charger.c writes it, limit 1800 mA */
static unsigned int ilim_reg(enum hero2_source source, long long ms, bool aicl,
			     int *drop)
{
	int ua = hero2_source_input_ua(source, ms, aicl, drop);

	CHECK(ua >= 300000 && ua <= HERO2_INPUT_MAX_UA, "input %d uA", ua);
	return min_u(max77854_ilim_to_field(ua),
		     max77854_ilim_to_field(HERO2_INPUT_MAX_UA));
}

/* CNFG_02 with a cable's charge current, probe value 2100 mA */
static unsigned int cc_reg(enum hero2_source source)
{
	unsigned int cc_max = PROBE_CNFG_02 & MAX77854_CNFG_02_CC;
	int ua = hero2_source_charge_ua(source);

	CHECK(ua >= 0 && ua <= HERO2_CHARGE_MAX_UA, "charge %d uA", ua);
	return 0x40 | (ua ? min_u(max77854_cc_to_field(ua), cc_max) : cc_max);
}

static void test_cable(void)
{
	int drop = 0, source, i;

	/* PC port 500/800 mA, charging port 1000/1000 mA */
	CHECK(ilim_reg(HERO2_SOURCE_SDP, 0, false, &drop) == 0x0f, "sdp in");
	CHECK(ilim_reg(HERO2_SOURCE_SDP, 99999, false, &drop) == 0x0f, "sdp in");
	CHECK(cc_reg(HERO2_SOURCE_SDP) == 0x50, "sdp cc");
	CHECK(ilim_reg(HERO2_SOURCE_CDP, 0, false, &drop) == 0x1e, "cdp in");
	CHECK(cc_reg(HERO2_SOURCE_CDP) == 0x54, "cdp cc");
	/* wall charger 1000 mA, 1800 mA after two seconds; 2100 mA */
	CHECK(ilim_reg(HERO2_SOURCE_TA, 0, false, &drop) == 0x1e, "ta first");
	CHECK(ilim_reg(HERO2_SOURCE_TA, 1999, false, &drop) == 0x1e, "ta first");
	CHECK(ilim_reg(HERO2_SOURCE_TA, 2000, false, &drop) == 0x36, "ta in");
	CHECK(cc_reg(HERO2_SOURCE_TA) == 0x6a, "ta cc");
	/* unknown: as a PC port; nothing: the default; wireless: no word */
	CHECK(ilim_reg(HERO2_SOURCE_OTHER, 5000, false, &drop) == 0x0f, "other");
	CHECK(cc_reg(HERO2_SOURCE_OTHER) == 0x50, "other cc");
	CHECK(ilim_reg(HERO2_SOURCE_NONE, 5000, false, &drop) == 0x0f, "none");
	CHECK(cc_reg(HERO2_SOURCE_NONE) == 0x6a, "none cc");
	CHECK(cc_reg(HERO2_SOURCE_WIRELESS) == 0x6a, "wireless cc");
	CHECK(drop == 0, "drop without AICL");

	/* input voltage gives way: 100 mA less per poll, down to 300 mA */
	CHECK(ilim_reg(HERO2_SOURCE_TA, 5000, true, &drop) == 0x33, "aicl 1700");
	CHECK(ilim_reg(HERO2_SOURCE_TA, 5000, true, &drop) == 0x30, "aicl 1600");
	CHECK(ilim_reg(HERO2_SOURCE_TA, 5000, false, &drop) == 0x30, "aicl stays");
	for (i = 0; i < 50; i++)
		ilim_reg(HERO2_SOURCE_TA, 5000, true, &drop);
	CHECK(ilim_reg(HERO2_SOURCE_TA, 5000, true, &drop) == 0x09, "aicl floor");
	CHECK(drop == 1500000, "aicl drop %d", drop);
	drop = 0;
	for (i = 0; i < 50; i++)
		ilim_reg(HERO2_SOURCE_SDP, 5000, true, &drop);
	CHECK(ilim_reg(HERO2_SOURCE_SDP, 5000, true, &drop) == 0x09, "sdp floor");

	/* nothing above the wall charger row, whatever the arguments */
	for (source = -1; source < 8; source++) {
		for (i = 0; i < 4000; i += 500) {
			drop = 0;
			ilim_reg(source, i, i & 1, &drop);
			cc_reg(source);
		}
	}
}

static void test_fields(void)
{
	/* the values of the boot loader and of Samsung's tables */
	CHECK(max77854_cc_from_field(0x2a) == 2100000, "cc 0x2a");
	CHECK(max77854_cc_to_field(2100000) == 0x2a, "cc 2100");
	CHECK(max77854_cc_to_field(1620000) == 0x20, "cc 1620");
	CHECK(max77854_cc_to_field(1080000) == 0x15, "cc 1080");
	CHECK(max77854_cc_to_field(800000) == 0x10, "cc 800");
	CHECK(max77854_cc_to_field(9999000) == 0x3f, "cc max");
	CHECK(max77854_cv_from_field(0x18) == 4350000, "cv 0x18");
	CHECK(max77854_cv_to_field(4350000) == 0x18, "cv 4350");
	CHECK(max77854_cv_to_field(4150000) == 0x08, "cv 4150");
	CHECK(max77854_cv_to_field(3000000) == 0x00, "cv low");
	CHECK(max77854_cv_to_field(5000000) == 0x24, "cv max");
	CHECK(max77854_ilim_from_field(0x0f) == 500000, "ilim 0x0f");
	CHECK(max77854_ilim_to_field(500000) == 0x0f, "ilim 500");
	CHECK(max77854_ilim_to_field(1000000) == 0x1e, "ilim 1000");
	CHECK(max77854_ilim_to_field(1800000) == 0x36, "ilim 1800");
	CHECK(max77854_ilim_from_field(0x36) == 1800000, "ilim 0x36");
	CHECK(max77854_ilim_to_field(300000) == 0x09, "ilim 300");
	CHECK(max77854_ilim_to_field(9000000) == 0x78, "ilim max");
}

int main(void)
{
	test_fields();
	test_table();
	test_time();
	test_limit();
	test_mix();
	test_chg_temp();
	test_recharge();
	test_age();
	test_random();
	test_cable();

	if (failures) {
		printf("%d checks failed\n", failures);
		return 1;
	}

	printf("charge policy: all checks passed\n");
	return 0;
}
