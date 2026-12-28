/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Galaxy S7 (hero): when charging has to stop or slow down
 *
 * Plain C without kernel interfaces, so that the same file builds into a
 * test program on the host (tools/testing/hero2).
 */
#ifndef HERO2_CHARGE_POLICY_H
#define HERO2_CHARGE_POLICY_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdbool.h>
#endif

/*
 * Samsung's values for this phone: the battery node of the stock device
 * tree (G935KKKU3EVG2, the same in all six board revisions) as read by
 * drivers/battery/sec_battery.c of the SM-G935 3.18 kernel.  Temperatures
 * in tenths of a degree Celsius.
 */
#define HERO2_TEMP_HIGH			500	/* temp_high_threshold_normal */
#define HERO2_TEMP_HIGH_RECOVERY	450	/* temp_high_recovery_normal */
#define HERO2_TEMP_LOW			0	/* temp_low_threshold_normal */
#define HERO2_TEMP_LOW_RECOVERY		50	/* temp_low_recovery_normal */
#define HERO2_SWELL_HIGH		410	/* swelling_high_temp_block */
#define HERO2_SWELL_HIGH_RECOVERY	390	/* swelling_high_temp_recov */
#define HERO2_SWELL_LOW			100	/* swelling_low_temp_block_2nd */
#define HERO2_SWELL_LOW_RECOVERY	150	/* swelling_low_temp_recov_2nd */
#define HERO2_COOL			150	/* swelling_low_temp_block_1st */
#define HERO2_COOL_RECOVERY		200	/* swelling_low_temp_recov_1st */
#define HERO2_SWELL_FLOAT_MV		4150	/* swelling_drop_float_voltage */
#define HERO2_SWELL_RECHARGE_MV		4000	/* swelling_{high,low}_rechg_voltage */
#define HERO2_SWELL_HIGH_MA		1620	/* swelling_high_temp_current */
#define HERO2_SWELL_LOW_MA		1080	/* swelling_low_temp_current */
#define HERO2_FLOAT_MV			4350	/* chg_float_voltage */
#define HERO2_MIX_BAT			400	/* mix_high_tbat */
#define HERO2_MIX_BAT_RECOVERY		370	/* mix_high_tbat_recov */
#define HERO2_MIX_CHG			500	/* mix_high_tchg */
#define HERO2_MIX_INPUT_MA		100	/* mix_input_limit_current */
#define HERO2_TIME_S			10800	/* expired_time */
#define HERO2_RECHARGE_TIME_S		5400	/* recharging_expired_time */
#define HERO2_TIME_STANDARD_MA		2600	/* standard_curr */
#define HERO2_INPUT_MV			5000	/* no 9 V adapters here */

/* Not Samsung's: steps without a temperature before charging stops */
#define HERO2_NO_TEMP_STEPS		3
/* recharge_check_count */
#define HERO2_RECHARGE_STEPS		2
/* sec_bat_calculate_safety_time(): discharging steps that restart the time */
#define HERO2_DISCHARGE_STEPS		5

enum hero2_policy_zone {
	HERO2_ZONE_NORMAL,
	HERO2_ZONE_OVERHEAT,
	HERO2_ZONE_COLD,
};

enum hero2_policy_state {
	HERO2_POLICY_NORMAL,
	HERO2_POLICY_COOL,		/* reduced current */
	HERO2_POLICY_SWELLING,		/* reduced current up to 4.15 V */
	HERO2_POLICY_SWELLING_WAIT,	/* off until below 4.0 V */
	HERO2_POLICY_OVERHEAT,		/* off */
	HERO2_POLICY_COLD,		/* off */
	HERO2_POLICY_NO_TEMP,		/* off */
	HERO2_POLICY_TIMEOUT,		/* off until the cable is pulled */
	HERO2_POLICY_LIMIT,		/* off at the level the user wants */
	HERO2_POLICY_RECHARGE,		/* off for one step, to start again */
};

struct hero2_policy {
	enum hero2_policy_zone zone;
	bool swelling;
	bool swell_charging;
	bool swell_cold;
	bool cool;
	bool expired;
	bool full;			/* at the last step */
	bool limited;			/* stopped at limit_end */
	bool mix;			/* battery and charger both hot */
	unsigned int recharge;		/* steps with a low voltage when done */
	unsigned int no_temp;
	unsigned int discharge;
	long long budget;		/* mA * s */
};

struct hero2_policy_input {
	bool charger;		/* an input feeds the charger */
	bool temp_valid;
	int temp;		/* tenths of a degree Celsius */
	int vbat_mv;		/* 0: not known */
	bool discharging;	/* average battery current is negative */
	bool full;		/* the charger is in top-off or done */
	int cc_ma;		/* charge current without any reduction */
	int input_ma;		/* input current limit */
	unsigned int elapsed;	/* seconds since the previous step */
	int soc;		/* battery level in percent; negative: not known */
	int limit_start;	/* charge again at this level and below */
	int limit_end;		/* stop at this level; 100: no limit */
	bool done;		/* the charger has finished */
	int cycles;		/* of the battery; negative: not known */
	bool wall;		/* the input is a wall charger */
	bool chg_temp_valid;
	int chg_temp;		/* of the charger, tenths of a degree Celsius */
};

struct hero2_policy_output {
	enum hero2_policy_state state;
	bool charge;		/* false: charging has to be off */
	int cc_ma;		/* charge current must not exceed this; 0: no limit */
	int cv_mv;		/* float voltage must not exceed this; 0: no limit */
	int input_ma;		/* input current must not exceed this; 0: no limit */
};

/* What the charger is fed from, for the currents by cable */
enum hero2_source {
	HERO2_SOURCE_NONE,
	HERO2_SOURCE_OTHER,	/* something the MUIC has no name for */
	HERO2_SOURCE_SDP,
	HERO2_SOURCE_CDP,
	HERO2_SOURCE_TA,	/* dedicated charger */
	HERO2_SOURCE_WIRELESS,
};

/* The most the currents by cable ever ask for: Samsung's wall charger row */
#define HERO2_INPUT_MAX_UA		1800000
#define HERO2_CHARGE_MAX_UA		2100000

int hero2_source_input_ua(enum hero2_source source, long long ms, bool aicl,
			  int *aicl_drop);
int hero2_source_charge_ua(enum hero2_source source);

int hero2_policy_float_uv(int cycles);
bool hero2_policy_chg_temp(int adc, int *temp);

void hero2_policy_init(struct hero2_policy *p);
void hero2_policy_step(struct hero2_policy *p,
		       const struct hero2_policy_input *in,
		       struct hero2_policy_output *out);
const char *hero2_policy_state_name(enum hero2_policy_state state);

#endif
