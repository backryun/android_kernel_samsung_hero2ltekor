// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Galaxy S7 (hero): when charging has to stop or slow down
 *
 * The decisions of Samsung's drivers/battery/sec_battery.c (SM-G935 3.18
 * kernel) that take charging back, as a function of what is measured:
 *
 *  - sec_bat_temperature_check(): off at 50 C and above until back at 45 C,
 *    off at 0 C and below until back at 5 C;
 *  - sec_bat_swelling_check(), sec_bat_swelling_fullcharged_check(): at
 *    41 C and above or 10 C and below ("swelling mode") charging stops and
 *    resumes only below 4.0 V, then with a float voltage of 4.15 V and a
 *    reduced current until the charger reports full; left between 15 C and
 *    39 C.  At 15 C and below the current is reduced until 20 C;
 *  - sec_bat_calculate_safety_time(), sec_bat_time_management(): three hours
 *    of charging at 2600 mA, longer in proportion at a lower current; off
 *    after that until the cable is pulled;
 *  - sec_bat_mix_temperature_check(): 100 mA from a wall charger while the
 *    battery has 40 C and the charger 50 C, until the battery is below 37 C;
 *  - sec_bat_check_recharge(): the charger does not start again by itself
 *    once it is done (CNFG_01), so switch it off and on when the battery has
 *    come down to the voltage for its age.
 *
 * Nothing there ever asks for more than the caller's normal values: the
 * output is "charging allowed or not" and upper limits.
 *
 * Not Samsung's: a battery level chosen by the user at which charging stops,
 * which spares the battery the time at a high voltage.
 *
 * Separate from that: the float voltage by the age of the battery
 * (sec_bat_aging_check()) and, at the end of the file, Samsung's input and
 * charge currents by the kind of cable.
 *
 * Left out: Samsung switches the buck converter off at 80 C (the phone then
 * runs from the battery; here that is the 50 C stop), stops the time while
 * the screen is on, and lowers the top-off current in swelling mode.
 */

#include "hero2_charge_policy.h"

#define HERO2_BUDGET	((long long)HERO2_TIME_S * HERO2_TIME_STANDARD_MA)
#define HERO2_RECHARGE_BUDGET \
	((long long)HERO2_RECHARGE_TIME_S * HERO2_TIME_STANDARD_MA)

/*
 * battery,age_data of the stock device tree: the more charge cycles a battery
 * has seen, the lower its float voltage.  Samsung's framework counts them.
 */
static const struct hero2_age {
	int cycles;
	int float_uv;
	int recharge_mv;
} hero2_age[] = {
	{    0, HERO2_FLOAT_MV * 1000, 4280 },
	{  200, 4325000, 4255 },
	{  250, 4312500, 4242 },
	{  300, 4287500, 4217 },
	{ 1000, 4237500, 4167 },
};

static const struct hero2_age *hero2_policy_age(int cycles)
{
	unsigned int i = sizeof(hero2_age) / sizeof(hero2_age[0]) - 1;

	if (cycles >= 0)
		while (hero2_age[i].cycles > cycles)
			i--;

	return &hero2_age[i];
}

/*
 * The float voltage for a battery with @cycles charge cycles; negative: not
 * known, which gets the voltage of an old battery.  That costs a new one some
 * capacity, while the voltage of a new battery wears out an old one and lets
 * it swell.
 */
int hero2_policy_float_uv(int cycles)
{
	return hero2_policy_age(cycles)->float_uv;
}

/* battery,chg_temp_table_adc and _data: the thermistor next to the charger */
static const struct {
	int adc;
	int temp;
} hero2_chg_temp[] = {
	{  368,  800 }, {  433,  750 }, {  509,  700 }, {  600,  650 },
	{  708,  600 }, {  779,  570 }, {  829,  550 }, {  879,  530 },
	{  972,  500 }, { 1067,  470 }, { 1132,  450 }, { 1200,  430 },
	{ 1301,  400 }, { 1412,  370 }, { 1501,  350 }, { 1583,  330 },
	{ 1710,  300 }, { 1843,  270 }, { 1937,  250 }, { 2175,  200 },
	{ 2408,  150 }, { 2634,  100 }, { 2856,   50 }, { 2944,   30 },
	{ 3066,    0 }, { 3176,  -30 }, { 3249,  -50 }, { 3316,  -70 },
	{ 3407, -100 }, { 3547, -150 }, { 3672, -200 },
};

/*
 * The temperature for a reading, straight lines between the points.  Above
 * the hottest point it is that one's; false for a cold or missing thermistor.
 */
bool hero2_policy_chg_temp(int adc, int *temp)
{
	unsigned int i, n = sizeof(hero2_chg_temp) / sizeof(hero2_chg_temp[0]);

	if (adc <= 0 || adc > hero2_chg_temp[n - 1].adc)
		return false;
	if (adc <= hero2_chg_temp[0].adc) {
		*temp = hero2_chg_temp[0].temp;
		return true;
	}

	for (i = 1; adc > hero2_chg_temp[i].adc; i++)
		;
	*temp = hero2_chg_temp[i].temp +
		(hero2_chg_temp[i].adc - adc) *
		(hero2_chg_temp[i - 1].temp - hero2_chg_temp[i].temp) /
		(hero2_chg_temp[i].adc - hero2_chg_temp[i - 1].adc);
	return true;
}

void hero2_policy_init(struct hero2_policy *p)
{
	p->zone = HERO2_ZONE_NORMAL;
	p->swelling = false;
	p->swell_charging = false;
	p->swell_cold = false;
	p->cool = false;
	p->expired = false;
	p->full = false;
	p->limited = false;
	p->mix = false;
	p->recharge = 0;
	p->no_temp = 0;
	p->discharge = 0;
	p->budget = HERO2_BUDGET;
}

/* sec_bat_temperature_check(), with battery,temp_check_count = <1> */
static void hero2_policy_zone(struct hero2_policy *p, int temp)
{
	if (temp >= HERO2_TEMP_HIGH) {
		p->zone = HERO2_ZONE_OVERHEAT;
	} else if (temp <= HERO2_TEMP_HIGH_RECOVERY &&
		   temp >= HERO2_TEMP_LOW_RECOVERY) {
		if (p->zone == HERO2_ZONE_NORMAL)
			return;
		p->zone = HERO2_ZONE_NORMAL;
		/* recovered, but not far enough for a full charge */
		if (temp >= HERO2_SWELL_HIGH_RECOVERY ||
		    temp <= HERO2_SWELL_LOW_RECOVERY) {
			p->swelling = true;
			p->swell_charging = false;
		}
	} else if (temp <= HERO2_TEMP_LOW) {
		p->zone = HERO2_ZONE_COLD;
	}
}

/* sec_bat_swelling_check() and sec_bat_swelling_fullcharged_check() */
static void hero2_policy_swelling(struct hero2_policy *p,
				  const struct hero2_policy_input *in)
{
	bool entered = false, recharge = false;
	int temp = in->temp;

	if (!p->swelling) {
		if (temp >= HERO2_SWELL_HIGH || temp <= HERO2_SWELL_LOW) {
			p->swelling = true;
			p->swell_charging = false;
			p->swell_cold = temp <= HERO2_SWELL_LOW;
			entered = true;
		} else if (temp <= HERO2_COOL) {
			p->cool = true;
		} else if (temp >= HERO2_COOL_RECOVERY) {
			p->cool = false;
		}
	}

	if (!p->swelling)
		return;

	/* without a battery voltage Samsung's code changes nothing */
	if (in->vbat_mv > 0) {
		if (temp <= HERO2_SWELL_HIGH_RECOVERY &&
		    temp >= HERO2_SWELL_LOW_RECOVERY) {
			p->swelling = false;
			p->swell_charging = false;
			p->cool = temp <= HERO2_COOL ||
				  (temp < HERO2_COOL_RECOVERY && p->swell_cold);
			p->swell_cold = false;
			return;
		}

		/*
		 * Still in swelling mode, so the temperature is in one of
		 * the two bands: the current limit follows the band it is
		 * in now.  Samsung's code keeps the one of the entry; a
		 * battery that went from hot to cold without a stop in
		 * between would keep the higher current.
		 */
		p->swell_cold = temp <= HERO2_SWELL_LOW_RECOVERY;

		if (p->swell_charging) {
			if (in->full) {
				p->swell_charging = false;
				p->budget = HERO2_BUDGET;
			}
		} else if (in->vbat_mv < HERO2_SWELL_RECHARGE_MV) {
			p->swell_charging = true;
			recharge = true;
		}
	}

	if (entered && !recharge)
		p->budget = HERO2_BUDGET;
}

/* sec_bat_mix_temperature_check(); one reading that fails changes nothing */
static void hero2_policy_mix(struct hero2_policy *p,
			     const struct hero2_policy_input *in)
{
	if (!in->wall)
		p->mix = false;
	else if (!in->temp_valid)
		return;
	else if (in->temp < HERO2_MIX_BAT_RECOVERY)
		p->mix = false;
	else if (in->temp >= HERO2_MIX_BAT && in->chg_temp_valid &&
		 in->chg_temp >= HERO2_MIX_CHG)
		p->mix = true;
}

/* sec_bat_check_recharge(): whether a charger that is done has to start again */
static bool hero2_policy_recharge(struct hero2_policy *p,
				  const struct hero2_policy_input *in)
{
	const struct hero2_age *age = hero2_policy_age(in->cycles);
	int mv = p->cool ? age->float_uv / 1000 - 150 : age->recharge_mv;

	if (!in->done || in->vbat_mv <= 0 || in->vbat_mv > mv) {
		p->recharge = 0;
		return false;
	}
	if (++p->recharge < HERO2_RECHARGE_STEPS)
		return false;

	p->recharge = 0;
	return true;
}

/*
 * The user's limit.  Without a level nothing changes.  A start at or above the
 * end does no harm: charging then goes on again right below the end.
 */
static void hero2_policy_limit(struct hero2_policy *p,
			       const struct hero2_policy_input *in)
{
	if (in->limit_end >= 100) {
		p->limited = false;
		return;
	}
	if (in->soc < 0)
		return;

	if (in->soc >= in->limit_end)
		p->limited = true;
	else if (in->soc <= in->limit_start)
		p->limited = false;
}

/*
 * sec_bat_calculate_safety_time(): the current the time is counted with is
 * the charge current, or what the input can deliver if that is less.
 */
static int hero2_policy_charge_ma(int cc_ma, int input_ma)
{
	long long input = (long long)input_ma * HERO2_INPUT_MV;
	long long charge = (long long)cc_ma * HERO2_FLOAT_MV;

	if (input > charge)
		return cc_ma;

	return (int)(input / HERO2_FLOAT_MV) * 9 / 10;
}

void hero2_policy_step(struct hero2_policy *p,
		       const struct hero2_policy_input *in,
		       struct hero2_policy_output *out)
{
	int cc_ma;

	out->state = HERO2_POLICY_NORMAL;
	out->charge = true;
	out->cc_ma = 0;
	out->cv_mv = 0;
	out->input_ma = 0;

	/* Pulling the cable ends every state, also the expired time */
	if (!in->charger) {
		hero2_policy_init(p);
		return;
	}

	hero2_policy_limit(p, in);
	hero2_policy_mix(p, in);
	if (p->mix)
		out->input_ma = HERO2_MIX_INPUT_MA;

	if (!in->temp_valid) {
		if (p->no_temp < HERO2_NO_TEMP_STEPS)
			p->no_temp++;
	} else {
		p->no_temp = 0;
		hero2_policy_zone(p, in->temp);
		if (p->zone == HERO2_ZONE_NORMAL && !p->expired) {
			hero2_policy_swelling(p, in);
		} else {
			/* not charging: Samsung's code leaves swelling mode */
			p->swelling = false;
			p->swell_charging = false;
			p->swell_cold = false;
			p->cool = false;
		}
	}

	if (p->expired) {
		out->state = HERO2_POLICY_TIMEOUT;
		out->charge = false;
	} else if (p->no_temp >= HERO2_NO_TEMP_STEPS) {
		out->state = HERO2_POLICY_NO_TEMP;
		out->charge = false;
	} else if (p->zone == HERO2_ZONE_OVERHEAT) {
		out->state = HERO2_POLICY_OVERHEAT;
		out->charge = false;
	} else if (p->zone == HERO2_ZONE_COLD) {
		out->state = HERO2_POLICY_COLD;
		out->charge = false;
	} else if (p->limited) {
		/* a charge after this one gets the whole time again */
		p->budget = HERO2_BUDGET;
		out->state = HERO2_POLICY_LIMIT;
		out->charge = false;
	} else if (p->swelling && !p->swell_charging) {
		out->state = HERO2_POLICY_SWELLING_WAIT;
		out->charge = false;
	} else if (p->swelling) {
		out->state = HERO2_POLICY_SWELLING;
		out->cc_ma = p->swell_cold ? HERO2_SWELL_LOW_MA :
					     HERO2_SWELL_HIGH_MA;
		out->cv_mv = HERO2_SWELL_FLOAT_MV;
	} else if (p->cool) {
		out->state = HERO2_POLICY_COOL;
		out->cc_ma = HERO2_SWELL_LOW_MA;
	}

	if (!out->charge)
		return;

	/*
	 * A recharge is a new charge with a time of its own, as in
	 * sec_bat_check_recharge().  The time since a step that found it full
	 * does not count: the phone may have slept for hours in between.
	 */
	if (in->full) {
		p->full = true;
		p->budget = HERO2_RECHARGE_BUDGET;
		if (hero2_policy_recharge(p, in)) {
			out->state = HERO2_POLICY_RECHARGE;
			out->charge = false;
		}
		return;
	}
	p->recharge = 0;
	if (p->full) {
		p->full = false;
		return;
	}

	if (!in->discharging) {
		p->discharge = 0;
	} else if (++p->discharge >= HERO2_DISCHARGE_STEPS) {
		p->discharge = 0;
		p->budget = HERO2_BUDGET;
		return;
	}

	cc_ma = in->cc_ma;
	if (out->cc_ma && out->cc_ma < cc_ma)
		cc_ma = out->cc_ma;

	p->budget -= (long long)in->elapsed *
		     hero2_policy_charge_ma(cc_ma, in->input_ma);
	if (p->budget <= 0) {
		p->budget = 0;
		p->expired = true;
		out->state = HERO2_POLICY_TIMEOUT;
		out->charge = false;
		out->cc_ma = 0;
		out->cv_mv = 0;
	}
}

/*
 * Currents by cable: battery,input_current_limit and
 * battery,fast_charging_current of the stock device tree, the rows USB (4),
 * USB_CDP (6) and MAINS (3) of Samsung's enum power_supply_type.  What the
 * MUIC cannot name is treated as a PC port; Samsung treats its charger
 * types 4 to 6 as wall chargers (vps_chgtyp_to_dev()).
 */
static const struct {
	int input;	/* uA */
	int charge;
} hero2_source_current[] = {
	[HERO2_SOURCE_OTHER]	= {  500000,  800000 },
	[HERO2_SOURCE_SDP]	= {  500000,  800000 },
	[HERO2_SOURCE_CDP]	= { 1000000, 1000000 },
	[HERO2_SOURCE_TA]	= { HERO2_INPUT_MAX_UA, HERO2_CHARGE_MAX_UA },
};

/*
 * A wall charger gets battery,pre_afc_input_current for the first two
 * seconds (sec_bat_set_charging_current(), sec_bat_afc_work()).
 */
#define HERO2_TA_FIRST_UA	1000000
#define HERO2_TA_FIRST_MS	2000
/* without a cable: CNFG_09 = 0x0f in max77854_chg_set_property() */
#define HERO2_NO_CABLE_UA	500000
/* REDUCE_CURRENT_STEP, MINIMUM_INPUT_CURRENT of Samsung's charger driver */
#define HERO2_AICL_STEP_UA	100000
#define HERO2_AICL_MIN_UA	300000

/*
 * The input current limit for a cable that has been there for @ms.
 * @aicl: the charger reports that the input voltage gives way.  The limit
 * then comes down by 100 mA per call, to 300 mA at the least, and stays
 * down (the caller clears @aicl_drop when the cable changes):
 * max77854_aicl_isr_work() without the interrupt.
 */
int hero2_source_input_ua(enum hero2_source source, long long ms, bool aicl,
			  int *aicl_drop)
{
	int ua;

	switch (source) {
	case HERO2_SOURCE_OTHER:
	case HERO2_SOURCE_SDP:
	case HERO2_SOURCE_CDP:
	case HERO2_SOURCE_TA:
		ua = hero2_source_current[source].input;
		break;
	default:
		return HERO2_NO_CABLE_UA;
	}

	if (source == HERO2_SOURCE_TA && ms < HERO2_TA_FIRST_MS)
		ua = HERO2_TA_FIRST_UA;

	if (aicl && ua - *aicl_drop > HERO2_AICL_MIN_UA)
		*aicl_drop += HERO2_AICL_STEP_UA;
	ua -= *aicl_drop;

	return ua < HERO2_AICL_MIN_UA ? HERO2_AICL_MIN_UA : ua;
}

/* The charge current for a cable; 0: nothing to say */
int hero2_source_charge_ua(enum hero2_source source)
{
	switch (source) {
	case HERO2_SOURCE_OTHER:
	case HERO2_SOURCE_SDP:
	case HERO2_SOURCE_CDP:
	case HERO2_SOURCE_TA:
		return hero2_source_current[source].charge;
	default:
		return 0;
	}
}

const char *hero2_policy_state_name(enum hero2_policy_state state)
{
	switch (state) {
	case HERO2_POLICY_NORMAL:
		return "normal";
	case HERO2_POLICY_COOL:
		return "cool";
	case HERO2_POLICY_SWELLING:
		return "swelling";
	case HERO2_POLICY_SWELLING_WAIT:
		return "swelling-wait";
	case HERO2_POLICY_OVERHEAT:
		return "overheat";
	case HERO2_POLICY_COLD:
		return "cold";
	case HERO2_POLICY_NO_TEMP:
		return "no-temperature";
	case HERO2_POLICY_TIMEOUT:
		return "timeout";
	case HERO2_POLICY_LIMIT:
		return "limit";
	case HERO2_POLICY_RECHARGE:
		return "recharge";
	}

	return "?";
}
