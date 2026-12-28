// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Galaxy S7 (hero): the "battery" platform device
 *
 * Android looks for the supplies "ac" and "usb" below
 * /sys/devices/platform/battery.  This driver provides them, plus
 * "hero-battery" with the charger's view of the battery, from the status
 * registers of the MAX77854 MUIC and charger, which it only reads.  They are
 * polled every two seconds.  The interrupts "chgin" (charger), "chgtyp" and
 * "vbvolt" (MUIC), where the device tree has them, make the poll run at once
 * and wake the phone up: without them a cable plugged in or pulled during
 * suspend goes unnoticed until something else ends the suspend.
 *
 * It also decides when charging has to stop or slow down
 * (hero2_charge_policy.c: battery temperature, swelling, time) and asks the
 * charger driver for that.  The charger driver does not go above what the
 * boot loader programmed, so charging gets less or is as it was without this
 * driver, never more.  hero2_battery.protect=0 takes the decisions out.
 *
 * The input current limit and the charge current follow the kind of cable
 * with Samsung's values (hero2_battery.cable_current=0 leaves them as the
 * boot loader set them).  This is the one thing that lets more current in
 * than the boot loader's setting (500 mA input on this phone): up to 1800 mA
 * from a wall charger.  It does nothing with protect=0.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/mfd/max77854.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "hero2_charge_policy.h"

#define HERO2_BATTERY_POLL_MS	2000
/* Samsung's battery poll while a cable is in: battery,polling_time[0] */
#define HERO2_POLICY_PERIOD_MS	10000
/* A test temperature that nobody takes back ends by itself */
#define HERO2_TEST_TEMP_S	120
#define HERO2_CHG_TEMP_SAMPLES	4

/* Time for the cable detection and for user space to see the change */
#define HERO2_PLUG_AWAKE_MS	5000

static bool plug_irq = true;
module_param(plug_irq, bool, 0444);
MODULE_PARM_DESC(plug_irq,
		 "Use the cable interrupts and wake up on them (default on)");

static bool cable_current = true;
module_param(cable_current, bool, 0644);
MODULE_PARM_DESC(cable_current,
		 "Input and charge current by the kind of cable, up to 1800 mA input (default on)");

static bool protect = true;
module_param(protect, bool, 0644);
MODULE_PARM_DESC(protect,
		 "Stop or slow down charging by battery temperature and time (default on)");

static int cycles = -1;
module_param(cycles, int, 0644);
MODULE_PARM_DESC(cycles,
		 "Charge cycles of the battery, for the float voltage; -1: not known, charge as an old one (default)");

enum hero2_cable {
	HERO2_CABLE_NONE,
	HERO2_CABLE_USB,	/* SDP or CDP: "usb" online */
	HERO2_CABLE_AC,		/* anything else that feeds the charger: "ac" */
};

struct hero2_battery_state {
	enum hero2_cable cable;
	enum hero2_source source;
	bool aicl;		/* the input voltage gives way */
	int current_max;	/* uA, input limit the charger holds */
	int health;
	unsigned int chg_dtls;	/* what the charger is doing, DETAILS_01 */
};

struct hero2_battery {
	struct device *dev;
	struct regmap *muic;
	struct regmap *charger;
	struct power_supply *ac;
	struct power_supply *usb;
	struct power_supply *bat;
	struct delayed_work work;
	struct mutex lock;	/* state */
	struct hero2_battery_state state;
	bool awake;
	struct wakeup_source *plug_ws;

	/* charging policy */
	struct power_supply *chg_psy;
	struct power_supply *gauge;
	struct iio_channel *chg_temp;	/* next to the charger, may be NULL */
	int cc_max;		/* uA and uV the charger held at probe */
	int cv_max;
	int limit_start;	/* levels in percent, from user space */
	int limit_end;
	int ilim_probe;

	/* currents by cable, only touched by the work */
	bool by_cable;		/* the charger holds a limit of ours */
	enum hero2_source source;
	ktime_t source_time;
	int aicl_drop;		/* uA taken off the input limit */
	int cc_cable;		/* uA, 0: no limit from the cable */

	struct mutex policy_lock;	/* everything below */
	struct hero2_policy policy;
	struct hero2_policy_input in;	/* of the last step, for debugfs */
	struct hero2_policy_output out;
	ktime_t policy_time;	/* of the last step, 0: none yet */
	bool policy_now;
	bool limiting;		/* the charger holds a decision of ours */
	bool test;
	int test_temp;
	ktime_t test_until;
};

static int hero2_battery_health(unsigned int dtls00, unsigned int dtls01)
{
	/* as max77854_get_charging_health() of Samsung's charger driver */
	switch (FIELD_GET(MAX77854_DETAILS_01_BAT, dtls01)) {
	case 0x0:	/* no battery, charger suspended */
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	case 0x2:	/* battery dead */
		return POWER_SUPPLY_HEALTH_DEAD;
	case 0x5:	/* battery overvoltage */
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case 0x1:	/* fine, voltage low (prequalification) */
	case 0x3:	/* fine */
	case 0x4:	/* fine, voltage low */
		break;
	default:
		return POWER_SUPPLY_HEALTH_UNKNOWN;
	}

	if (FIELD_GET(MAX77854_DETAILS_00_CHGIN, dtls00) ==
	    MAX77854_CHGIN_DTLS_OVLO)
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;

	return POWER_SUPPLY_HEALTH_GOOD;
}

static int hero2_battery_read(struct hero2_battery *hb,
			      struct hero2_battery_state *st)
{
	unsigned int ok, mode, dtls00, dtls01, ilim, status2, chgtyp;
	bool muic_ok;
	int ret;

	ret = regmap_read(hb->charger, MAX77854_CHG_REG_INT_OK, &ok);
	if (!ret)
		ret = regmap_read(hb->charger, MAX77854_CHG_REG_DETAILS_00,
				  &dtls00);
	if (!ret)
		ret = regmap_read(hb->charger, MAX77854_CHG_REG_DETAILS_01,
				  &dtls01);
	if (!ret)
		ret = regmap_read(hb->charger, MAX77854_CHG_REG_CNFG_00, &mode);
	if (ret)
		return ret;

	/* The 5 V that the phone itself feeds to an OTG device: no charger */
	if (mode & MAX77854_CNFG_00_OTG)
		ok &= ~MAX77854_INT_OK_CHGIN;

	muic_ok = !regmap_read(hb->muic, MAX77854_MUIC_REG_STATUS2, &status2);
	chgtyp = muic_ok ? FIELD_GET(MAX77854_STATUS2_CHGTYP, status2) :
			   MAX77854_CHGTYP_NONE;

	st->health = hero2_battery_health(dtls00, dtls01);
	st->chg_dtls = FIELD_GET(MAX77854_DETAILS_01_CHG, dtls01);
	st->current_max = 0;
	st->source = HERO2_SOURCE_NONE;
	st->aicl = false;

	if (ok & MAX77854_INT_OK_CHGIN) {
		/*
		 * Wired input.  While the MUIC is still working out what is
		 * plugged in, stay with what was reported before.
		 */
		if (muic_ok && chgtyp == MAX77854_CHGTYP_NONE &&
		    (status2 & MAX77854_STATUS2_CHGDETRUN))
			return -EAGAIN;

		if (chgtyp == MAX77854_CHGTYP_USB ||
		    chgtyp == MAX77854_CHGTYP_CDP)
			st->cable = HERO2_CABLE_USB;
		else
			st->cable = HERO2_CABLE_AC;

		if (chgtyp == MAX77854_CHGTYP_USB)
			st->source = HERO2_SOURCE_SDP;
		else if (chgtyp == MAX77854_CHGTYP_CDP)
			st->source = HERO2_SOURCE_CDP;
		else if (chgtyp == MAX77854_CHGTYP_DEDICATED)
			st->source = HERO2_SOURCE_TA;
		else
			st->source = HERO2_SOURCE_OTHER;
		st->aicl = !(ok & MAX77854_INT_OK_AICL);

		ret = regmap_read(hb->charger, MAX77854_CHG_REG_CNFG_09, &ilim);
		if (ret)
			return ret;
		ilim = FIELD_GET(MAX77854_CNFG_09_CHGIN_ILIM, ilim);
		st->current_max = max77854_ilim_from_field(ilim);
	} else if (ok & MAX77854_INT_OK_WCIN) {
		/* wireless pad; 30 mA steps */
		st->cable = HERO2_CABLE_AC;
		st->source = HERO2_SOURCE_WIRELESS;

		ret = regmap_read(hb->charger, MAX77854_CHG_REG_CNFG_10, &ilim);
		if (ret)
			return ret;
		ilim &= 0x3f;
		st->current_max = ilim <= 0x3 ? 90000 : ilim * 30000;
	} else {
		st->cable = HERO2_CABLE_NONE;
	}

	return 0;
}

/*
 * A suspend takes the USB controller down, and the host sees the phone drop
 * off the bus and come back at every resume.  Samsung's kernel holds a wake
 * lock for as long as the gadget is attached to a host; do the same here,
 * where the cable type is known.
 *
 * A charger holds the phone awake while the battery is being charged or
 * waits for a temperature to charge again: the temperature and the time are
 * only looked after while this driver's work runs (Samsung's kernel wakes up
 * every 30 s for that).  Once the charger reports that it is done, or the
 * charging time is up, the phone may sleep on the charger.
 *
 * "echo disabled > power/wakeup" of this device lets go of it, for suspend
 * tests over the cable.
 */
static bool hero2_battery_hold_lost(struct hero2_battery *hb)
{
	struct wakeup_source *ws;
	bool lost;

	spin_lock_irq(&hb->dev->power.lock);
	ws = hb->dev->power.wakeup;
	lost = ws && !ws->active;
	spin_unlock_irq(&hb->dev->power.lock);

	return lost;
}

static void hero2_battery_stay_awake(struct hero2_battery *hb, bool awake)
{
	/*
	 * "enabled" after "disabled" gives the device a new wakeup source,
	 * which knows nothing of the hold: take it again then.
	 */
	if (awake == hb->awake && !(awake && hero2_battery_hold_lost(hb)))
		return;

	hb->awake = awake;
	if (awake)
		pm_stay_awake(hb->dev);
	else
		pm_relax(hb->dev);
}

/* The charge current without the policy: as at probe, or less for the cable */
static int hero2_battery_cc(struct hero2_battery *hb)
{
	return hb->cc_cable ? min(hb->cc_cable, hb->cc_max) : hb->cc_max;
}

/*
 * hero2_battery.cable_current=1: input current limit and charge current by
 * the kind of cable, as long as the protections run (protect=1 and a gauge
 * for the temperature).  Returns whether the charge current has changed.
 *
 * The values and the rules are in hero2_charge_policy.c.
 */
static bool hero2_battery_cable_current(struct hero2_battery *hb,
					const struct hero2_battery_state *st)
{
	union power_supply_propval val;
	int cc = hb->cc_cable;
	ktime_t now = ktime_get_boottime();

	/* more current only for a battery that is looked after */
	if (!cable_current || !protect || !hb->gauge) {
		if (!hb->by_cable)
			return false;

		val.intval = hb->ilim_probe;
		power_supply_set_property(hb->chg_psy,
					  POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
					  &val);
		hb->by_cable = false;
		hb->source = HERO2_SOURCE_NONE;
		hb->cc_cable = 0;
		return cc != 0;
	}

	if (st->source != hb->source || !hb->by_cable) {
		hb->source = st->source;
		hb->source_time = now;
		hb->aicl_drop = 0;
		hb->by_cable = true;
	}

	hb->cc_cable = hero2_source_charge_ua(st->source);
	/* the wireless input has a limit of its own, which is left alone */
	if (st->source == HERO2_SOURCE_WIRELESS)
		return cc != hb->cc_cable;

	val.intval = hero2_source_input_ua(st->source,
					   ktime_ms_delta(now, hb->source_time),
					   st->aicl, &hb->aicl_drop);
	/* of the last step of the policy, which runs in the same work */
	if (hb->out.input_ma)
		val.intval = min(val.intval, hb->out.input_ma * 1000);
	if (power_supply_set_property(hb->chg_psy,
				      POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
				      &val))
		dev_err_ratelimited(hb->dev, "cannot set the input limit\n");

	return cc != hb->cc_cable;
}

/* The float voltage without the policy: as at probe, or less for the age */
static int hero2_battery_cv(struct hero2_battery *hb)
{
	return min(hb->cv_max, hero2_policy_float_uv(READ_ONCE(cycles)));
}

/*
 * Ask the charger for what the policy decided; without limits: as at probe,
 * except for the float voltage, which the age of the battery always limits.
 */
static void hero2_battery_apply(struct hero2_battery *hb,
				const struct hero2_policy_output *out)
{
	union power_supply_propval val;
	bool charge = out->charge;
	int cv = hero2_battery_cv(hb);
	int ret;

	if (!charge) {
		val.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		power_supply_set_property(hb->chg_psy,
					  POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					  &val);
	}

	val.intval = hero2_battery_cc(hb);
	if (out->cc_ma)
		val.intval = min(out->cc_ma * 1000, val.intval);
	ret = power_supply_set_property(hb->chg_psy,
					POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					&val);

	val.intval = cv;
	if (out->cv_mv)
		val.intval = min(out->cv_mv * 1000, cv);
	if (power_supply_set_property(hb->chg_psy,
				      POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
				      &val))
		ret = -EIO;

	/* A limit the charger did not take: no charging rather than too much */
	if (ret && (out->cc_ma || out->cv_mv || cv < hb->cv_max)) {
		dev_err_ratelimited(hb->dev,
				    "charger refused a limit, charging off\n");
		charge = false;
	}

	val.intval = charge ? POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	ret = power_supply_set_property(hb->chg_psy,
					POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
					&val);
	if (ret)
		dev_err_ratelimited(hb->dev,
				    "cannot switch charging %s: %d\n",
				    charge ? "on" : "off", ret);
}

/* The mean of a few readings: the thermistor sits next to a switching charger */
static bool hero2_battery_chg_temp(struct hero2_battery *hb, int *temp)
{
	int i, raw, sum = 0;

	if (!hb->chg_temp)
		return false;

	for (i = 0; i < HERO2_CHG_TEMP_SAMPLES; i++) {
		if (iio_read_channel_raw(hb->chg_temp, &raw) < 0)
			return false;
		sum += raw;
	}

	return hero2_policy_chg_temp(sum / HERO2_CHG_TEMP_SAMPLES, temp);
}

static void hero2_battery_measure(struct hero2_battery *hb,
				  const struct hero2_battery_state *st,
				  ktime_t now, struct hero2_policy_input *in)
{
	union power_supply_propval val;

	in->charger = st->cable != HERO2_CABLE_NONE;
	if (!in->charger)
		return;

	if (hb->test && ktime_before(now, hb->test_until)) {
		in->temp_valid = true;
		in->temp = hb->test_temp;
	} else {
		hb->test = false;
		in->temp_valid = !power_supply_get_property(hb->gauge,
							    POWER_SUPPLY_PROP_TEMP,
							    &val);
		in->temp = in->temp_valid ? val.intval : 0;
	}

	if (!power_supply_get_property(hb->gauge,
				       POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		in->vbat_mv = val.intval / 1000;
	if (!power_supply_get_property(hb->gauge,
				       POWER_SUPPLY_PROP_CURRENT_AVG, &val))
		in->discharging = val.intval < 0;

	in->soc = power_supply_get_property(hb->gauge, POWER_SUPPLY_PROP_CAPACITY,
					    &val) ? -1 : val.intval;
	in->limit_start = READ_ONCE(hb->limit_start);
	in->limit_end = READ_ONCE(hb->limit_end);
	in->cycles = READ_ONCE(cycles);
	in->done = st->chg_dtls == MAX77854_CHG_DTLS_DONE;
	in->wall = st->source == HERO2_SOURCE_TA;
	in->chg_temp_valid = hero2_battery_chg_temp(hb, &in->chg_temp);

	/* as max77854_get_charger_state(): top-off and done are "full" */
	in->full = st->chg_dtls == MAX77854_CHG_DTLS_TOPOFF ||
		   st->chg_dtls == MAX77854_CHG_DTLS_DONE;
	in->cc_ma = hero2_battery_cc(hb) / 1000;
	in->input_ma = st->current_max / 1000;
	if (hb->in.charger && hb->policy_time)
		in->elapsed = ktime_ms_delta(now, hb->policy_time) / 1000;
}

/* Returns whether charging has to be watched, see hero2_battery_stay_awake() */
static bool hero2_battery_policy(struct hero2_battery *hb,
				 const struct hero2_battery_state *st,
				 bool now)
{
	static const struct hero2_policy_output as_found = { .charge = true };
	struct hero2_policy_input in = {};
	struct hero2_policy_output out;
	ktime_t t = ktime_get_boottime();
	bool changed;

	if (!hb->gauge)
		return false;

	guard(mutex)(&hb->policy_lock);

	if (!protect) {
		if (hb->limiting)
			dev_info(hb->dev, "charging: protection switched off\n");
		/* also when the charge current of the cable has just gone */
		if (hb->limiting || now) {
			hero2_battery_apply(hb, &as_found);
			hero2_policy_init(&hb->policy);
			hb->out = as_found;
			hb->in = in;
			hb->policy_time = 0;
			hb->limiting = false;
		}
		return false;
	}

	if (now || hb->policy_now || !hb->policy_time ||
	    ktime_ms_delta(t, hb->policy_time) >= HERO2_POLICY_PERIOD_MS) {
		hero2_battery_measure(hb, st, t, &in);
		hero2_policy_step(&hb->policy, &in, &out);
		hero2_battery_apply(hb, &out);

		changed = out.state != hb->out.state;
		if (changed && !in.charger)
			dev_info(hb->dev, "charging: %s (no charger)\n",
				 hero2_policy_state_name(out.state));
		else if (changed)
			dev_info(hb->dev, "charging: %s (%s%d C/10, %d mV)\n",
				 hero2_policy_state_name(out.state),
				 hb->test ? "test " : "", in.temp, in.vbat_mv);

		hb->in = in;
		hb->out = out;
		hb->policy_time = t;
		hb->policy_now = false;
		hb->limiting = true;
		if (changed)
			power_supply_changed(hb->bat);
	}

	return st->cable != HERO2_CABLE_NONE &&
	       (st->chg_dtls != MAX77854_CHG_DTLS_DONE ||
		hb->out.state == HERO2_POLICY_RECHARGE) &&
	       hb->out.state != HERO2_POLICY_TIMEOUT &&
	       hb->out.state != HERO2_POLICY_LIMIT;
}

static void hero2_battery_work(struct work_struct *work)
{
	struct hero2_battery *hb = container_of(to_delayed_work(work),
						struct hero2_battery, work);
	struct hero2_battery_state st, old;
	bool cable_changed = false, watch;
	static const char * const names[] = {
		[HERO2_CABLE_NONE] = "none",
		[HERO2_CABLE_USB] = "usb",
		[HERO2_CABLE_AC] = "ac",
	};

	if (!hero2_battery_read(hb, &st)) {
		mutex_lock(&hb->lock);
		old = hb->state;
		hb->state = st;
		mutex_unlock(&hb->lock);

		cable_changed = st.cable != old.cable;
		if (cable_changed || st.current_max != old.current_max) {
			dev_info(hb->dev, "input: %s, limit %d mA\n",
				 names[st.cable], st.current_max / 1000);
			power_supply_changed(hb->ac);
			power_supply_changed(hb->usb);
		}
		if (st.health != old.health)
			power_supply_changed(hb->bat);
	} else {
		/* only this work writes the state */
		st = hb->state;
	}

	if (hero2_battery_cable_current(hb, &st))
		cable_changed = true;
	watch = hero2_battery_policy(hb, &st, cable_changed);
	hero2_battery_stay_awake(hb, st.cable == HERO2_CABLE_USB || watch);

	queue_delayed_work(system_freezable_power_efficient_wq, &hb->work,
			   msecs_to_jiffies(HERO2_BATTERY_POLL_MS));
}

/* What the policy has to say comes before what the charger reports */
static int hero2_battery_policy_health(struct hero2_battery *hb, int health)
{
	switch (READ_ONCE(hb->out.state)) {
	case HERO2_POLICY_OVERHEAT:
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	case HERO2_POLICY_COLD:
		return POWER_SUPPLY_HEALTH_COLD;
	case HERO2_POLICY_TIMEOUT:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	default:
		return health;
	}
}

static int hero2_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct hero2_battery *hb = power_supply_get_drvdata(psy);
	struct hero2_battery_state st;
	bool online;

	mutex_lock(&hb->lock);
	st = hb->state;
	mutex_unlock(&hb->lock);

	if (psy->desc->type == POWER_SUPPLY_TYPE_USB)
		online = st.cable == HERO2_CABLE_USB;
	else
		online = st.cable == HERO2_CABLE_AC;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = online;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = online ? st.current_max : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		/* nothing here ever asks an adapter for more than 5 V */
		val->intval = online ? 5000000 : 0;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = hero2_battery_policy_health(hb, st.health);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(hb->limit_start);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(hb->limit_end);
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * The levels between which the battery is kept; 100 as the end is no limit.
 * They come one after the other, so their order is the policy's business.
 */
static int hero2_battery_set_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      const union power_supply_propval *val)
{
	struct hero2_battery *hb = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval > 100)
			return -EINVAL;
		WRITE_ONCE(hb->limit_start, val->intval);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100)
			return -EINVAL;
		WRITE_ONCE(hb->limit_end, val->intval);
		return 0;
	default:
		return -EINVAL;
	}
}

static int hero2_battery_property_is_writeable(struct power_supply *psy,
					       enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const enum power_supply_property hero2_input_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static const enum power_supply_property hero2_bat_props[] = {
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc hero2_ac_desc = {
	.name = "ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = hero2_input_props,
	.num_properties = ARRAY_SIZE(hero2_input_props),
	.get_property = hero2_battery_get_property,
};

static const struct power_supply_desc hero2_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = hero2_input_props,
	.num_properties = ARRAY_SIZE(hero2_input_props),
	.get_property = hero2_battery_get_property,
};

/*
 * Not "battery": the ROM's init scripts copy attributes of a supply of that
 * name to and from /efs.
 */
static const struct power_supply_desc hero2_bat_desc = {
	.name = "hero-battery",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = hero2_bat_props,
	.num_properties = ARRAY_SIZE(hero2_bat_props),
	.get_property = hero2_battery_get_property,
	.set_property = hero2_battery_set_property,
	.property_is_writeable = hero2_battery_property_is_writeable,
};

/* The regmap of the I2C device a phandle points to, once its driver has it */
static struct regmap *hero2_battery_regmap(struct device *dev, const char *prop)
{
	struct device_node *np;
	struct i2c_client *client;
	struct regmap *map;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return ERR_PTR(dev_err_probe(dev, -EINVAL, "no %s\n", prop));

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	map = dev_get_regmap(&client->dev, NULL);
	if (map && !device_link_add(dev, &client->dev,
				    DL_FLAG_AUTOREMOVE_CONSUMER))
		map = ERR_PTR(-EINVAL);
	put_device(&client->dev);

	return map ?: ERR_PTR(-EPROBE_DEFER);
}

/*
 * debugfs, directory hero2_battery: "state" shows what the policy sees and
 * decides.  "test_temp" takes a battery temperature in tenths of a degree
 * that replaces the measured one for two minutes (any value outside -400 to
 * 1000 ends that at once).  "test_time_left" can shorten the charging time
 * that is left, in seconds at 2600 mA; it cannot lengthen it.
 */
static int hero2_battery_state_show(struct seq_file *m, void *unused)
{
	struct hero2_battery *hb = m->private;
	long long left;

	guard(mutex)(&hb->policy_lock);

	left = hb->policy.budget / HERO2_TIME_STANDARD_MA;
	seq_printf(m, "protect: %d\n", protect);
	seq_printf(m, "state: %s\n", hero2_policy_state_name(hb->out.state));
	seq_printf(m, "charger: %d\n", hb->in.charger);
	if (hb->in.temp_valid)
		seq_printf(m, "temp: %d%s\n", hb->in.temp,
			   hb->test ? " (test)" : "");
	else
		seq_puts(m, "temp: none\n");
	if (hb->in.chg_temp_valid)
		seq_printf(m, "chg_temp: %d\n", hb->in.chg_temp);
	else
		seq_puts(m, "chg_temp: none\n");
	seq_printf(m, "input_limit_ma: %d\n", hb->out.input_ma);
	seq_printf(m, "vbat_mv: %d\n", hb->in.vbat_mv);
	seq_printf(m, "discharging: %d\n", hb->in.discharging);
	seq_printf(m, "full: %d\n", hb->in.full);
	seq_printf(m, "input_ma: %d\n", hb->in.input_ma);
	seq_printf(m, "charge: %d\n", hb->out.charge);
	seq_printf(m, "cc_limit_ma: %d\n", hb->out.cc_ma);
	seq_printf(m, "cv_limit_mv: %d\n", hb->out.cv_mv);
	seq_printf(m, "soc: %d\n", hb->in.soc);
	seq_printf(m, "limit: %d to %d\n", READ_ONCE(hb->limit_start),
		   READ_ONCE(hb->limit_end));
	seq_printf(m, "cycles: %d\n", READ_ONCE(cycles));
	seq_printf(m, "cv_age_mv: %d\n", hero2_battery_cv(hb) / 1000);
	seq_printf(m, "time_left_s: %lld\n", left);
	seq_printf(m, "cable_current: %d\n", cable_current);
	seq_printf(m, "source: %d\n", hb->source);
	seq_printf(m, "cc_cable_ma: %d\n", hb->cc_cable / 1000);
	seq_printf(m, "aicl_drop_ma: %d\n", hb->aicl_drop / 1000);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(hero2_battery_state);

static void hero2_battery_policy_now(struct hero2_battery *hb)
{
	hb->policy_now = true;
	mod_delayed_work(system_freezable_power_efficient_wq, &hb->work, 0);
}

static int hero2_battery_test_temp_get(void *data, u64 *val)
{
	struct hero2_battery *hb = data;

	guard(mutex)(&hb->policy_lock);
	*val = hb->test ? hb->test_temp : 9999;

	return 0;
}

static int hero2_battery_test_temp_set(void *data, u64 val)
{
	struct hero2_battery *hb = data;
	s64 temp = val;

	guard(mutex)(&hb->policy_lock);
	hb->test = temp >= -400 && temp <= 1000;
	hb->test_temp = hb->test ? temp : 0;
	hb->test_until = ktime_add_ms(ktime_get_boottime(),
				      HERO2_TEST_TEMP_S * MSEC_PER_SEC);
	hero2_battery_policy_now(hb);

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE_SIGNED(hero2_battery_test_temp_fops,
				hero2_battery_test_temp_get,
				hero2_battery_test_temp_set, "%lld\n");

static int hero2_battery_test_time_set(void *data, u64 val)
{
	struct hero2_battery *hb = data;

	if (val > HERO2_TIME_S)
		return -EINVAL;

	guard(mutex)(&hb->policy_lock);
	hb->policy.budget = min(hb->policy.budget,
				(long long)val * HERO2_TIME_STANDARD_MA);
	hero2_battery_policy_now(hb);

	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(hero2_battery_test_time_fops, NULL,
			 hero2_battery_test_time_set, "%llu\n");

static void hero2_battery_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static int hero2_battery_debugfs(struct hero2_battery *hb)
{
	struct dentry *dir = debugfs_create_dir("hero2_battery", NULL);

	debugfs_create_file("state", 0400, dir, hb, &hero2_battery_state_fops);
	debugfs_create_file_unsafe("test_temp", 0600, dir, hb,
				   &hero2_battery_test_temp_fops);
	debugfs_create_file_unsafe("test_time_left", 0200, dir, hb,
				   &hero2_battery_test_time_fops);

	return devm_add_action_or_reset(hb->dev, hero2_battery_debugfs_remove,
					dir);
}

/*
 * A cable came or went, or the MUIC knows what kind it is.  The interrupt
 * registers were read by the interrupt chips of the charger and MUIC
 * drivers; the status registers tell the rest.
 */
static irqreturn_t hero2_battery_irq(int irq, void *data)
{
	struct hero2_battery *hb = data;

	__pm_wakeup_event(hb->plug_ws, HERO2_PLUG_AWAKE_MS);
	mod_delayed_work(system_freezable_power_efficient_wq, &hb->work, 0);

	return IRQ_HANDLED;
}

static void hero2_battery_wakeup_source_unregister(void *data)
{
	wakeup_source_unregister(data);
}

static void hero2_battery_irq_wake_off(void *data)
{
	disable_irq_wake((unsigned long)data);
}

/* All three interrupts are optional, and so is waking up on them */
static int hero2_battery_irqs(struct platform_device *pdev,
			      struct hero2_battery *hb)
{
	static const char * const names[] = { "chgin", "chgtyp", "vbvolt" };
	struct device *dev = &pdev->dev;
	unsigned int i;
	int irq, ret;

	if (!plug_irq)
		return 0;

	hb->plug_ws = wakeup_source_register(dev, "hero2-battery-plug");
	if (!hb->plug_ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev,
				       hero2_battery_wakeup_source_unregister,
				       hb->plug_ws);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		irq = platform_get_irq_byname_optional(pdev, names[i]);
		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq < 0)
			continue;

		ret = devm_request_threaded_irq(dev, irq, NULL,
						hero2_battery_irq,
						IRQF_ONESHOT, names[i], hb);
		if (ret)
			return dev_err_probe(dev, ret, "cannot get %s\n",
					     names[i]);

		if (enable_irq_wake(irq))
			continue;
		ret = devm_add_action_or_reset(dev, hero2_battery_irq_wake_off,
					       (void *)(unsigned long)irq);
		if (ret)
			return ret;
	}

	return 0;
}

/* The charger driver's supply and the values the charger held at its probe */
static int hero2_battery_charger(struct hero2_battery *hb)
{
	enum power_supply_property psp;
	union power_supply_propval val;
	struct device *dev = hb->dev;
	int ret;

	hb->chg_psy = devm_power_supply_get_by_reference(dev, "hero2,charger");
	if (IS_ERR(hb->chg_psy))
		return PTR_ERR(hb->chg_psy);
	if (!hb->chg_psy)
		return -EPROBE_DEFER;

	/* -EAGAIN: the supply is there but not registered to the end yet */
	psp = POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX;
	ret = power_supply_get_property(hb->chg_psy, psp, &val);
	if (ret)
		return ret == -EAGAIN ? -EPROBE_DEFER : ret;
	hb->cc_max = val.intval;

	psp = POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX;
	ret = power_supply_get_property(hb->chg_psy, psp, &val);
	if (ret)
		return ret;
	hb->cv_max = val.intval;

	psp = POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
	ret = power_supply_get_property(hb->chg_psy, psp, &val);
	if (ret)
		return ret;
	hb->ilim_probe = val.intval;

	/* The gauge has the battery temperature: no gauge, no policy */
	if (!device_property_present(dev, "hero2,gauge")) {
		dev_warn(dev, "no hero2,gauge: charging is not looked after\n");
		return 0;
	}

	hb->gauge = devm_power_supply_get_by_reference(dev, "hero2,gauge");
	if (IS_ERR(hb->gauge))
		return PTR_ERR(hb->gauge);

	return hb->gauge ? 0 : -EPROBE_DEFER;
}

static char *hero2_battery_supplied_to[] = { "max170xx_battery" };

static int hero2_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct hero2_battery *hb;
	int ret;

	hb = devm_kzalloc(dev, sizeof(*hb), GFP_KERNEL);
	if (!hb)
		return -ENOMEM;

	hb->dev = dev;
	hb->state.health = POWER_SUPPLY_HEALTH_UNKNOWN;
	hb->out.charge = true;
	hb->limit_end = 100;
	hero2_policy_init(&hb->policy);
	ret = devm_mutex_init(dev, &hb->lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &hb->policy_lock);
	if (ret)
		return ret;

	hb->muic = hero2_battery_regmap(dev, "hero2,muic");
	if (IS_ERR(hb->muic))
		return PTR_ERR(hb->muic);

	hb->charger = hero2_battery_regmap(dev, "hero2,charger");
	if (IS_ERR(hb->charger))
		return PTR_ERR(hb->charger);

	ret = hero2_battery_charger(hb);
	if (ret)
		return ret;

	hb->chg_temp = devm_iio_channel_get(dev, "chg-temp");
	if (IS_ERR(hb->chg_temp)) {
		if (PTR_ERR(hb->chg_temp) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(hb->chg_temp),
					     "no charger temperature\n");
		hb->chg_temp = NULL;
	}

	/* -EAGAIN (cable detection running) leaves "none" for the first poll */
	ret = hero2_battery_read(hb, &hb->state);
	if (ret && ret != -EAGAIN)
		return dev_err_probe(dev, ret, "cannot read the charger\n");

	cfg.drv_data = hb;
	cfg.fwnode = dev_fwnode(dev);
	hb->bat = devm_power_supply_register(dev, &hero2_bat_desc, &cfg);
	if (IS_ERR(hb->bat))
		return PTR_ERR(hb->bat);

	cfg.supplied_to = hero2_battery_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(hero2_battery_supplied_to);
	hb->ac = devm_power_supply_register(dev, &hero2_ac_desc, &cfg);
	if (IS_ERR(hb->ac))
		return PTR_ERR(hb->ac);

	hb->usb = devm_power_supply_register(dev, &hero2_usb_desc, &cfg);
	if (IS_ERR(hb->usb))
		return PTR_ERR(hb->usb);

	dev_info(dev, "input at probe: %s, limit %d mA; charger %d mA, %d mV\n",
		 hb->state.cable == HERO2_CABLE_USB ? "usb" :
		 hb->state.cable == HERO2_CABLE_AC ? "ac" : "none",
		 hb->state.current_max / 1000, hb->cc_max / 1000,
		 hb->cv_max / 1000);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	hero2_battery_stay_awake(hb, hb->state.cable == HERO2_CABLE_USB);

	platform_set_drvdata(pdev, hb);
	ret = devm_delayed_work_autocancel(dev, &hb->work, hero2_battery_work);
	if (ret)
		return ret;

	ret = hero2_battery_debugfs(hb);
	if (ret)
		return ret;

	ret = hero2_battery_irqs(pdev, hb);
	if (ret)
		return ret;

	/* the first run decides at once: the phone may have started hot */
	queue_delayed_work(system_freezable_power_efficient_wq, &hb->work, 0);

	return 0;
}

/*
 * Nothing may ask the charger for anything after this: the charger driver's
 * shutdown, which comes later, puts the boot loader's values back.  The work
 * is disabled, not only cancelled: an interrupt could queue it again.
 */
static void hero2_battery_shutdown(struct platform_device *pdev)
{
	struct hero2_battery *hb = platform_get_drvdata(pdev);

	if (hb)
		disable_delayed_work_sync(&hb->work);
}

static const struct of_device_id hero2_battery_of_match[] = {
	{ .compatible = "hero2,battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero2_battery_of_match);

static struct platform_driver hero2_battery_driver = {
	.driver = {
		.name = "hero2-battery",
		.of_match_table = hero2_battery_of_match,
	},
	.probe = hero2_battery_probe,
	.shutdown = hero2_battery_shutdown,
};
module_platform_driver(hero2_battery_driver);

MODULE_DESCRIPTION("Galaxy S7 ac/usb supplies and charging protection");
MODULE_LICENSE("GPL");
