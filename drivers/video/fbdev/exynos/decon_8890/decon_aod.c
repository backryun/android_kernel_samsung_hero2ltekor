// SPDX-License-Identifier: GPL-2.0-only
/*
 * Always-on display of the Galaxy S7 edge (panel S6E3HF4)
 *
 * DOZE: the panel is in one of its low power modes, DECON and the link run,
 * the wake lock is held.  DOZE_SUSPEND: DECON and the link are off, the
 * panel shows its memory and the phone may sleep.
 *
 * Android stays in DOZE_SUSPEND and sends its frame of the minute there.
 * So S3CFB_WIN_CONFIG goes to DOZE for the time of one frame and back.  The
 * stock kernel drops such frames.
 *
 * Every way out goes through sleep-in and power-off of the panel, and to ON
 * through its reset and init from there.
 *
 * All state changes run under output_lock with the frame thread flushed.
 * The alarm takes no lock, it queues a work.
 */

#include <linux/alarmtimer.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/lcd.h>
#include <linux/moduleparam.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "decon.h"
#include "decon_helper.h"
#include "dsim.h"

/* a picture nobody refreshes is not left on the panel for longer */
#define AOD_FRAME_LIMIT_S	300
#define AOD_TEST_LIMIT_S	60

bool decon_aod_on;

/*
 * DOZE_SUSPEND -> DOZE.  The state is DOZE also after an error, so that
 * __decon_disable() can take everything down again.
 */
static int decon_aod_link_up(struct decon_device *decon)
{
	struct decon_mode_info psr;
	struct decon_param p;
	int ret, err;

	pm_stay_awake(decon->dev);
	exynos8890_busfreq_display_need(1);
	decon->aod.link_ups++;

	if (decon->pinctrl && decon->decon_te_on &&
	    pinctrl_select_state(decon->pinctrl, decon->decon_te_on))
		decon_err("failed to turn on Decon_TE\n");

	ret = dsim_link_up(decon->dsim, false);

	decon_to_init_param(decon, &p);
	err = decon_reg_init(decon->id, decon->pdata->out_idx, &p);

	decon->state = DECON_STATE_DOZE;

	decon_to_psr_info(decon, &psr);
	decon_reg_set_int(decon->id, &psr, 1);

	return ret ? ret : err;
}

/* DOZE -> DOZE_SUSPEND */
static void decon_aod_link_down(struct decon_device *decon)
{
	/* DSIM still has the last lines when DECON is through with a frame */
	usleep_range(1000, 1100);
	decon_stop(decon, DECON_STATE_DOZE_SUSPEND);
	decon->aod.link_downs++;
}

static void decon_aod_start_alarm(struct decon_device *decon)
{
	alarm_start_relative(&decon->aod.alarm, ktime_set(AOD_FRAME_LIMIT_S, 0));
}

/* the panel into the chosen mode; from ON, or from DOZE with another mode */
static int decon_aod_enter(struct decon_device *decon)
{
	struct dsim_device *dsim = decon->dsim;
	bool picture = !decon->req_display_on;
	struct decon_mode_info psr;
	int ret;

	/* the panel's memory gets its frame to the end; fb0 is sent all the time */
	if (decon->state == DECON_STATE_ON && !decon->fb_refresh) {
		decon_to_psr_info(decon, &psr);
		decon_reg_wait_update_done_and_mask(decon->id, &psr,
						    SHADOW_UPDATE_TIMEOUT);
		decon_reg_wait_linecnt_is_zero_timeout(decon->id,
						       decon->pdata->out_idx,
						       35 * 1000);
	}

	decon->state = DECON_STATE_DOZE;
	ret = call_panel_ops(dsim, enteralpm, dsim);
	if (ret)
		return ret;
	decon_info("decon: AOD, panel mode %u\n", dsim->priv.curr_alpm_mode);

	/*
	 * The display is off now.  With no frame since the last reset it
	 * comes on with the first one.  Otherwise nothing would switch it
	 * on (the stock kernel forgets this case): show what is in the
	 * panel's memory, after the pause of stock's "alpm" node.
	 */
	if (picture) {
		usleep_range(17000, 18000);
		decon->req_display_on = true;
		ret = decon_panel_display_on(decon);
	}

	return ret;
}

/* ON or DOZE_SUSPEND -> DOZE in the chosen mode; OFF if that fails */
static int decon_aod_doze(struct decon_device *decon)
{
	struct panel_private *panel = &decon->dsim->priv;
	int ret = 0;

	if (decon->state == DECON_STATE_DOZE_SUSPEND)
		ret = decon_aod_link_up(decon);
	if (!ret && (decon->state != DECON_STATE_DOZE ||
		     panel->curr_alpm_mode != panel->alpm_mode))
		ret = decon_aod_enter(decon);
	if (ret) {
		decon_aod_fail(decon, ret);
		__decon_disable(decon);
	}

	return ret;
}

/* also from the frame thread, which must not take output_lock */
void decon_aod_fail(struct decon_device *decon, int err)
{
	decon_err("decon: AOD failed (%d), screen off\n", err);
	decon->aod.errors++;
	decon->aod.failed = true;
	queue_work(system_freezable_wq, &decon->aod.off_work);
}

static void decon_aod_end_test(struct decon_device *decon)
{
	struct decon_aod *aod = &decon->aod;

	if (!aod->test)
		return;

	aod->test = false;
	aod->test_te = decon->vsync_info.te_count - aod->test_te;
	aod->test_time = ktime_sub(ktime_get(), aod->test_time);
	decon_deactivate_vsync(decon);
}

/* first half of the way to OFF */
void decon_aod_leave(struct decon_device *decon)
{
	if (!decon_in_aod(decon))
		return;

	alarm_cancel(&decon->aod.alarm);
	decon_aod_end_test(decon);

	/*
	 * Sleep-in needs the link (the stock kernel returns early here and
	 * leaves the panel lit).  The supplies go off with or without it.
	 */
	if (decon->state == DECON_STATE_DOZE_SUSPEND)
		decon_aod_link_up(decon);
}

/* S3CFB_POWER_MODE with DECON_POWER_MODE_DOZE or _DOZE_SUSPEND */
void decon_aod_power_mode(struct decon_device *decon, u32 mode)
{
	bool suspend = mode == DECON_POWER_MODE_DOZE_SUSPEND;

	mutex_lock(&decon->output_lock);

	if (!decon_aod_on)
		goto out;
	if (decon->ignore_vsync || !dsim_panel_has_alpm(decon->dsim)) {
		decon_info("decon: no AOD with this panel\n");
		goto out;
	}

	kthread_flush_worker(&decon->update_regs_worker);
	decon_aod_end_test(decon);

	if (decon->aod.failed) {
		__decon_disable(decon);
		goto out;
	}

	if (suspend && decon->state == DECON_STATE_DOZE_SUSPEND)
		goto out;

	/* the composer unblanks first, but not after the time limit */
	if (decon->state == DECON_STATE_OFF && __decon_enable(decon))
		goto out;
	if (decon_aod_doze(decon))
		goto out;

	if (suspend) {
		decon_aod_link_down(decon);
		decon_aod_start_alarm(decon);
	} else {
		alarm_cancel(&decon->aod.alarm);
	}
out:
	mutex_unlock(&decon->output_lock);
}

/*
 * Around a frame of the composer, with output_lock held.  True: the display
 * was in DOZE_SUSPEND and is in DOZE now, decon_aod_frame_end() has to
 * follow.
 */
bool decon_aod_frame_begin(struct decon_device *decon)
{
	if (decon->state != DECON_STATE_DOZE_SUSPEND)
		return false;

	decon->aod.frame_begin = ktime_get();
	decon->aod.sent = false;

	return !decon_aod_doze(decon);
}

void decon_aod_frame_end(struct decon_device *decon)
{
	struct decon_aod *aod = &decon->aod;

	/* returns when the frame is in the panel's memory */
	kthread_flush_worker(&decon->update_regs_worker);

	if (aod->failed) {
		__decon_disable(decon);
		return;
	}

	decon_aod_link_down(decon);
	if (!aod->sent)
		return;

	decon_aod_start_alarm(decon);
	aod->frames++;
	aod->frame_max_us = max(aod->frame_max_us,
				ktime_us_delta(ktime_get(), aod->frame_begin));
}

/* no new frame for AOD_FRAME_LIMIT_S; wakes the phone from sleep, too */
static void decon_aod_alarm(struct alarm *alarm, ktime_t now)
{
	struct decon_device *decon = container_of(alarm, struct decon_device,
						  aod.alarm);

	/*
	 * Awake until the work has run.  Freezable: it needs the PMIC's
	 * I2C bus, which is resumed before the freezer lets go.
	 */
	pm_stay_awake(decon->dev);
	queue_work(system_freezable_wq, &decon->aod.off_work);
}

static void decon_aod_off_work(struct work_struct *work)
{
	struct decon_device *decon = container_of(work, struct decon_device,
						  aod.off_work);
	struct decon_aod *aod = &decon->aod;

	mutex_lock(&decon->output_lock);
	kthread_flush_worker(&decon->update_regs_worker);

	/* a frame or another state may have come first */
	if (aod->failed && decon_in_aod(decon)) {
		__decon_disable(decon);
	} else if (decon->state == DECON_STATE_DOZE_SUSPEND &&
		   alarm_expires_remaining(&aod->alarm) <= 0) {
		decon_warn("decon: no AOD frame for %d s, screen off\n",
			   AOD_FRAME_LIMIT_S);
		__decon_disable(decon);
	}

	/* the alarm's; with the display on it is the display's */
	if (!decon_is_on(decon))
		pm_relax(decon->dev);
	mutex_unlock(&decon->output_lock);
}

/*
 * The sysmmus are off in system sleep, so DECON must not run then.  The
 * wake lock is no help when somebody writes to /sys/power/state directly.
 * Nothing else runs any more that could change the state.
 */
int decon_aod_pm_suspend(struct device *dev)
{
	struct decon_device *decon = dev_get_drvdata(dev);

	if (decon && (decon->state == DECON_STATE_DOZE ||
		      (decon->state == DECON_STATE_DOZE_SUSPEND &&
		       work_pending(&decon->aod.off_work))))
		return -EBUSY;

	return 0;
}

/* stock's node and numbers: ALPM and HLPM with 2 nit, ALPM and HLPM with 40 */
static ssize_t alpm_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct panel_private *panel = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", panel->alpm_mode);
}

static ssize_t alpm_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct panel_private *panel = dev_get_drvdata(dev);
	struct dsim_device *dsim = container_of(panel, struct dsim_device, priv);
	struct decon_device *decon = dsim->decon;
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	if (mode < 1 || mode > 4)
		return -EINVAL;

	/* in DOZE_SUSPEND the next frame brings the new mode along */
	mutex_lock(&decon->output_lock);
	kthread_flush_worker(&decon->update_regs_worker);
	panel->alpm_mode = mode;
	if (decon->state == DECON_STATE_DOZE)
		ret = decon_aod_doze(decon);
	mutex_unlock(&decon->output_lock);

	return ret ? -EIO : count;
}
static DEVICE_ATTR_RW(alpm);

static void decon_aod_test_work(struct work_struct *work)
{
	struct decon_device *decon = container_of(to_delayed_work(work),
						  struct decon_device,
						  aod.test_work);

	mutex_lock(&decon->output_lock);
	if (decon->aod.test)
		__decon_enable(decon);
	mutex_unlock(&decon->output_lock);
}

static int decon_aod_start_test(struct decon_device *decon, unsigned int seconds,
				bool suspend)
{
	struct decon_aod *aod = &decon->aod;

	if (!decon_aod_on)
		return -EPERM;

	kthread_flush_worker(&decon->update_regs_worker);

	if (decon->ignore_vsync || !dsim_panel_has_alpm(decon->dsim))
		return -ENODEV;
	if (aod->failed)
		return -EIO;
	/* only from a picture that can be shown again after the test */
	if (decon->state != DECON_STATE_ON || decon->req_display_on ||
	    (!decon->fb_refresh && !aod->last))
		return -EBUSY;

	if (decon_aod_doze(decon))
		return -EIO;

	aod->test = true;
	aod->test_te = decon->vsync_info.te_count;
	aod->test_time = ktime_get();
	decon_activate_vsync(decon);
	if (suspend) {
		decon_aod_link_down(decon);
		decon_aod_start_alarm(decon);
	}
	mod_delayed_work(system_freezable_wq, &aod->test_work, seconds * HZ);

	return 0;
}

/* "SECONDS": DOZE, "SECONDS suspend": DOZE_SUSPEND; mode from "alpm" */
static ssize_t decon_aod_test_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct decon_device *decon = file->private_data;
	char buf[32], how[8] = "";
	unsigned int seconds;
	int ret;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	if (sscanf(buf, "%u %7s", &seconds, how) < 1 ||
	    (how[0] && strcmp(how, "suspend")) ||
	    !seconds || seconds > AOD_TEST_LIMIT_S)
		return -EINVAL;

	mutex_lock(&decon->output_lock);
	ret = decon_aod_start_test(decon, seconds, how[0]);
	mutex_unlock(&decon->output_lock);

	return ret ? ret : count;
}

static const struct file_operations decon_aod_test_fops = {
	.owner	= THIS_MODULE,
	.open	= simple_open,
	.write	= decon_aod_test_write,
	.llseek	= noop_llseek,
};

static int decon_aod_state_show(struct seq_file *s, void *unused)
{
	static const char * const names[] = {
		[DECON_STATE_INIT] = "INIT",
		[DECON_STATE_ON] = "ON",
		[DECON_STATE_OFF] = "OFF",
		[DECON_STATE_DOZE] = "DOZE",
		[DECON_STATE_DOZE_SUSPEND] = "DOZE_SUSPEND",
	};
	struct decon_device *decon = s->private;
	struct panel_private *panel = &decon->dsim->priv;
	struct decon_aod *aod = &decon->aod;
	unsigned int te;
	ktime_t time;

	mutex_lock(&decon->output_lock);
	kthread_flush_worker(&decon->update_regs_worker);

	te = aod->test_te;
	time = aod->test_time;
	if (aod->test) {
		te = decon->vsync_info.te_count - aod->test_te;
		time = ktime_sub(ktime_get(), aod->test_time);
	}

	seq_printf(s, "aod %d supported %d\n", decon_aod_on,
		   dsim_panel_has_alpm(decon->dsim));
	seq_printf(s, "state %s\n", names[decon->state]);
	seq_printf(s, "mode %u, in the panel %u\n", panel->alpm_mode,
		   panel->curr_alpm_mode);
	seq_printf(s, "frames in DOZE_SUSPEND %u, longest %lld us\n",
		   aod->frames, aod->frame_max_us);
	seq_printf(s, "link up %u down %u\n", aod->link_ups, aod->link_downs);
	seq_printf(s, "errors %u, failed %d\n", aod->errors, aod->failed);
	seq_printf(s, "test %s: %u TE interrupts in %lld ms\n",
		   aod->test ? "running" : "ended", te, ktime_to_ms(time));

	mutex_unlock(&decon->output_lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(decon_aod_state);

/*
 * "aod=0" ends AOD first.  Dark, as Android takes the screen for off then
 * and would leave a normal picture on; after a test back to the picture.
 */
static int decon_aod_param_set(const char *val, const struct kernel_param *kp)
{
	struct decon_device *decon = decon_f_drvdata;
	int ret;

	/* on the kernel command line, before the probe */
	if (!decon)
		return param_set_bool(val, kp);

	mutex_lock(&decon->output_lock);
	kthread_flush_worker(&decon->update_regs_worker);
	ret = param_set_bool(val, kp);
	if (!decon_aod_on && decon_in_aod(decon)) {
		if (decon->aod.test)
			__decon_enable(decon);
		else
			__decon_disable(decon);
	}
	mutex_unlock(&decon->output_lock);

	return ret;
}

static const struct kernel_param_ops decon_aod_param_ops = {
	.set = decon_aod_param_set,
	.get = param_get_bool,
};
module_param_cb(aod, &decon_aod_param_ops, &decon_aod_on, 0600);
MODULE_PARM_DESC(aod, "Low power modes of the panel for the always-on display (default off)");

void decon_aod_init(struct decon_device *decon)
{
	alarm_init(&decon->aod.alarm, ALARM_BOOTTIME, decon_aod_alarm);
	INIT_WORK(&decon->aod.off_work, decon_aod_off_work);
	INIT_DELAYED_WORK(&decon->aod.test_work, decon_aod_test_work);
}

void decon_aod_register(struct decon_device *decon)
{
	if (device_create_file(&decon->dsim->lcd->dev, &dev_attr_alpm))
		decon_warn("decon: no alpm node\n");

	debugfs_create_file("aod_test", 0200, decon->debug_root, decon,
			    &decon_aod_test_fops);
	debugfs_create_file("aod_state", 0400, decon->debug_root, decon,
			    &decon_aod_state_fops);
}
