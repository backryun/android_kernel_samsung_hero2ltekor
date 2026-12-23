// SPDX-License-Identifier: GPL-2.0
/*
 * HERO2: test hook for bringing up the ISP core on this kernel (not
 * Samsung's code). Root only, in debugfs, nothing runs unless written:
 *
 * /sys/kernel/debug/exynos-fimc-is2/cam_level
 *	read:	the ECT's dvfs_cam levels for this unit, the rails as read,
 *		the level they allow and what it means for every clock
 *	"lower": if any dvfs_cam clock of CMU_TOP is faster than that
 *		level, move them all to it (fimc-is-cam-level.c); else
 *		nothing changes
 *
 * /sys/kernel/debug/exynos-fimc-is2/isp_boot
 *	"boot":	power the ISP chain (runtime PM: domains, sysmmus, clocks),
 *		load the firmware into its memory, set BBOAR, open the ISP
 *		core's interrupt controller through the secure monitor, power
 *		the ISP core (A5) and wait for its first message ("IS Version");
 *		then HIC_POWER_DOWN, the A5 off, the chain powered down and the
 *		firmware memory freed. No sensor, companion or OIS is powered
 *		and no supply is switched.
 *	"log":	the same, with the firmware's own log printed before the
 *		power down
 *	read:	the result of the last run
 *
 * The boot is refused unless the dvfs_cam clocks are at the level the rail
 * allows (cam_level), the rear module's calibration was read before (cat
 * /sys/class/camera/rear/rear_camfw: otherwise the firmware selection
 * would read the F-ROM itself, with its supplies) and nothing of the
 * camera is open.
 *
 * /sys/kernel/debug/exynos-fimc-is2/dphy
 *	"test":	the D-PHYs of the four sensor interfaces (CSIS0..3), one
 *		after the other, through the path a camera open takes: the
 *		interface's resource is taken (runtime resume of its device,
 *		csi_s_power(), the generic PHY on) and given back (PHY off).
 *		The PHY's isolation bit (PMU) and reset bit (CAM0/CAM1 system
 *		register), and the display's reset bit (DISP0 system
 *		register), are read before, while on and after, each system
 *		register only while its power domain is on. Register addresses
 *		are Samsung's (device tree phy_cam0_csi, phy_cam1_csi,
 *		phy_m4s4_dsi), not the PHY driver's. No supply is switched.
 *	read:	the result of the last run
 *
 * /sys/kernel/debug/exynos-fimc-is2/module_power
 *	"rear [ms]", "front [ms]": the module's normal power sequence on,
 *		held ms milliseconds (default 1000, at most 5000), then off,
 *		through the path a camera open and close take for the module
 *		behind the companion chip (rear IMX260, front S5K4E6): the
 *		preprocessor's resource, Samsung's companion core voltage
 *		choice, the module's on sequence; then the off sequence. Every
 *		camera module rail is reported before, while on and after
 *		(regulator state and voltage as the PMIC registers say). No
 *		master clock, no firmware, no sensor or companion register
 *		access, no D-PHY.
 *	read:	the result of the last run
 *
 * /sys/kernel/debug/exynos-fimc-is2/companion
 *	"rear [ms]", "front [ms]": the first part of a camera open through
 *		the companion chip, without the ISP core and without a stream:
 *		the module's master clocks (26 MHz from OSCCLK to the sensor and
 *		to the companion) and its normal power sequence, then Samsung's
 *		firmware selection (from the calibration data read before) and
 *		the companion's firmware, calibration and setfiles over its SPI
 *		port, its signature and version read over its I2C port and, the
 *		first time, its power bin; held ms milliseconds (default 0, at
 *		most 5000), then the off sequence and the master clocks off.
 *		Both modules go through the companion (rear IMX260, front
 *		S5K4E6 on the companion's second input). Not touched: the OIS
 *		controller and its bus, the ISP core, the D-PHY, the F-ROM and
 *		the EEPROM (calibration must have been read before through
 *		rear_camfw and front_camfw).
 *	read:	the result of the last run
 *
 * All of them are refused unless the dvfs_cam clocks are at the level the
 * rail allows and nothing of the camera is open; while one runs, no camera
 * open is let in.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel_stat.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#include "fimc-is-core.h"
#include "fimc-is-hw.h"
#include "fimc-is-regs.h"
#include "fimc-is-interface.h"
#include "fimc-is-resourcemgr.h"
#include "fimc-is-sec-define.h"
#include "fimc-is-cam-level.h"
#include "fimc-is-device-csi.h"
#include "fimc-is-device-preprocessor.h"
#include "fimc-is-supply.h"
#include "fimc-is-vender-specific.h"
#include "fimc-is-companion.h"
#include "fimc-is-i2c.h"
#include "fimc-is-isp-test.h"

static struct fimc_is_core *isp_test_core;
static DEFINE_MUTEX(isp_test_lock);
static char isp_test_result[160] = "not run";

/*
 * A test runs alone: only while nothing of the camera is in use, and no
 * camera open is let in until it is over (fimc_is_resource_open() looks at
 * isp_test_task). Called with isp_test_lock held.
 */
static int isp_test_begin(struct fimc_is_core *core, char *result, size_t len)
{
	/*
	 * The task first, then the count. Not seen: an open that got past
	 * fimc_is_resource_open() just before and has not taken a resource
	 * yet. Run the tests while no camera is being opened.
	 */
	WRITE_ONCE(core->isp_test_task, current);
	smp_mb();
	if (!atomic_read(&core->rsccount))
		return 0;

	WRITE_ONCE(core->isp_test_task, NULL);
	snprintf(result, len, "refused: camera resources in use (%d)",
		 atomic_read(&core->rsccount));
	return -EBUSY;
}

static void isp_test_end(struct fimc_is_core *core)
{
	WRITE_ONCE(core->isp_test_task, NULL);
}

static int fimc_is_isp_boot(struct fimc_is_core *core, bool log)
{
	struct device *dev = &core->pdev->dev;
	struct fimc_is_interface *itf = &core->interface;
	struct fimc_is_resourcemgr *rm = &core->resourcemgr;
	struct fimc_is_from_info *finfo = NULL;
	unsigned int irqs_before, irqs_fw, irqs_after;
	s64 us_power, us_fw = -1;
	ktime_t t0;
	int ret, ret_fw, ret_put;

	fimc_is_sec_get_sysfs_finfo(&finfo);
	if (!finfo || !finfo->is_caldata_read) {
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "refused: read /sys/class/camera/rear/rear_camfw first");
		return -EAGAIN;
	}
	if (atomic_read(&core->rsccount)) {
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "refused: camera resources in use (%d)",
			 atomic_read(&core->rsccount));
		return -EBUSY;
	}
	ret = fimc_is_cam_level_check(dev);
	if (ret) {
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "refused: dvfs_cam clocks not at the level the rail allows (%d), see cam_level",
			 ret);
		return ret;
	}

	dev_info(dev, "isp boot: start (position %u, firmware %s)\n",
		 core->current_position, finfo->load_fw_name);
	fimc_is_ischain_a5_state("before the test");
	irqs_before = kstat_irqs_usr(core->irq);

	t0 = ktime_get();
	ret = fimc_is_resource_get(rm, RESOURCE_TYPE_ISCHAIN);
	us_power = ktime_us_delta(ktime_get(), t0);
	if (ret) {
		fimc_is_ischain_a5_state("after the failed start");
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "start failed (%d) after %lld us", ret, us_power);
		dev_err(dev, "isp boot: %s\n", isp_test_result);
		return ret;
	}
	dev_info(dev, "isp boot: chain powered, A5 on after %lld us; waiting for the firmware\n",
		 us_power);

	ret_fw = fimc_is_interface_wait_fw_start(itf);
	irqs_fw = kstat_irqs_usr(core->irq);
	if (!ret_fw) {
		us_fw = ktime_us_delta(ktime_get(), t0) - us_power;
		/* the A5 power-on is the last step of the start */
		dev_info(dev, "isp boot: firmware answered, %lld us after the start returned, ISP interrupts %u -> %u\n",
			 us_fw, irqs_before, irqs_fw);
	} else {
		/*
		 * Is it the interrupt path or the firmware? INTMSR1 shows
		 * whether the firmware raised its interrupt at all.
		 */
		dev_err(dev, "isp boot: no message from the firmware (%d): INTMSR1 %#x ISSR6 %#x ISSR10 %#x, ISP interrupts %u -> %u\n",
			ret_fw, readl(itf->regs + INTMSR1),
			readl(itf->regs + ISSR6), readl(itf->regs + ISSR10),
			irqs_before, irqs_fw);
	}

	if (log)
		fimc_is_hw_logdump(itf);

	ret_put = fimc_is_resource_put(rm, RESOURCE_TYPE_ISCHAIN);
	irqs_after = kstat_irqs_usr(core->irq);
	fimc_is_ischain_a5_state("after the test");

	if (ret_fw)
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "no firmware message (%d); power down %d; interrupts %u -> %u -> %u",
			 ret_fw, ret_put, irqs_before, irqs_fw, irqs_after);
	else
		snprintf(isp_test_result, sizeof(isp_test_result),
			 "firmware answered (%lld us after the start); power down %d; interrupts %u -> %u -> %u",
			 us_fw, ret_put, irqs_before, irqs_fw, irqs_after);
	dev_info(dev, "isp boot: %s\n", isp_test_result);

	return ret_fw ?: ret_put;
}

/* ---- D-PHY test ---- */

static char dphy_test_result[160] = "not run";

struct dphy_test {
	u32 sensor;		/* sensor interface (resource type) */
	const char *name;
	unsigned int pmu;	/* PMU register with the isolation bit */
	const char *sysreg;	/* system register with the reset bit */
	unsigned int domain;	/* PMU offset of that block's power domain */
	unsigned int reg;
	unsigned int bit;
	bool coupled;		/* isolation bit shared with DSIM0 */
};

/* Samsung's device tree: phy_cam0_csi (isolation 0x70c 0x734, reset bits
 * 1 0 at 0x144f1040), phy_cam1_csi (0x714 0x718, 1 0 at 0x145f1050) */
static const struct dphy_test dphy_tests[] = {
	{ RESOURCE_TYPE_SENSOR0, "CSIS0", 0x070c,
	  "samsung,exynos8890-cam0-sysreg", 0x4020, 0x1040, 1, true },
	{ RESOURCE_TYPE_SENSOR2, "CSIS1", 0x0734,
	  "samsung,exynos8890-cam0-sysreg", 0x4020, 0x1040, 0, false },
	{ RESOURCE_TYPE_SENSOR1, "CSIS2", 0x0714,
	  "samsung,exynos8890-cam1-sysreg", 0x40a0, 0x1050, 1, false },
	{ RESOURCE_TYPE_SENSOR3, "CSIS3", 0x0718,
	  "samsung,exynos8890-cam1-sysreg", 0x40a0, 0x1050, 0, false },
};

/* phy_m4s4_dsi: DSIM0 reset bit 2 at 0x13a6100c; DISP0 domain */
#define DPHY_DISP0_DOMAIN	0x4080
#define DPHY_DSIM0_RESET	0x100c

struct dphy_state {
	unsigned int iso;	/* the PMU register */
	int reset;		/* 0/1, -1: power domain off or unreadable */
	int dsim;		/* the display's reset bit, the same */
};

static int dphy_sysreg_bit(const char *compat, unsigned int domain,
			   unsigned int reg, unsigned int bit)
{
	struct regmap *map;
	unsigned int st, val;

	/* never touch a system register whose block is off */
	if (fimc_is_pmu_read(domain + 4, &st) || (st & 0xf) != 0xf)
		return -1;

	map = syscon_regmap_lookup_by_compatible(compat);
	if (IS_ERR(map) || regmap_read(map, reg, &val))
		return -1;

	return !!(val & BIT(bit));
}

static void dphy_read(const struct dphy_test *t, struct dphy_state *st)
{
	if (fimc_is_pmu_read(t->pmu, &st->iso))
		st->iso = ~0U;
	st->reset = dphy_sysreg_bit(t->sysreg, t->domain, t->reg, t->bit);
	st->dsim = dphy_sysreg_bit("samsung,exynos8890-disp0-sysreg",
				   DPHY_DISP0_DOMAIN, DPHY_DSIM0_RESET, 2);
}

static bool dphy_test_one(struct fimc_is_core *core, const struct dphy_test *t)
{
	struct device *dev = &core->pdev->dev;
	struct fimc_is_resourcemgr *rm = &core->resourcemgr;
	struct fimc_is_device_sensor *sensor = &core->sensor[t->sensor];
	struct fimc_is_device_csi *csi = NULL;
	struct dphy_state b = { }, on = { }, off = { };
	char why[160] = "";
	int ret, ret_put = 0;

#define DPHY_WHY(...) \
	scnprintf(why + strlen(why), sizeof(why) - strlen(why), "; " __VA_ARGS__)

	if (sensor->subdev_csi)
		csi = v4l2_get_subdevdata(sensor->subdev_csi);
	if (!csi || !csi->phy) {
		dev_err(dev, "dphy test: %s (sensor %u): FAIL (no sensor interface or no D-PHY)\n",
			t->name, t->sensor);
		return false;
	}

	ret = fimc_is_resource_open(rm, t->sensor, NULL);
	if (ret) {
		dev_err(dev, "dphy test: %s (sensor %u): FAIL (interface not probed: %d)\n",
			t->name, t->sensor, ret);
		return false;
	}

	dphy_read(t, &b);
	ret = fimc_is_resource_get(rm, t->sensor);
	dphy_read(t, &on);
	if (!ret)
		ret_put = fimc_is_resource_put(rm, t->sensor);
	dphy_read(t, &off);

	if (ret)
		DPHY_WHY("taking the interface failed (%d)", ret);
	if (ret_put)
		DPHY_WHY("giving it back failed (%d)", ret_put);
	if (on.iso == ~0U || !(on.iso & 1))
		DPHY_WHY("isolation not bypassed while on");
	if (on.reset != 1)
		DPHY_WHY("reset not released while on");
	if (off.reset != 0)
		DPHY_WHY("reset not asserted after");
	if (t->coupled && b.dsim == 1 && !(off.iso & 1))
		DPHY_WHY("isolation set under the running display");
	if (t->coupled && b.dsim == 0 && (off.iso & 1))
		DPHY_WHY("isolation left bypassed with the display off");
	if (b.dsim != off.dsim || b.dsim != on.dsim)
		DPHY_WHY("display PHY reset changed");

	dev_info(dev, "dphy test: %s (sensor %u, %s): before iso %#x reset %d dsim %d; on iso %#x reset %d dsim %d; after iso %#x reset %d dsim %d: %s%s%s\n",
		 t->name, t->sensor, dev_name(&csi->phy->dev),
		 b.iso, b.reset, b.dsim, on.iso, on.reset, on.dsim,
		 off.iso, off.reset, off.dsim,
		 why[0] ? "FAIL (" : "PASS", why[0] ? why + 2 : "",
		 why[0] ? ")" : "");

	return !why[0];
#undef DPHY_WHY
}

static int fimc_is_dphy_test(struct fimc_is_core *core)
{
	struct device *dev = &core->pdev->dev;
	int i, ret, passed = 0;

	if (atomic_read(&core->rsccount)) {
		snprintf(dphy_test_result, sizeof(dphy_test_result),
			 "refused: camera resources in use (%d)",
			 atomic_read(&core->rsccount));
		return -EBUSY;
	}
	ret = fimc_is_cam_level_check(dev);
	if (ret) {
		snprintf(dphy_test_result, sizeof(dphy_test_result),
			 "refused: dvfs_cam clocks not at the level the rail allows (%d), see cam_level",
			 ret);
		return ret;
	}

	dev_info(dev, "dphy test: start\n");
	for (i = 0; i < ARRAY_SIZE(dphy_tests); i++)
		passed += dphy_test_one(core, &dphy_tests[i]);

	snprintf(dphy_test_result, sizeof(dphy_test_result), "%s (%d of %zu PHYs passed)",
		 passed == ARRAY_SIZE(dphy_tests) ? "PASS" : "FAIL", passed,
		 ARRAY_SIZE(dphy_tests));
	dev_info(dev, "dphy test: %s\n", dphy_test_result);

	return passed == ARRAY_SIZE(dphy_tests) ? 0 : -EIO;
}

static int dphy_show(struct seq_file *s, void *unused)
{
	mutex_lock(&isp_test_lock);
	seq_printf(s, "%s\n", dphy_test_result);
	mutex_unlock(&isp_test_lock);

	return 0;
}

static int dphy_open(struct inode *inode, struct file *file)
{
	return single_open(file, dphy_show, NULL);
}

static ssize_t dphy_write(struct file *file, const char __user *ubuf,
			  size_t len, loff_t *ppos)
{
	char buf[16];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (!sysfs_streq(buf, "test"))
		return -EINVAL;

	mutex_lock(&isp_test_lock);
	ret = isp_test_begin(isp_test_core, dphy_test_result, sizeof(dphy_test_result));
	if (!ret) {
		ret = fimc_is_dphy_test(isp_test_core);
		isp_test_end(isp_test_core);
	}
	mutex_unlock(&isp_test_lock);

	return ret ?: len;
}

static const struct file_operations dphy_fops = {
	.owner		= THIS_MODULE,
	.open		= dphy_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= dphy_write,
};

/* ---- module power test ---- */

static char module_power_result[200] = "not run";

/* whether the module's normal on sequence switches the rail on, and the
 * last voltage it sets on it (0: none) */
static bool module_power_in_sequence(struct fimc_is_module_enum *module,
				     const char *name, int *uV)
{
	struct exynos_platform_fimc_is_module *pdata = module->pdata;
	struct exynos_sensor_pin *pins =
		pdata->pin_ctrls[SENSOR_SCENARIO_NORMAL][GPIO_SCENARIO_ON];
	u32 i, n = pdata->pinctrl_index[SENSOR_SCENARIO_NORMAL][GPIO_SCENARIO_ON];
	bool found = false;

	*uV = 0;
	for (i = 0; i < n; i++) {
		if (pins[i].act != PIN_REGULATOR || !pins[i].value ||
		    strcmp(pins[i].name, name))
			continue;
		found = true;
		if (pins[i].voltage)
			*uV = pins[i].voltage;
	}

	return found;
}

/*
 * One line per camera module rail; with @module, also checks it against
 * the on sequence. Returns the number of rails on, and in *bad the
 * number of rails that are not as the sequence wants.
 */
static int module_power_rails(struct fimc_is_core *core, const char *test,
			      const char *what, const char *when,
			      struct fimc_is_module_enum *module, int *in_seq, int *bad)
{
	struct device *dev = &core->pdev->dev;
	int i, n = fimc_is_supply_rails_count(), on_count = 0;

	if (in_seq)
		*in_seq = 0;
	if (bad)
		*bad = 0;

	for (i = 0; i < n; i++) {
		const char *reg, *name = fimc_is_supply_rail_name(i, &reg);
		int en = fimc_is_supply_is_enabled(dev, name);
		int uV = fimc_is_supply_get_uV(dev, name);
		int want_uV = 0;
		bool want = false;
		const char *note = "";

		if (en > 0)
			on_count++;

		if (module) {
			want = module_power_in_sequence(module, name, &want_uV);
			if (want && in_seq)
				(*in_seq)++;
			if (want != (en > 0)) {
				note = want ? " NOT ON (the sequence switches it on)" :
					      " ON (not in the sequence)";
				if (bad)
					(*bad)++;
			} else if (want && want_uV && uV != want_uV) {
				note = " WRONG VOLTAGE";
				if (bad)
					(*bad)++;
			}
		}

		dev_info(dev, "%s: %s %s: %s (%s) %s %d uV%s%s%s\n",
			 test, what, when, name, reg, en > 0 ? "on" : (en == 0 ? "off" : "?"),
			 uV, want_uV ? " (sequence sets " : "",
			 want_uV ? (uV == want_uV ? "it)" : "another)") : "", note);
	}

	return on_count;
}

static int fimc_is_module_power_test(struct fimc_is_core *core, bool rear,
				     unsigned int hold_ms)
{
	struct device *dev = &core->pdev->dev;
	struct fimc_is_resourcemgr *rm = &core->resourcemgr;
	struct fimc_is_device_preproc *pre = &core->preproc;
	struct fimc_is_vender_specific *specific = core->vender.private_data;
	struct fimc_is_module_enum *module = NULL;
	const char *what = rear ? "rear" : "front";
	int n_before, n_on = -1, n_after, in_seq = 0, bad = 0;
	int ret, ret_on, ret_off = 0, ret_put;
	s64 us_on = -1, us_off = -1;
	ktime_t t0;
	u32 id;

	if (atomic_read(&core->rsccount)) {
		snprintf(module_power_result, sizeof(module_power_result),
			 "refused: camera resources in use (%d)",
			 atomic_read(&core->rsccount));
		return -EBUSY;
	}
	ret = fimc_is_cam_level_check(dev);
	if (ret) {
		snprintf(module_power_result, sizeof(module_power_result),
			 "refused: dvfs_cam clocks not at the level the rail allows (%d), see cam_level",
			 ret);
		return ret;
	}
	if (!specific || !pre->pdev || !pre->pdata) {
		snprintf(module_power_result, sizeof(module_power_result),
			 "refused: companion device not probed");
		return -ENODEV;
	}

	id = rear ? specific->rear_sensor_id : specific->front_sensor_id;
	ret = fimc_is_search_sensor_module(&core->sensor[pre->pdata->id], id, &module);
	if (ret || !module || module->position !=
	    (rear ? SENSOR_POSITION_REAR : SENSOR_POSITION_FRONT)) {
		snprintf(module_power_result, sizeof(module_power_result),
			 "refused: no %s module with sensor id %u behind the companion", what, id);
		return -ENODEV;
	}

	dev_info(dev, "module power test: %s: start: %s (sensor id %u, %s), interface %u through the companion, held %u ms; no master clock, no firmware\n",
		 what, module->sensor_name ? module->sensor_name : "?", id,
		 dev_name(module->dev), pre->pdata->id, hold_ms);

	n_before = module_power_rails(core, "module power test", what, "before",
				      NULL, NULL, NULL);

	ret = fimc_is_resource_open(rm, RESOURCE_TYPE_PREPROC, NULL);
	if (!ret)
		ret = fimc_is_resource_get(rm, RESOURCE_TYPE_PREPROC);
	if (ret) {
		snprintf(module_power_result, sizeof(module_power_result),
			 "%s: FAIL (taking the companion device failed: %d)", what, ret);
		dev_err(dev, "module power test: %s\n", module_power_result);
		return ret;
	}

	t0 = ktime_get();
	ret_on = fimc_is_preproc_power_test(pre, id, true, false);
	us_on = ktime_us_delta(ktime_get(), t0);
	if (!ret_on) {
		dev_info(dev, "module power test: %s: on sequence done in %lld us\n",
			 what, us_on);
		n_on = module_power_rails(core, "module power test", what, "on",
					  module, &in_seq, &bad);
		if (module->pdata->gpio_dbg)
			module->pdata->gpio_dbg(module->dev, SENSOR_SCENARIO_NORMAL,
						GPIO_SCENARIO_ON);
		msleep(hold_ms);
		t0 = ktime_get();
		ret_off = fimc_is_preproc_power_test(pre, 0, false, false);
		us_off = ktime_us_delta(ktime_get(), t0);
		dev_info(dev, "module power test: %s: off sequence done in %lld us (%d)\n",
			 what, us_off, ret_off);
	} else {
		/* the failed on sequence was followed by its off sequence */
		dev_err(dev, "module power test: %s: on sequence failed (%d)\n",
			what, ret_on);
	}

	ret_put = fimc_is_resource_put(rm, RESOURCE_TYPE_PREPROC);
	n_after = module_power_rails(core, "module power test", what, "after",
				     NULL, NULL, NULL);

	if (!ret_on && !ret_off && !ret_put && !bad && n_on == in_seq && !n_after)
		snprintf(module_power_result, sizeof(module_power_result),
			 "%s: PASS (%d rails before, %d of %d sequence rails on, %d camera rails on after)",
			 what, n_before, n_on, in_seq, n_after);
	else
		snprintf(module_power_result, sizeof(module_power_result),
			 "%s: FAIL (on %d, off %d, put %d; %d rails before, %d on of %d in the sequence, %d not as the sequence wants, %d camera rails on after)",
			 what, ret_on, ret_off, ret_put, n_before, n_on, in_seq, bad, n_after);
	dev_info(dev, "module power test: %s\n", module_power_result);

	return (ret_on || ret_off || ret_put || bad || n_after) ? -EIO : 0;
}

static int module_power_show(struct seq_file *s, void *unused)
{
	mutex_lock(&isp_test_lock);
	seq_printf(s, "%s\n", module_power_result);
	mutex_unlock(&isp_test_lock);

	return 0;
}

static int module_power_open(struct inode *inode, struct file *file)
{
	return single_open(file, module_power_show, NULL);
}

static ssize_t module_power_write(struct file *file, const char __user *ubuf,
				  size_t len, loff_t *ppos)
{
	char buf[24], which[8];
	unsigned int hold_ms = 1000;
	bool rear;
	int n, ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = sscanf(buf, "%7s %u", which, &hold_ms);
	if (n < 1 || hold_ms > 5000)
		return -EINVAL;
	if (!strcmp(which, "rear"))
		rear = true;
	else if (!strcmp(which, "front"))
		rear = false;
	else
		return -EINVAL;

	mutex_lock(&isp_test_lock);
	ret = isp_test_begin(isp_test_core, module_power_result, sizeof(module_power_result));
	if (!ret) {
		ret = fimc_is_module_power_test(isp_test_core, rear, hold_ms);
		isp_test_end(isp_test_core);
	}
	mutex_unlock(&isp_test_lock);

	return ret ?: len;
}

static const struct file_operations module_power_fops = {
	.owner		= THIS_MODULE,
	.open		= module_power_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= module_power_write,
};

/* ---- companion test ---- */

static char companion_result[400] = "not run";

/* the version register after ARM go, as on this unit with 3.18 and 5.10 */
#define COMPANION_TEST_VERSION	0x10a1
#define COMPANION_TEST_MCLK	26000000

static void companion_bin_str(char *buf, size_t len, const struct fimc_is_comp_stat *st,
			      int core_uV)
{
	char cv = fimc_is_comp_isp_cv();

	if (st->bin_read && !st->bin_err)
		snprintf(buf, len, "read now: bin 0x%04x wafer 0x%04x -> %c (core %d uV until the next run)",
			 st->bin, st->wafer, cv ? cv : '?', core_uV);
	else if (st->bin_read)
		snprintf(buf, len, "read now: bin 0x%04x wafer 0x%04x, not kept (Samsung's check)",
			 st->bin, st->wafer);
	else if (cv)
		snprintf(buf, len, "%c from an earlier run (core %d uV)", cv, core_uV);
	else
		snprintf(buf, len, "not read (core %d uV)", core_uV);
}

static int fimc_is_companion_test(struct fimc_is_core *core, bool rear,
				  unsigned int hold_ms)
{
	struct device *dev = &core->pdev->dev;
	struct fimc_is_resourcemgr *rm = &core->resourcemgr;
	struct fimc_is_device_preproc *pre = &core->preproc;
	struct fimc_is_vender_specific *specific = core->vender.private_data;
	struct fimc_is_from_info *finfo = NULL, *finfo_front = NULL;
	struct fimc_is_module_enum *module = NULL;
	struct fimc_is_comp_stat st = { .fw_crc = 1, .crc = 1 };
	const char *what = rear ? "rear" : "front";
	unsigned long mclk_sensor = 0, mclk_comp = 0, spi_clk = 0;
	char why[240] = "", bin[120], sclk_sensor[16], sclk_comp[16];
	int n_before, n_on = -1, n_after, in_seq = 0, bad = 0, core_uV = 0;
	int ret, ret_on, ret_load = -EAGAIN, ret_off = 0, ret_put;
	s64 us_on, us_load = -1, us_off = -1;
	ktime_t t0;
	u32 id;

#define COMP_WHY(...) \
	scnprintf(why + strlen(why), sizeof(why) - strlen(why), "; " __VA_ARGS__)

	if (atomic_read(&core->rsccount)) {
		snprintf(companion_result, sizeof(companion_result),
			 "refused: camera resources in use (%d)",
			 atomic_read(&core->rsccount));
		return -EBUSY;
	}
	ret = fimc_is_cam_level_check(dev);
	if (ret) {
		snprintf(companion_result, sizeof(companion_result),
			 "refused: dvfs_cam clocks not at the level the rail allows (%d), see cam_level",
			 ret);
		return ret;
	}
	if (!specific || !pre->pdev || !pre->pdata) {
		snprintf(companion_result, sizeof(companion_result),
			 "refused: companion device not probed");
		return -ENODEV;
	}

	/* with the calibration in memory the firmware selection reads no ROM */
	fimc_is_sec_get_sysfs_finfo(&finfo);
	fimc_is_sec_get_sysfs_finfo_front(&finfo_front);
	if (!finfo || !finfo->is_caldata_read || !finfo_front ||
	    !finfo_front->is_caldata_read) {
		snprintf(companion_result, sizeof(companion_result),
			 "refused: read /sys/class/camera/rear/rear_camfw and /sys/class/camera/front/front_camfw first");
		return -EAGAIN;
	}

	ret = fimc_is_comp_check_targets(core);
	if (ret) {
		snprintf(companion_result, sizeof(companion_result),
			 ret == -ENODEV ?
			 "refused: the companion's SPI device (fimc_is_spi1) or I2C device (fimc_is_i2c0) is not probed" :
			 "refused: the companion's SPI or I2C device is not the companion's node");
		return ret;
	}

	id = rear ? specific->rear_sensor_id : specific->front_sensor_id;
	ret = fimc_is_search_sensor_module(&core->sensor[pre->pdata->id], id, &module);
	if (ret || !module || module->position !=
	    (rear ? SENSOR_POSITION_REAR : SENSOR_POSITION_FRONT)) {
		snprintf(companion_result, sizeof(companion_result),
			 "refused: no %s module with sensor id %u behind the companion", what, id);
		return -ENODEV;
	}
	snprintf(sclk_sensor, sizeof(sclk_sensor), "isp_sensor%u", module->pdata->mclk_ch);
	snprintf(sclk_comp, sizeof(sclk_comp), "isp_sensor%u", pre->pdata->mclk_ch);

	dev_info(dev, "companion test: %s: start: %s (sensor id %u, %s), interface %u; companion SPI %s, I2C %s; F-ROM %s and EEPROM not used; master clocks %s and %s; held %u ms\n",
		 what, module->sensor_name ? module->sensor_name : "?", id,
		 dev_name(module->dev), pre->pdata->id,
		 dev_name(&core->spi1.device->dev), dev_name(&core->client0->dev),
		 core->spi0.device ? dev_name(&core->spi0.device->dev) : "-",
		 sclk_sensor, sclk_comp, hold_ms);

	n_before = module_power_rails(core, "companion test", what, "before",
				      NULL, NULL, NULL);

	ret = fimc_is_resource_open(rm, RESOURCE_TYPE_PREPROC, NULL);
	if (!ret)
		ret = fimc_is_resource_get(rm, RESOURCE_TYPE_PREPROC);
	if (ret) {
		snprintf(companion_result, sizeof(companion_result),
			 "%s: FAIL (taking the companion device failed: %d)", what, ret);
		dev_err(dev, "companion test: %s\n", companion_result);
		return ret;
	}

	fimc_is_comp_stat_reset();

	t0 = ktime_get();
	ret_on = fimc_is_preproc_power_test(pre, id, true, true);
	us_on = ktime_us_delta(ktime_get(), t0);
	if (!ret_on) {
		dev_info(dev, "companion test: %s: master clocks and on sequence done in %lld us\n",
			 what, us_on);
		n_on = module_power_rails(core, "companion test", what, "on",
					  module, &in_seq, &bad);
		mclk_sensor = fimc_is_get_rate(dev, sclk_sensor);
		mclk_comp = fimc_is_get_rate(dev, sclk_comp);
		spi_clk = fimc_is_get_rate(dev, "isp_spi1");
		core_uV = fimc_is_supply_get_uV(dev, "VDDD_CORE_0.8V_COMP");
		dev_info(dev, "companion test: %s: master clocks %s %lu Hz, %s %lu Hz; companion SPI clock isp_spi1 %lu Hz (bit clock: half); companion core %d uV\n",
			 what, sclk_sensor, mclk_sensor, sclk_comp, mclk_comp,
			 spi_clk, core_uV);
		if (module->pdata->gpio_dbg)
			module->pdata->gpio_dbg(module->dev, SENSOR_SCENARIO_NORMAL,
						GPIO_SCENARIO_ON);

		t0 = ktime_get();
		ret_load = fimc_is_preproc_comp_test(pre);
		us_load = ktime_us_delta(ktime_get(), t0);
		fimc_is_comp_get_stat(&st);
		companion_bin_str(bin, sizeof(bin), &st, core_uV);
		dev_info(dev, "companion test: %s: load done in %lld us (%d): firmware %s %zu bytes, setfiles %s %s %zu bytes; %llu bytes in %u SPI messages, %u I2C transfers, %u refused; %u firmware uploads, firmware CRC32 %s, with calibration %s; validation 0x%04x, version 0x%04x; power bin %s\n",
			 what, us_load, ret_load, finfo->load_c1_fw_name, st.fw_bytes,
			 finfo->load_c1_mastersetf_name, finfo->load_c1_modesetf_name,
			 st.setf_bytes, st.spi_bytes, st.spi_msgs, st.i2c_msgs, st.refused,
			 st.fw_loads,
			 st.fw_crc == 0 ? "same" : (st.fw_crc > 0 ? "not checked" : "DIFFERENT"),
			 st.crc == 0 ? "same" : (st.crc > 0 ? "not checked" : "DIFFERENT"),
			 st.validation, st.version, bin);

		msleep(hold_ms);

		t0 = ktime_get();
		ret_off = fimc_is_preproc_power_test(pre, 0, false, true);
		us_off = ktime_us_delta(ktime_get(), t0);
		dev_info(dev, "companion test: %s: off sequence and master clocks off done in %lld us (%d)\n",
			 what, us_off, ret_off);
	} else {
		/* the failed on sequence was followed by its off sequence */
		dev_err(dev, "companion test: %s: master clocks or on sequence failed (%d)\n",
			what, ret_on);
	}

	ret_put = fimc_is_resource_put(rm, RESOURCE_TYPE_PREPROC);
	/* the load leaves the companion's I2C pins to the camera firmware */
	fimc_is_i2c_s_pin(core->client0, I2C_PIN_STATE_DEFAULT);
	n_after = module_power_rails(core, "companion test", what, "after",
				     NULL, NULL, NULL);

	if (ret_on)
		COMP_WHY("on sequence %d", ret_on);
	if (!ret_on && ret_load)
		COMP_WHY("load %d", ret_load);
	if (ret_off)
		COMP_WHY("off sequence %d", ret_off);
	if (ret_put)
		COMP_WHY("giving the companion device back %d", ret_put);
	if (!ret_on && (bad || n_on != in_seq))
		COMP_WHY("%d of %d sequence rails on, %d not as the sequence wants",
			 n_on, in_seq, bad);
	if (n_after)
		COMP_WHY("%d camera rails on after", n_after);
	if (!ret_on && (mclk_sensor != COMPANION_TEST_MCLK || mclk_comp != COMPANION_TEST_MCLK))
		COMP_WHY("master clocks %lu/%lu Hz", mclk_sensor, mclk_comp);
	if (st.refused)
		COMP_WHY("%u messages refused", st.refused);
	if (!ret_on && st.version != COMPANION_TEST_VERSION)
		COMP_WHY("version 0x%04x", st.version);
	if (!ret_on && st.fw_crc)
		COMP_WHY("firmware CRC32 %s", st.fw_crc > 0 ? "not checked" : "different");
	if (!ret_on && !st.fw_crc && st.crc)
		COMP_WHY("calibration CRC32 different");
	if (!ret_on && (!st.fw_bytes || !st.setf_bytes))
		COMP_WHY("firmware %zu, setfiles %zu bytes sent", st.fw_bytes, st.setf_bytes);

	if (!why[0])
		snprintf(companion_result, sizeof(companion_result),
			 "%s: PASS (version 0x%04x; firmware CRC32 same after %u upload(s); %zu bytes of firmware, %zu of setfiles; %llu bytes in %u SPI messages; load %lld us; master clocks %lu/%lu Hz; power bin %c; %d of %d sequence rails on, %d camera rails on after)",
			 what, st.version, st.fw_loads, st.fw_bytes, st.setf_bytes,
			 st.spi_bytes, st.spi_msgs, us_load, mclk_sensor, mclk_comp,
			 fimc_is_comp_isp_cv() ? fimc_is_comp_isp_cv() : '-',
			 n_on, in_seq, n_after);
	else
		snprintf(companion_result, sizeof(companion_result), "%s: FAIL (%s)",
			 what, why + 2);
	dev_info(dev, "companion test: %s\n", companion_result);

	return why[0] ? -EIO : 0;
#undef COMP_WHY
}

static int companion_show(struct seq_file *s, void *unused)
{
	mutex_lock(&isp_test_lock);
	seq_printf(s, "%s\n", companion_result);
	mutex_unlock(&isp_test_lock);

	return 0;
}

static int companion_open(struct inode *inode, struct file *file)
{
	return single_open(file, companion_show, NULL);
}

static ssize_t companion_write(struct file *file, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	char buf[24], which[8];
	unsigned int hold_ms = 0;
	bool rear;
	int n, ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	n = sscanf(buf, "%7s %u", which, &hold_ms);
	if (n < 1 || hold_ms > 5000)
		return -EINVAL;
	if (!strcmp(which, "rear"))
		rear = true;
	else if (!strcmp(which, "front"))
		rear = false;
	else
		return -EINVAL;

	mutex_lock(&isp_test_lock);
	ret = isp_test_begin(isp_test_core, companion_result, sizeof(companion_result));
	if (!ret) {
		ret = fimc_is_companion_test(isp_test_core, rear, hold_ms);
		isp_test_end(isp_test_core);
	}
	mutex_unlock(&isp_test_lock);

	return ret ?: len;
}

static const struct file_operations companion_fops = {
	.owner		= THIS_MODULE,
	.open		= companion_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= companion_write,
};

static int cam_level_show(struct seq_file *s, void *unused)
{
	return fimc_is_cam_level_show(&isp_test_core->pdev->dev, s);
}

static int cam_level_open(struct inode *inode, struct file *file)
{
	return single_open(file, cam_level_show, NULL);
}

static ssize_t cam_level_write(struct file *file, const char __user *ubuf,
			       size_t len, loff_t *ppos)
{
	char buf[16];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (!sysfs_streq(buf, "lower"))
		return -EINVAL;

	mutex_lock(&isp_test_lock);
	ret = fimc_is_cam_level_lower(&isp_test_core->pdev->dev);
	mutex_unlock(&isp_test_lock);

	return ret ?: len;
}

static const struct file_operations cam_level_fops = {
	.owner		= THIS_MODULE,
	.open		= cam_level_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= cam_level_write,
};

static int isp_boot_show(struct seq_file *s, void *unused)
{
	mutex_lock(&isp_test_lock);
	seq_printf(s, "%s\n", isp_test_result);
	mutex_unlock(&isp_test_lock);

	return 0;
}

static int isp_boot_open(struct inode *inode, struct file *file)
{
	return single_open(file, isp_boot_show, NULL);
}

static ssize_t isp_boot_write(struct file *file, const char __user *ubuf,
			      size_t len, loff_t *ppos)
{
	char buf[16];
	bool log;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (sysfs_streq(buf, "boot"))
		log = false;
	else if (sysfs_streq(buf, "log"))
		log = true;
	else
		return -EINVAL;

	mutex_lock(&isp_test_lock);
	ret = isp_test_begin(isp_test_core, isp_test_result, sizeof(isp_test_result));
	if (!ret) {
		ret = fimc_is_isp_boot(isp_test_core, log);
		isp_test_end(isp_test_core);
	}
	mutex_unlock(&isp_test_lock);

	return ret ?: len;
}

static const struct file_operations isp_boot_fops = {
	.owner		= THIS_MODULE,
	.open		= isp_boot_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
	.write		= isp_boot_write,
};

void fimc_is_isp_test_probe(struct fimc_is_core *core)
{
	struct dentry *dir;

	isp_test_core = core;
	dir = debugfs_create_dir("exynos-fimc-is2", NULL);
	debugfs_create_file("cam_level", 0600, dir, NULL, &cam_level_fops);
	debugfs_create_file("isp_boot", 0600, dir, NULL, &isp_boot_fops);
	debugfs_create_file("dphy", 0600, dir, NULL, &dphy_fops);
	debugfs_create_file("module_power", 0600, dir, NULL, &module_power_fops);
	debugfs_create_file("companion", 0600, dir, NULL, &companion_fops);
}
