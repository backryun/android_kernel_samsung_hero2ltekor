// SPDX-License-Identifier: GPL-2.0
//
// Exynos Generic power domain support.
//
// Copyright (c) 2012 Samsung Electronics Co., Ltd.
//		http://www.samsung.com
//
// Implementation of Exynos specific power domain control which is used in
// conjunction with runtime-pm. Support for both device-tree and non-device-tree
// based power domain support is included.

#include <linux/io.h>
#include <linux/err.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/pm_domain.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/pm_runtime.h>
#include <linux/soc/samsung/exynos8890-cmu.h>
#include <linux/workqueue.h>

/* Registers of one domain, relative to its CONFIGURATION register */
#define EXYNOS_PD_STATUS	0x4
#define EXYNOS_PD_OPTION	0x8
#define EXYNOS_PD_DURATION0	0x10

struct exynos_pm_domain_config {
	/* Value for LOCAL_PWR_CFG and STATUS fields for each domain */
	u32 local_pwr_cfg;
	/* Exynos 8890: per-domain data, looked up by register address */
	bool exynos8890;
};

/*
 * Exynos 8890 domains, from Samsung's pwrcal (S5E8890-pmu.c, blkpwr_*). The
 * offset is that of the CONFIGURATION register inside the PMU (0x105c0000).
 */
struct exynos8890_pd_data {
	u16 offset;
	const char *name;
	/* OPTION value pwrcal writes before every power transition */
	u32 option;
	/* DURATION0 bits pwrcal sets before every power transition */
	u32 duration0_mask;
	u32 duration0;
	/*
	 * The domain may be switched although it is on at boot: the clock
	 * controller of the block does the Q-channel part of pwrcal's
	 * sequence (clk-exynos8890.c), this driver the switch itself.
	 */
	bool switchable;
	/*
	 * Camera domains (CAM0, CAM1, ISP0, ISP1): pwrcal's cam0_prev() and
	 * its like. cam_blk is the block as the clock driver counts it.
	 * Before an off pwrcal writes lpi_mask to LPI_MASK_<block>_BUSMASTER,
	 * the first register of the PMU part inside the block (physical
	 * address lpi_mask_reg), and for CAM1 clears bits 17..15 of
	 * A7IS_OPTION (the ISP's own processor) in the PMU.
	 */
	bool cam;
	u8 cam_blk;
	const char *keep_param;
	u32 lpi_mask_reg;
	u32 lpi_mask;
	bool a7is_option;
	/* Whether the domain may go off now: 0, or an error that keeps it on */
	int (*off_ready)(void);
};

/* A7IS_OPTION in the PMU, and the bits pwrcal clears before CAM1 goes off */
#define EXYNOS8890_PMU_A7IS_OPTION	0x105c2588
#define EXYNOS8890_A7IS_OPTION_CAM1_OFF	GENMASK_U32(17, 15)

#define EXYNOS8890_CAM_PD(_blk, _keep_param, _lpi_mask_reg, _lpi_mask)	\
	.switchable = true, .cam = true,				\
	.cam_blk = EXYNOS8890_BLK_##_blk, .keep_param = _keep_param,	\
	.lpi_mask_reg = _lpi_mask_reg, .lpi_mask = _lpi_mask

static const struct exynos8890_pd_data exynos8890_pd_data[] = {
	{ 0x4020, "CAM0",  0x2, EXYNOS8890_CAM_PD(CAM0, "cam0_keep", 0x144e0000, 0x1f) },
	/* Goes off only with clk_exynos8890.mscl_off set, off by default */
	{ 0x4040, "MSCL",  0x2, .switchable = true,
	  .keep_param = "clk_exynos8890.mscl_off",
	  .off_ready = exynos8890_cmu_mscl_off_ready },
	{ 0x4060, "G3D",   0x1, 0xfff, 0x363 },
	{ 0x4080, "DISP0", 0x2 },
	{ 0x40a0, "CAM1",  0x2, EXYNOS8890_CAM_PD(CAM1, "cam1_keep", 0x145e0000, 0xf),
	  .a7is_option = true },
	{ 0x40c0, "AUD",   0x2 },
	{ 0x40e0, "FSYS0", 0x2 },
	{ 0x4140, "ISP0",  0x2, EXYNOS8890_CAM_PD(ISP0, "isp0_keep", 0x146e0000, 0x3) },
	{ 0x4160, "ISP1",  0x2, EXYNOS8890_CAM_PD(ISP1, "isp1_keep", 0x147e0000, 0x1) },
	{ 0x4180, "MFC",   0x2, .switchable = true,
	  .keep_param = "mfc_keep_on" },
	{ 0x41a0, "DISP1", 0x2 },
	{ 0x41c0, "FSYS1", 0x2 },
};

/*
 * Exynos 8890: the MFC domain is switched on this kernel. It
 * goes off when the last device of the domain goes idle. Writing Y to
 * /sys/module/exynos_pm_domains/parameters/mfc_keep_on (or
 * exynos_pm_domains.mfc_keep_on=1 on the command line) refuses the switch
 * off, as for the always-on domains, for debugging.
 */
static bool exynos8890_mfc_keep_on;
module_param_named(mfc_keep_on, exynos8890_mfc_keep_on, bool, 0644);
MODULE_PARM_DESC(mfc_keep_on, "Exynos 8890: never switch the MFC power domain off");

/*
 * Exynos 8890: the four camera domains can be switched as well, but nothing
 * about them has been seen on the phone yet. Each has a parameter
 * /sys/module/exynos_pm_domains/parameters/<domain>_keep (or
 * exynos_pm_domains.<domain>_keep=N on the command line):
 *
 *  2 (default)  untouched: the domain stays as the boot loader left it and
 *               no device but its clock controllers is attached to it, so
 *               the other drivers of the block (sysmmus, camera) wait and
 *               nothing in the block but the registers of the clock
 *               controllers is read;
 *  1            kept: devices attach and their drivers probe, the domain is
 *               not switched;
 *  0            switched by runtime PM, like MFC.
 *
 * Lowering a 2 lets the waiting devices probe. The clock controllers cannot
 * wait: their probe code and tables are discarded when the kernel has
 * started. They are held resumed by a parameter of their own
 * (clk_exynos8890.<domain>_hold).
 */
enum {
	EXYNOS8890_KEEP_NONE,
	EXYNOS8890_KEEP_STATE,
	EXYNOS8890_KEEP_UNTOUCHED,
};

static unsigned int exynos8890_cam_keep[EXYNOS8890_NR_CAM_BLK] = {
	[0 ... EXYNOS8890_NR_CAM_BLK - 1] = EXYNOS8890_KEEP_UNTOUCHED,
};

static void exynos8890_pd_rescan(struct work_struct *work);
static DECLARE_WORK(exynos8890_pd_rescan_work, exynos8890_pd_rescan);

static int exynos8890_cam_keep_set(const char *val,
				   const struct kernel_param *kp)
{
	unsigned int *keep = kp->arg, old = *keep, new;
	int ret;

	ret = kstrtouint(val, 0, &new);
	if (ret)
		return ret;
	if (new > EXYNOS8890_KEEP_UNTOUCHED)
		return -EINVAL;

	*keep = new;
	pr_info("exynos-pd: %s %u -> %u\n", kp->name, old, new);
	/* On the command line there is nothing waiting yet (and no workqueue) */
	if (old == EXYNOS8890_KEEP_UNTOUCHED && new != old &&
	    system_state >= SYSTEM_RUNNING)
		schedule_work(&exynos8890_pd_rescan_work);

	return 0;
}

static const struct kernel_param_ops exynos8890_cam_keep_ops = {
	.set = exynos8890_cam_keep_set,
	.get = param_get_uint,
};

#define EXYNOS8890_CAM_KEEP(_param, _blk)				\
	module_param_cb(_param, &exynos8890_cam_keep_ops,		\
			&exynos8890_cam_keep[EXYNOS8890_BLK_##_blk], 0644); \
	MODULE_PARM_DESC(_param, "Exynos 8890 " #_blk " power domain: 2 untouched (default), 1 not switched, 0 switched")

EXYNOS8890_CAM_KEEP(cam0_keep, CAM0);
EXYNOS8890_CAM_KEEP(cam1_keep, CAM1);
EXYNOS8890_CAM_KEEP(isp0_keep, ISP0);
EXYNOS8890_CAM_KEEP(isp1_keep, ISP1);

/* STATUS is polled for this long after a switch of a switchable domain */
#define EXYNOS8890_PD_TIMEOUT_US	100000

/*
 * Exynos specific wrapper around the generic power domain
 */
struct exynos_pm_domain {
	void __iomem *base;
	struct generic_pm_domain pd;
	u32 local_pwr_cfg;
	const struct exynos8890_pd_data *exynos8890;
	/* Found powered at probe and not to be switched off (yet) */
	bool keep_on;
	/* Exynos 8890 switchable domain: STATUS before the last off */
	u32 status_on;
	/* Exynos 8890 switchable domain: an off did not complete */
	bool off_failed;
	/* Exynos 8890 camera domain: registers of pwrcal's sequence */
	void __iomem *lpi_mask;
	void __iomem *a7is_option;
	u32 lpi_mask_on;
	/* Exynos 8890: the parent could not be set at probe, see there */
	struct device_node *np;
	struct device_node *parent_np;
	struct list_head unlinked;
};

static struct platform_driver exynos_pd_driver;

/* Exynos 8890: the camera domains, for a look at each other's STATUS */
static struct exynos_pm_domain *exynos8890_cam_pd[EXYNOS8890_NR_CAM_BLK];

/*
 * Exynos 8890: a camera domain is no longer marked untouched. Probe the
 * devices of the device tree that name such a domain and have no driver yet;
 * they were refused in exynos8890_pd_attach_dev(). Only those: a rescan of
 * the whole bus would also retry every device whose probe failed for a
 * reason of its own.
 */
static void exynos8890_pd_rescan(struct work_struct *work)
{
	struct of_phandle_iterator it;
	struct platform_device *pdev;
	struct device_node *np;
	unsigned int i;
	int err, ret;

	for_each_node_with_property(np, "power-domains") {
		bool released = false;

		of_for_each_phandle(&it, err, np, "power-domains",
				    "#power-domain-cells", 0) {
			for (i = 0; i < ARRAY_SIZE(exynos8890_cam_pd); i++)
				if (exynos8890_cam_pd[i] &&
				    exynos8890_cam_pd[i]->np == it.node &&
				    exynos8890_cam_keep[i] !=
				    EXYNOS8890_KEEP_UNTOUCHED)
					released = true;
		}
		if (!released)
			continue;

		pdev = of_find_device_by_node(np);
		if (!pdev)
			continue;

		if (!pdev->dev.driver) {
			ret = device_attach(&pdev->dev);
			dev_info(&pdev->dev, "power domain no longer untouched: %s (%d)\n",
				 ret > 0 ? "probed" : "not probed", ret);
		}
		put_device(&pdev->dev);
	}
}

/*
 * Exynos 8890: child domains whose parent was off while they were on when
 * the kernel started. genpd does not take such a pair. They are offered
 * again after every switch of a camera domain, until the states fit.
 */
static LIST_HEAD(exynos8890_pd_unlinked);
static DEFINE_MUTEX(exynos8890_pd_unlinked_lock);

static void exynos8890_pd_link(struct work_struct *work)
{
	struct exynos_pm_domain *pd, *tmp;

	mutex_lock(&exynos8890_pd_unlinked_lock);
	list_for_each_entry_safe(pd, tmp, &exynos8890_pd_unlinked, unlinked) {
		struct of_phandle_args parent = { .np = pd->parent_np };
		struct of_phandle_args child = { .np = pd->np };

		if (of_genpd_add_subdomain(&parent, &child))
			continue;

		pr_info("%pOF has as child subdomain: %pOF (added late).\n",
			parent.np, child.np);
		list_del(&pd->unlinked);
	}
	mutex_unlock(&exynos8890_pd_unlinked_lock);
}
static DECLARE_WORK(exynos8890_pd_link_work, exynos8890_pd_link);

/*
 * Exynos 8890 camera domain, what pwrcal does before the switch itself
 * (S5E8890-pmu.c: cam0_prev(), cam1_prev(), isp0_prev(), isp1_prev()). The
 * clock driver has its part: before an off the controllers of the block are
 * suspended, which leaves the block on OSCCLK with every gate open, and in
 * both directions the bridge clock gates of the powered neighbours are
 * opened. Then, before an off, the bus masters of the block are masked out
 * of the PMU's wait for their low-power acknowledge.
 *
 * Not done here, and not needed for the switch on Samsung's kernel either:
 * ISP_PLL on and off (vclk dvfs_cam), the dynamic clock gating enable in the
 * system register of the block after an on (<block>_DRCG_EN) and closing
 * the gates the block does not use after an on (cam0_post() and its like).
 */
static int exynos8890_pd_cam_pre(struct exynos_pm_domain *pd, bool power_on)
{
	const struct exynos8890_pd_data *data = pd->exynos8890;
	const char *op = power_on ? "on" : "off";
	unsigned int i, powered = 0;
	u32 val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(exynos8890_cam_pd); i++) {
		struct exynos_pm_domain *other = exynos8890_cam_pd[i];

		if (other && (readl_relaxed(other->base + EXYNOS_PD_STATUS) &
			      other->local_pwr_cfg) == other->local_pwr_cfg)
			powered |= BIT(i);
	}

	ret = exynos8890_cmu_cam_domain_switch(data->cam_blk, power_on,
					       powered);
	if (ret) {
		pr_err("exynos-pd %s: %s refused: the clock controllers of the block are not %s (%d)\n",
		       data->name, op,
		       ret == -EBUSY ? "suspended" : "registered", ret);
		return -EBUSY;
	}

	if (power_on)
		return 0;

	if (!pd->lpi_mask || (data->a7is_option && !pd->a7is_option)) {
		pr_err("exynos-pd %s: off refused: registers not mapped\n",
		       data->name);
		return -EBUSY;
	}

	pd->lpi_mask_on = readl_relaxed(pd->lpi_mask);
	pr_info("exynos-pd %s: off 0/3: LPI_MASK_BUSMASTER %#x, writing %#x\n",
		data->name, pd->lpi_mask_on, data->lpi_mask);
	writel_relaxed(data->lpi_mask, pd->lpi_mask);

	if (data->a7is_option) {
		u32 old = readl_relaxed(pd->a7is_option);

		val = old & ~EXYNOS8890_A7IS_OPTION_CAM1_OFF;
		pr_info("exynos-pd %s: off 0/3: A7IS_OPTION %#x, writing %#x\n",
			data->name, old, val);
		writel_relaxed(val, pd->a7is_option);
	}

	return 0;
}

/*
 * Exynos 8890, a domain that is really switched (pwrcal: blkpwr_enable(),
 * blkpwr_disable()): OPTION, CONFIGURATION, then STATUS must follow. Every
 * step is logged; the last line in ramoops tells where a hang happened.
 *
 * pwrcal compares only the low four bits of STATUS (0xf on, 0 off) and has no
 * names for the others (0x30000 with the domain on, 0xb0000 seen when an off
 * got stuck at 0xc). After a failed off those bits are compared too: "on"
 * then means the whole word the domain showed before that off.
 */
static int exynos8890_pd_wait(struct exynos_pm_domain *pd, bool power_on,
			      bool whole_word, u32 *status)
{
	u32 want = power_on ? pd->local_pwr_cfg : 0;

	return readl_relaxed_poll_timeout(pd->base + EXYNOS_PD_STATUS, *status,
			(*status & pd->local_pwr_cfg) == want &&
			(!whole_word || *status == pd->status_on),
			100, EXYNOS8890_PD_TIMEOUT_US);
}

static int exynos8890_pd_switch(struct exynos_pm_domain *pd, bool power_on)
{
	const struct exynos8890_pd_data *data = pd->exynos8890;
	const char *op = power_on ? "on" : "off";
	void __iomem *base = pd->base;
	u32 want = power_on ? pd->local_pwr_cfg : 0;
	u32 status;
	int ret;

	/* One failed off is enough: the domain is not switched off again */
	if (!power_on && pd->off_failed)
		return -EBUSY;

	if (data->cam) {
		ret = exynos8890_pd_cam_pre(pd, power_on);
		if (ret)
			return ret;
	}

	status = readl_relaxed(base + EXYNOS_PD_STATUS);
	pr_info("exynos-pd %s: %s 1/3: CONFIGURATION %#x STATUS %#x OPTION %#x, writing OPTION %#x\n",
		data->name, op, readl_relaxed(base), status,
		readl_relaxed(base + EXYNOS_PD_OPTION), data->option);
	if (!power_on)
		pd->status_on = status;
	writel_relaxed(data->option, base + EXYNOS_PD_OPTION);

	pr_info("exynos-pd %s: %s 2/3: writing CONFIGURATION %#x\n",
		data->name, op, want);
	writel_relaxed(want, base);

	ret = exynos8890_pd_wait(pd, power_on, power_on && pd->off_failed,
				 &status);
	if (!ret) {
		pr_info("exynos-pd %s: %s 3/3: STATUS %#x, done\n", data->name,
			op, status);
		if (data->cam && !list_empty(&exynos8890_pd_unlinked))
			schedule_work(&exynos8890_pd_link_work);
		return 0;
	}

	pr_err("exynos-pd %s: %s 3/3: FAILED, STATUS %#x after %d ms\n",
	       data->name, op, status, EXYNOS8890_PD_TIMEOUT_US / 1000);
	if (power_on)
		return ret;

	/*
	 * The off did not complete and the block is neither on nor off. It
	 * must not be left like that: genpd takes an error for "still on" and
	 * the next user would write to registers that are not there (SError).
	 * Ask for "on" again. Only a STATUS equal to the one before the off
	 * counts as on; otherwise the domain is reported as off, so that the
	 * next use runs the on sequence, and fails there with an error if the
	 * block does not come back.
	 */
	pd->off_failed = true;
	pr_err("exynos-pd %s: off failed: writing CONFIGURATION %#x again, no further off until reboot\n",
	       data->name, pd->local_pwr_cfg);
	writel_relaxed(pd->local_pwr_cfg, base);
	ret = exynos8890_pd_wait(pd, true, true, &status);
	if (!ret) {
		pr_err("exynos-pd %s: off failed: back on, STATUS %#x\n",
		       data->name, status);
		if (data->cam) {
			pr_err("exynos-pd %s: off failed: LPI_MASK_BUSMASTER %#x, writing %#x back\n",
			       data->name, readl_relaxed(pd->lpi_mask),
			       pd->lpi_mask_on);
			writel_relaxed(pd->lpi_mask_on, pd->lpi_mask);
		}
		return -EBUSY;
	}

	pr_err("exynos-pd %s: off failed: NOT back on, STATUS %#x (was %#x): reported as off\n",
	       data->name, status, pd->status_on);

	return 0;
}

static int exynos_pd_power(struct generic_pm_domain *domain, bool power_on)
{
	struct exynos_pm_domain *pd;
	void __iomem *base;
	u32 timeout, pwr;
	char *op;
	int ret;

	pd = container_of(domain, struct exynos_pm_domain, pd);
	base = pd->base;

	/* Second line of defence behind GENPD_FLAG_ALWAYS_ON */
	if (pd->keep_on && !power_on)
		return -EBUSY;

	if (pd->exynos8890 && pd->exynos8890->switchable) {
		const struct exynos8890_pd_data *data = pd->exynos8890;

		if (data->cam) {
			if (exynos8890_cam_keep[data->cam_blk])
				return -EBUSY;
		} else if (!power_on && data->off_ready) {
			ret = data->off_ready();
			if (ret)
				return ret;
		} else if (!power_on && exynos8890_mfc_keep_on) {
			return -EBUSY;
		}
		return exynos8890_pd_switch(pd, power_on);
	}

	if (pd->exynos8890) {
		const struct exynos8890_pd_data *data = pd->exynos8890;

		writel_relaxed(data->option, base + EXYNOS_PD_OPTION);
		if (data->duration0_mask) {
			pwr = readl_relaxed(base + EXYNOS_PD_DURATION0);
			pwr &= ~data->duration0_mask;
			pwr |= data->duration0;
			writel_relaxed(pwr, base + EXYNOS_PD_DURATION0);
		}
	}

	pwr = power_on ? pd->local_pwr_cfg : 0;
	writel_relaxed(pwr, base);

	/* Wait max 1ms */
	timeout = 10;

	while ((readl_relaxed(base + EXYNOS_PD_STATUS) & pd->local_pwr_cfg) != pwr) {
		if (!timeout) {
			op = (power_on) ? "enable" : "disable";
			pr_err("Power domain %s %s failed\n", domain->name, op);
			return -ETIMEDOUT;
		}
		timeout--;
		cpu_relax();
		usleep_range(80, 100);
	}

	return 0;
}

static int exynos_pd_power_on(struct generic_pm_domain *domain)
{
	return exynos_pd_power(domain, true);
}

static int exynos_pd_power_off(struct generic_pm_domain *domain)
{
	return exynos_pd_power(domain, false);
}

/*
 * Exynos 8890 camera domain marked untouched: no device is attached, its
 * driver waits (deferred probe). Two kinds of devices always are: the
 * domain's child domains, which the driver core attaches to it as devices,
 * and the clock controllers of the block (see the parameter above).
 */
static int exynos8890_pd_attach_dev(struct generic_pm_domain *domain,
				    struct device *dev)
{
	struct exynos_pm_domain *pd;

	pd = container_of(domain, struct exynos_pm_domain, pd);
	if (dev->driver == &exynos_pd_driver.driver ||
	    (dev->driver && !strcmp(dev->driver->name, "exynos8890-cmu-pd")))
		return 0;

	if (exynos8890_cam_keep[pd->exynos8890->cam_blk] ==
	    EXYNOS8890_KEEP_UNTOUCHED)
		return -EPROBE_DEFER;

	return 0;
}

static const struct exynos_pm_domain_config exynos4210_cfg = {
	.local_pwr_cfg		= 0x7,
};

static const struct exynos_pm_domain_config exynos5433_cfg = {
	.local_pwr_cfg		= 0xf,
};

static const struct exynos_pm_domain_config exynos8890_cfg = {
	.local_pwr_cfg		= 0xf,
	.exynos8890		= true,
};

static const struct of_device_id exynos_pm_domain_of_match[] = {
	{
		.compatible = "samsung,exynos4210-pd",
		.data = &exynos4210_cfg,
	}, {
		.compatible = "samsung,exynos5433-pd",
		.data = &exynos5433_cfg,
	}, {
		.compatible = "samsung,exynos8890-pd",
		.data = &exynos8890_cfg,
	},
	{ },
};

static const char *exynos_get_domain_name(struct device *dev,
					  struct device_node *node)
{
	const char *name;

	if (of_property_read_string(node, "label", &name) < 0)
		name = kbasename(node->full_name);
	return devm_kstrdup_const(dev, name, GFP_KERNEL);
}

/*
 * Exynos 8890. Only the bare power switch is handled: OPTION (and DURATION0
 * for G3D) as pwrcal sets them, then CONFIGURATION, then a wait on STATUS.
 * The clock, Q-channel, LPI mask, reset and pad retention steps pwrcal runs
 * around the switch are not done here, so a domain that is running when the
 * kernel starts (boot loader frame buffer in DISP0, USB and UFS in FSYS0) is
 * never switched off: it is registered as always-on. Nothing is written at
 * probe.
 */
static int exynos8890_pd_setup(struct device *dev, struct exynos_pm_domain *pd,
			       bool on)
{
	const struct exynos8890_pd_data *data;
	struct resource res;
	char how[64] = "";
	unsigned int i;
	u32 status;
	int ret;

	ret = of_address_to_resource(dev->of_node, 0, &res);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(exynos8890_pd_data); i++)
		if (exynos8890_pd_data[i].offset == (res.start & 0xffff))
			pd->exynos8890 = &exynos8890_pd_data[i];

	if (!pd->exynos8890) {
		dev_err(dev, "unknown Exynos 8890 power domain %pR\n", &res);
		return -EINVAL;
	}

	data = pd->exynos8890;
	status = readl_relaxed(pd->base + EXYNOS_PD_STATUS);
	if (on && !data->switchable) {
		pd->keep_on = true;
		pd->pd.flags |= GENPD_FLAG_ALWAYS_ON;
	}

	if (data->cam) {
		/* Mapped only; read and written before an off */
		pd->lpi_mask = ioremap(data->lpi_mask_reg, 4);
		if (data->a7is_option)
			pd->a7is_option = ioremap(EXYNOS8890_PMU_A7IS_OPTION, 4);
		pd->pd.attach_dev = exynos8890_pd_attach_dev;
		exynos8890_cam_pd[data->cam_blk] = pd;
		snprintf(how, sizeof(how), ", parameter %s %u",
			 data->keep_param, exynos8890_cam_keep[data->cam_blk]);
	} else if (on) {
		snprintf(how, sizeof(how), data->switchable ?
			 ", switchable (parameter %s)" : ", kept on",
			 data->keep_param);
	}

	dev_info(dev, "%s: %s at boot%s (CONFIGURATION %#x STATUS %#x OPTION %#x)\n",
		 data->name, on ? "on" : "off", how,
		 readl_relaxed(pd->base), status,
		 readl_relaxed(pd->base + EXYNOS_PD_OPTION));

	return 0;
}

static int exynos_pd_probe(struct platform_device *pdev)
{
	const struct exynos_pm_domain_config *pm_domain_cfg;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_args child, parent;
	struct exynos_pm_domain *pd;
	int on, ret;

	pm_domain_cfg = of_device_get_match_data(dev);
	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->pd.name = exynos_get_domain_name(dev, np);
	if (!pd->pd.name)
		return -ENOMEM;

	pd->base = of_iomap(np, 0);
	if (!pd->base)
		return -ENODEV;

	pd->pd.power_off = exynos_pd_power_off;
	pd->pd.power_on = exynos_pd_power_on;
	pd->local_pwr_cfg = pm_domain_cfg->local_pwr_cfg;
	pd->np = np;
	INIT_LIST_HEAD(&pd->unlinked);

	/*
	 * Some Samsung platforms with bootloaders turning on the splash-screen
	 * and handing it over to the kernel, requires the power-domains to be
	 * reset during boot.
	 */
	if (IS_ENABLED(CONFIG_ARM) &&
	    of_device_is_compatible(np, "samsung,exynos4210-pd"))
		exynos_pd_power_off(&pd->pd);

	on = readl_relaxed(pd->base + EXYNOS_PD_STATUS) & pd->local_pwr_cfg;

	if (pm_domain_cfg->exynos8890) {
		ret = exynos8890_pd_setup(dev, pd, on);
		if (ret) {
			iounmap(pd->base);
			return ret;
		}
	}

	ret = pm_genpd_init(&pd->pd, NULL, !on);
	if (ret)
		goto unmap;

	ret = of_genpd_add_provider_simple(np, &pd->pd);
	if (ret) {
		pm_genpd_remove(&pd->pd);
		goto unmap;
	}

	if (of_parse_phandle_with_args(np, "power-domains",
				       "#power-domain-cells", 0, &parent) == 0) {
		child.np = np;
		child.args_count = 0;

		if (of_genpd_add_subdomain(&parent, &child)) {
			pr_warn("%pOF failed to add subdomain: %pOF\n",
				parent.np, child.np);
			if (pd->exynos8890 && pd->exynos8890->cam) {
				/* Offered again after a switch */
				pd->parent_np = of_node_get(parent.np);
				mutex_lock(&exynos8890_pd_unlinked_lock);
				list_add_tail(&pd->unlinked,
					      &exynos8890_pd_unlinked);
				mutex_unlock(&exynos8890_pd_unlinked_lock);
			}
		} else
			pr_info("%pOF has as child subdomain: %pOF.\n",
				parent.np, child.np);
		of_node_put(parent.np);
	}

	pm_runtime_enable(dev);
	return 0;

unmap:
	iounmap(pd->base);
	return ret;
}

static struct platform_driver exynos_pd_driver = {
	.probe	= exynos_pd_probe,
	.driver	= {
		.name		= "exynos-pd",
		.of_match_table	= exynos_pm_domain_of_match,
		.suppress_bind_attrs = true,
	}
};

static __init int exynos4_pm_init_power_domain(void)
{
	return platform_driver_register(&exynos_pd_driver);
}
core_initcall(exynos4_pm_init_power_domain);
