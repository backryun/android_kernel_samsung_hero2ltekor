/*
 * drivers/media/platform/exynos/mfc/s5p_mfc_pm.c
 *
 * Copyright (c) 2010 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#include <linux/pm_runtime.h>
#include <linux/clk.h>
#include <linux/io.h>

#include "s5p_mfc_pm.h"

#include "s5p_mfc_cmd.h"
#include "s5p_mfc_mem.h"

#define CLK_DEBUG

/* SYSREG_MFC: dynamic root clock gating, set by pwrcal after power-on */
#define SYSREG_MFC_DRCG_EN	0x0200
#define SYSREG_MFC_DRCG_EN_ALL	0x7

/*
 * HERO2: power and clock.
 *
 * Samsung's kernel prepares the clock at probe and keeps it prepared.  Here
 * the clock controller of the block (CMU_MFC) lies inside the MFC power
 * domain and is a runtime PM device; a prepared clock keeps it resumed and
 * the domain on.  So the clock is prepared in runtime resume and
 * unprepared in runtime suspend, and s5p_mfc_clock_on()/off() only enable
 * and disable it, as before.  Nothing here touches the block at probe: the
 * first power-on is the first open.
 *
 * Every step of a power transition is logged, so that a hang can be
 * placed from the last line in ramoops.
 */
int s5p_mfc_init_pm(struct s5p_mfc_dev *dev)
{
	dev->pm.clock = devm_clk_get(dev->device, "aclk_mfc");
	if (IS_ERR(dev->pm.clock)) {
		dev_err(dev->device, "failed to get the clock aclk_mfc\n");
		return PTR_ERR(dev->pm.clock);
	}

	dev->pm.top_mux = devm_clk_get_optional(dev->device, "top_mux");
	dev->pm.top_parent = devm_clk_get_optional(dev->device, "top_parent");
	dev->pm.user_mux = devm_clk_get_optional(dev->device, "user_mux");
	dev->pm.user_parent = devm_clk_get_optional(dev->device, "user_parent");
	dev->pm.pclk_div = devm_clk_get_optional(dev->device, "pclk_div");
	if (IS_ERR(dev->pm.top_mux) || IS_ERR(dev->pm.top_parent) ||
	    IS_ERR(dev->pm.user_mux) || IS_ERR(dev->pm.user_parent) ||
	    IS_ERR(dev->pm.pclk_div)) {
		dev_err(dev->device, "failed to get the clocks above the block\n");
		return -ENODEV;
	}

	spin_lock_init(&dev->pm.clklock);
	atomic_set(&dev->pm.power, 0);
	atomic_set(&dev->clk_ref, 0);

	dev->pm.device = dev->device;
	dev->pm.clock_on_steps = 0;
	dev->pm.clock_off_steps = 0;
	dev->pm.base_type = MFCBUF_INVALID;
	/* __pm_stay_awake() copes with NULL */
	dev->pm.stuck_ws = wakeup_source_register(dev->device, "mfc-bus-stuck");
	pm_runtime_enable(dev->pm.device);

	return 0;
}

void s5p_mfc_final_pm(struct s5p_mfc_dev *dev)
{
	pm_runtime_disable(dev->pm.device);
	wakeup_source_unregister(dev->pm.stuck_ws);
}

/*
 * HERO2: the clock tree above the block.
 *
 * Samsung's kernel sets it through pwrcal: the source of ACLK_MFC in
 * CMU_TOP follows the level of the INT bus (168 to 598 MHz, the latter from
 * MFC_PLL, with the highest INT voltage), and when the block is used its own
 * multiplexer is turned from the oscillator to that clock and PCLK is
 * ACLK / 4 (S5E8890-vclk.c, pxmxdx_mfc).
 *
 * Nothing scales the INT bus here, so one setting is used: BUS1_PLL / 2 =
 * 400 MHz, the row of Samsung's table for everything up to 2160p30, PCLK
 * 100 MHz.  It is made at the first power-on, not at probe, and each step is
 * logged.  The clock controller keeps the setting over a power cycle of the
 * domain (it saves and writes back its registers).
 */
#define MFC_PCLK_RATE	100000000

static int s5p_mfc_pm_clock_setup(struct s5p_mfc_dev *dev)
{
	struct s5p_mfc_pm *pm = &dev->pm;
	int ret;

	if (pm->clock_setup_done || !pm->top_mux)
		return 0;

	dev_info(dev->device, "clock setup 1/3: source %lu Hz, switching to BUS1_PLL\n",
		 clk_get_rate(pm->top_mux));
	ret = clk_set_parent(pm->top_mux, pm->top_parent);
	if (ret)
		goto err;

	dev_info(dev->device, "clock setup 2/3: source %lu Hz, block multiplexer to it\n",
		 clk_get_rate(pm->top_mux));
	if (pm->user_mux) {
		ret = clk_set_parent(pm->user_mux, pm->user_parent);
		if (ret)
			goto err;
	}

	dev_info(dev->device, "clock setup 3/3: PCLK %lu Hz, setting %d Hz\n",
		 pm->pclk_div ? clk_get_rate(pm->pclk_div) : 0, MFC_PCLK_RATE);
	if (pm->pclk_div) {
		ret = clk_set_rate(pm->pclk_div, MFC_PCLK_RATE);
		if (ret)
			goto err;
	}

	dev_info(dev->device, "clock setup done: PCLK %lu Hz\n",
		 pm->pclk_div ? clk_get_rate(pm->pclk_div) : 0);
	pm->clock_setup_done = true;

	return 0;

err:
	dev_err(dev->device, "clock setup failed (%d)\n", ret);
	return ret;
}

/* Called from the runtime PM callbacks of the device */
int s5p_mfc_pm_runtime_resume(struct s5p_mfc_dev *dev)
{
	int ret;

	ret = s5p_mfc_pm_clock_setup(dev);
	if (ret)
		return ret;

	dev_info(dev->device, "power on 1/3: domain is on, preparing the clock\n");
	ret = clk_prepare(dev->pm.clock);
	if (ret) {
		dev_err(dev->device, "clk_prepare() failed (%d)\n", ret);
		return ret;
	}
	dev_info(dev->device, "power on 2/3: clock prepared, %lu Hz\n",
		 clk_get_rate(dev->pm.clock));

	if (dev->sysreg_base) {
		u32 old = readl(dev->sysreg_base + SYSREG_MFC_DRCG_EN);

		writel(SYSREG_MFC_DRCG_EN_ALL,
		       dev->sysreg_base + SYSREG_MFC_DRCG_EN);
		dev_info(dev->device, "power on 3/3: DRCG_EN %#x -> %#x\n", old,
			 readl(dev->sysreg_base + SYSREG_MFC_DRCG_EN));
	} else {
		dev_info(dev->device, "power on 3/3: no SYSREG_MFC, DRCG left alone\n");
	}

	return 0;
}

void s5p_mfc_pm_runtime_suspend(struct s5p_mfc_dev *dev)
{
	dev_info(dev->device, "power off 1/2: unpreparing the clock\n");
	clk_unprepare(dev->pm.clock);
	dev_info(dev->device, "power off 2/2: clock unprepared, domain may go off\n");
}

int s5p_mfc_clock_on(struct s5p_mfc_dev *dev)
{
	int ret = 0;
	int state, val;
	unsigned long flags;

	dev->pm.clock_on_steps = 1;
	state = atomic_read(&dev->clk_ref);
	MFC_TRACE_DEV("** clock_on in: ref state(%d)\n", state);

	ret = clk_enable(dev->pm.clock);
	if (ret < 0) {
		mfc_err("clk_enable failed (%d)\n", ret);
		return ret;
	}
	dev->pm.clock_on_steps |= 0x1 << 1;

	if (dev->pm.base_type != MFCBUF_INVALID)
		s5p_mfc_init_memctrl(dev, dev->pm.base_type);

	dev->pm.clock_on_steps |= 0x1 << 2;
	dev->pm.clock_on_steps |= 0x1 << 4;
	if (IS_MFCV6(dev)) {
		if ((!dev->wakeup_status) && (dev->sys_init_status)) {
			spin_lock_irqsave(&dev->pm.clklock, flags);
			if ((atomic_inc_return(&dev->clk_ref) == 1) &&
					FW_HAS_BUS_RESET(dev)) {
				val = MFC_READL(S5P_FIMV_MFC_BUS_RESET_CTRL);
				val &= ~(0x1);
				MFC_WRITEL(val, S5P_FIMV_MFC_BUS_RESET_CTRL);
				dev->pm.clock_on_steps |= 0x1 << 5;
			}
			spin_unlock_irqrestore(&dev->pm.clklock, flags);
		} else {
			dev->pm.clock_on_steps |= 0x1 << 6;
			atomic_inc_return(&dev->clk_ref);
		}
	} else {
		dev->pm.clock_on_steps |= 0x1 << 7;
		atomic_inc_return(&dev->clk_ref);
	}

	dev->pm.clock_on_steps |= 0x1 << 8;
	state = atomic_read(&dev->clk_ref);
	mfc_debug(2, "+ %d\n", state);
	MFC_TRACE_DEV("** clock_on out: ref state(%d)\n", state);

	return 0;
}

/* Use only in functions that first instance is guaranteed, like mfc_init_hw() */
int s5p_mfc_clock_on_with_base(struct s5p_mfc_dev *dev,
				enum mfc_buf_usage_type buf_type)
{
	int ret;
	dev->pm.base_type = buf_type;
	ret = s5p_mfc_clock_on(dev);
	dev->pm.base_type = MFCBUF_INVALID;

	return ret;
}

void s5p_mfc_clock_off(struct s5p_mfc_dev *dev)
{
	int state, val;
	unsigned long timeout, flags;

	dev->pm.clock_off_steps = 1;
	state = atomic_read(&dev->clk_ref);
	MFC_TRACE_DEV("** clock_off in: ref state(%d)\n", state);

	if (IS_MFCV6(dev)) {
		spin_lock_irqsave(&dev->pm.clklock, flags);
		dev->pm.clock_off_steps |= 0x1 << 1;
		if ((atomic_dec_return(&dev->clk_ref) == 0) &&
				FW_HAS_BUS_RESET(dev)) {
			MFC_WRITEL(0x1, S5P_FIMV_MFC_BUS_RESET_CTRL);

			timeout = jiffies + msecs_to_jiffies(MFC_BW_TIMEOUT);
			/* Check bus status */
			do {
				if (time_after(jiffies, timeout)) {
					mfc_err_dev("Timeout while resetting MFC.\n");
					/*
					 * No system sleep from here on. An error
					 * from s5p_mfc_suspend() alone would let
					 * user space try again and again.
					 */
					dev->bus_stuck = true;
					__pm_stay_awake(dev->pm.stuck_ws);
					break;
				}
				val = MFC_READL(S5P_FIMV_MFC_BUS_RESET_CTRL);
			} while ((val & 0x2) == 0);
			dev->pm.clock_off_steps |= 0x1 << 2;
		}
		spin_unlock_irqrestore(&dev->pm.clklock, flags);
	} else {
		atomic_dec(&dev->clk_ref);
	}

	dev->pm.clock_off_steps |= 0x1 << 3;
	state = atomic_read(&dev->clk_ref);
	if (state < 0) {
		mfc_err_dev("Clock state is wrong(%d)\n", state);
		atomic_set(&dev->clk_ref, 0);
		dev->pm.clock_off_steps |= 0x1 << 4;
	} else {
		dev->pm.clock_off_steps |= 0x1 << 7;
		/* HERO2: see bus_stuck */
		if (!dev->bus_stuck)
			clk_disable(dev->pm.clock);
	}
	dev->pm.clock_off_steps |= 0x1 << 8;
	state = atomic_read(&dev->clk_ref);
	mfc_debug(2, "- %d\n", state);
	MFC_TRACE_DEV("** clock_off out: ref state(%d)\n", state);
}

int s5p_mfc_power_on(struct s5p_mfc_dev *dev)
{
	int ret;

	MFC_TRACE_DEV("++ Power on\n");

	dev_info(dev->device, "power on: requesting\n");
	ret = pm_runtime_resume_and_get(dev->pm.device);
	dev_info(dev->device, "power on: done (%d)\n", ret);
	if (!ret)
		atomic_set(&dev->pm.power, 1);

	MFC_TRACE_DEV("-- Power on: ret(%d)\n", ret);

	return ret;
}

int s5p_mfc_power_off(struct s5p_mfc_dev *dev)
{
	int ret;

	MFC_TRACE_DEV("++ Power off\n");

	/* HERO2: the runtime PM reference is kept on purpose */
	if (dev->bus_stuck) {
		dev_err(dev->device, "the bus side is stuck: left powered, no video codec until the next boot\n");
		return 0;
	}

	atomic_set(&dev->pm.power, 0);

	dev_info(dev->device, "power off: releasing\n");
	ret = pm_runtime_put_sync(dev->pm.device);
	dev_info(dev->device, "power off: done (%d)\n", ret);
	MFC_TRACE_DEV("-- Power off: ret(%d)\n", ret);

	return ret;
}

int s5p_mfc_get_power_ref_cnt(struct s5p_mfc_dev *dev)
{
	return atomic_read(&dev->pm.power);
}

int s5p_mfc_get_clk_ref_cnt(struct s5p_mfc_dev *dev)
{
	return atomic_read(&dev->clk_ref);
}
