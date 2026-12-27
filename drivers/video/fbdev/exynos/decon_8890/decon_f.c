/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Core file for Samsung EXYNOS DECON driver
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * 6.18 port (hero2ltekor): interrupt handler and clocks of DECON_F.
*/

#include <linux/of.h>
#include <linux/clk.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include "decon.h"
#include "dsim.h"
#include "decon_helper.h"

static void decon_oneshot_underrun_log(struct decon_device *decon)
{
	if (decon->fifo_irq_status++ > UNDERRUN_FILTER_IDLE)
		return;

	decon_warn("[underrun]: total cnt(%d), chmap(0x%08x), win(0x%lx)\n",
			decon->underrun_stat.total_underrun_cnt,
			decon->underrun_stat.chmap,
			decon->underrun_stat.used_windows);

	queue_work(decon->fifo_irq_wq, &decon->fifo_irq_work);
}

static void decon_f_get_enabled_win(struct decon_device *decon)
{
	int i;

	decon->underrun_stat.used_windows = 0;

	for (i = 0; i < MAX_DECON_WIN; ++i)
		if (decon_read(decon->id, (WIN_CONTROL(i)) + SHADOW_OFFSET) & WIN_CONTROL_EN_F)
			set_bit(i * 4, &decon->underrun_stat.used_windows);
}

irqreturn_t decon_f_irq_handler(int irq, void *dev_data)
{
	struct decon_device *decon = dev_data;
	u32 irq_sts_reg;

	spin_lock(&decon->slock);
	if (decon->state == DECON_STATE_OFF ||
	    decon->state == DECON_STATE_DOZE_SUSPEND)
		goto irq_end;

	irq_sts_reg = decon_reg_get_interrupt_and_clear(decon->id);

	if (irq_sts_reg & INTERRUPT_DISPIF_VSTATUS_INT_EN) {
		/* VSYNC interrupt, accept it */
		decon->frame_start_cnt_cur++;
		wake_up_interruptible_all(&decon->wait_vstatus);
	}

	if (irq_sts_reg & INTERRUPT_FIFO_LEVEL_INT_EN) {
		decon->underrun_stat.total_underrun_cnt++;
		decon->underrun_stat.chmap = decon_read(0, RESOURCE_SEL_1);
		decon_f_get_enabled_win(decon);
		decon_oneshot_underrun_log(decon);
	}

	if (irq_sts_reg & INTERRUPT_FRAME_DONE_INT_EN) {
		decon->frame_done_cnt_cur++;
		wake_up_interruptible_all(&decon->wait_frmdone);
	}

	if (irq_sts_reg & INTERRUPT_RESOURCE_CONFLICT_INT_EN)
		decon_warn("decon: resource conflict interrupt\n");

irq_end:
	spin_unlock(&decon->slock);

	return IRQ_HANDLED;
}

/*
 * Clocks.
 *
 * The stock kernel sets DISP_PLL, VCLK and ECLK rates here from
 * decon_clocks_table[] (for this panel: VCLK 42, ECLK 168, ACLK 400,
 * PCLK 66, DISP_PLL 42 MHz) every time the DISP0 power domain comes up,
 * and its "gates" are bookkeeping entries of the pwrcal layer: none of them
 * touches a leaf gate of CMU_DISP0, which runs under hardware automatic
 * clock gating there.
 *
 * Here DISP0 is on from the boot loader and is kept on, so the whole clock
 * setup of the boot loader is still in place when this driver starts and
 * stays in place over blank/unblank.  The clocks are taken and enabled
 * (they already are) and never disabled, not even by a failed probe.
 * Setting the other rates becomes necessary once DISP0 is allowed to power
 * down.
 *
 * VCLK is the exception.  It paces the frame towards the panel: a line
 * takes about 240 cycles.  The boot loader leaves it on the 26 MHz
 * oscillator, so a frame takes 24 ms, while the panel reads its memory out
 * in 16.7 ms and overtakes a transfer that slow just below the top of the
 * screen.  The DSC slices there then hold lines of two frames and decode to
 * noise wherever the two frames differ.  At the stock rate a frame takes
 * 15 ms and stays ahead of the panel.
 *
 * The rate comes from CMU_TOP (672 MHz / 16) through the user mux, not from
 * DISP_PLL as in the stock kernel: with Samsung's dividers for 42 MHz that
 * PLL sent lines out a third too fast on this board and every frame
 * underran.  DECON froze when the source was changed while it was sending
 * frames, so this is done once, at probe, with the trigger still masked.
 */
int decon_f_get_clocks(struct decon_device *decon)
{
	struct device *dev = decon->dev;

	decon->res.pclk = devm_clk_get(dev, "decon_pclk");
	if (IS_ERR(decon->res.pclk))
		return dev_err_probe(dev, PTR_ERR(decon->res.pclk), "decon_pclk\n");

	decon->res.eclk = devm_clk_get(dev, "eclk_user");
	if (IS_ERR(decon->res.eclk))
		return dev_err_probe(dev, PTR_ERR(decon->res.eclk), "eclk_user\n");

	decon->res.eclk_leaf = devm_clk_get(dev, "eclk_leaf");
	if (IS_ERR(decon->res.eclk_leaf))
		return dev_err_probe(dev, PTR_ERR(decon->res.eclk_leaf), "eclk_leaf\n");

	decon->res.vclk = devm_clk_get(dev, "vclk_user");
	if (IS_ERR(decon->res.vclk))
		return dev_err_probe(dev, PTR_ERR(decon->res.vclk), "vclk_user\n");

	decon->res.vclk_leaf = devm_clk_get(dev, "vclk_leaf");
	if (IS_ERR(decon->res.vclk_leaf))
		return dev_err_probe(dev, PTR_ERR(decon->res.vclk_leaf), "vclk_leaf\n");

	decon->res.vclk_top = devm_clk_get(dev, "vclk_top");
	if (IS_ERR(decon->res.vclk_top))
		return dev_err_probe(dev, PTR_ERR(decon->res.vclk_top), "vclk_top\n");

	decon->res.vclk_mux = devm_clk_get(dev, "vclk_mux");
	if (IS_ERR(decon->res.vclk_mux))
		return dev_err_probe(dev, PTR_ERR(decon->res.vclk_mux), "vclk_mux\n");

	return 0;
}

/* for good, and not through devm: see the note above */
int decon_f_enable_clocks(struct decon_device *decon)
{
	int ret;

	ret = clk_prepare_enable(decon->res.pclk);
	if (!ret)
		ret = clk_prepare_enable(decon->res.eclk);
	if (!ret)
		ret = clk_prepare_enable(decon->res.eclk_leaf);
	if (!ret)
		ret = clk_prepare_enable(decon->res.vclk);
	if (!ret)
		ret = clk_prepare_enable(decon->res.vclk_leaf);

	return ret;
}

void decon_f_set_clocks(struct decon_device *decon)
{
	struct decon_clocks clks;
	struct decon_param p;
	unsigned long target;
	int ret;

	decon_to_init_param(decon, &p);
	decon_reg_get_clock_ratio(&clks, p.lcd_info);

	/*
	 * The divider first: the user mux must never pass on 672 MHz.
	 * clk_set_rate() succeeds without a change when the rate cannot be
	 * reached, so the result is checked before anything is switched.
	 */
	target = clks.decon[CLK_ID_VCLK] * MHZ;
	ret = clk_set_rate(decon->res.vclk_top, target);
	if (!ret && clk_get_rate(decon->res.vclk_top) > target)
		ret = -ERANGE;
	if (!ret)
		ret = clk_set_parent(decon->res.vclk, decon->res.vclk_top);
	if (!ret)
		ret = clk_set_parent(decon->res.vclk_mux, decon->res.vclk);
	if (ret)
		decon_err("decon: VCLK stays as the boot loader left it: %d\n", ret);

	decon_info("decon clocks: pclk %lu vclk %lu eclk %lu Hz (stock targets: pclk %ld vclk %ld eclk %ld MHz)\n",
		clk_get_rate(decon->res.pclk),
		clk_get_rate(decon->res.vclk_leaf),
		clk_get_rate(decon->res.eclk_leaf),
		clks.decon[CLK_ID_PCLK], clks.decon[CLK_ID_VCLK],
		clks.decon[CLK_ID_ECLK]);
}

static void underrun_filter_handler(struct work_struct *work)
{
	struct decon_device *decon =
			container_of(work, struct decon_device, fifo_irq_work);
	msleep(UNDERRUN_FILTER_INTERVAL_MS);
	decon->fifo_irq_status = UNDERRUN_FILTER_IDLE;
}

int decon_f_register_irq(struct platform_device *pdev, struct decon_device *decon)
{
	struct device *dev = decon->dev;
	/* 0: FIFO, 1: VSTATUS, 2: I80 frame done, 3: extra (resource conflict) */
	static const char * const names[] = {
		"decon-fifo", "decon-vstatus", "decon-framedone", "decon-extra",
	};
	int i, irq, ret;

	if (!decon->fifo_irq_wq) {
		decon->fifo_irq_wq = create_singlethread_workqueue("decon_fifo_irq_wq");
		if (decon->fifo_irq_wq == NULL) {
			decon_err("%s:failed to create workqueue for fifo_irq_wq\n", __func__);
			return -ENOMEM;
		}
		INIT_WORK(&decon->fifo_irq_work, underrun_filter_handler);
	}
	decon->fifo_irq_status = UNDERRUN_FILTER_IDLE;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (i == 2 && decon->pdata->psr_mode != DECON_MIPI_COMMAND_MODE)
			continue;
		irq = platform_get_irq(pdev, i);
		if (irq < 0)
			return irq;
		ret = devm_request_irq(dev, irq, decon_f_irq_handler, 0,
				       names[i], decon);
		if (ret) {
			decon_err("failed to install %s irq\n", names[i]);
			return ret;
		}
	}

	return 0;
}
