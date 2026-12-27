/* linux/drivers/video/exynos_decon/dsim_drv.c
 *
 * Samsung SoC MIPI-DSIM driver.
 *
 * Copyright (c) 2014 Samsung Electronics
 *
 * Jiun Yu <jiun.yu@samsung.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * 6.18 port (hero2ltekor).  Differences to the stock driver:
 *  - no v4l2 sub-device: DECON calls dsim_enable()/dsim_disable();
 *  - the D-PHY through the generic PHY framework (phy-exynos-mipi-video):
 *    the PHY is shared with the camera (CSIS0), and that driver keeps the
 *    shared isolation bit as Samsung's phy-exynos-mipi.c did;
 *  - clocks are enabled once and left on (see the note in decon_f.c), so
 *    there is no runtime PM;
 *  - GPIOs through descriptors: nothing is driven until the first panel
 *    power sequence;
 *  - always-on display: see decon_aod.c;
 *  - not ported: ULPS/LPD, packet-go, partial update, DSU, ESD recovery,
 *    the command sysfs file.
*/

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/clk.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include <linux/platform_device.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/regulator/consumer.h>
#include <linux/lcd.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/phy/phy.h>

#include <video/mipi_display.h>

#include "regs-dsim.h"
#include "dsim.h"
#include "decon.h"

#include "panels/dsim_panel.h"

static DEFINE_MUTEX(dsim_rd_wr_mutex);
static DECLARE_COMPLETION(dsim_ph_wr_comp);
static DECLARE_COMPLETION(dsim_rd_comp);

#define MIPI_WR_TIMEOUT msecs_to_jiffies(33)
#define MIPI_RD_TIMEOUT msecs_to_jiffies(100)

struct dsim_device *dsim0_for_decon;
struct dsim_device *dsim1_for_decon;

static void __dsim_dump(struct dsim_device *dsim)
{
	print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
			dsim->reg_base, 0xC0, false);
}

void dsim_dump(struct dsim_device *dsim)
{
	dsim_info("=== DSIM SFR DUMP ===\n");
	__dsim_dump(dsim);

	/* Show panel status */
	call_panel_ops(dsim, dump, dsim);
}


static void dsim_long_data_wr(struct dsim_device *dsim, unsigned long data0, unsigned int data1)
{
	unsigned int data_cnt = 0, payload = 0;

	/* in case that data count is more then 4 */
	for (data_cnt = 0; data_cnt < data1; data_cnt += 4) {
		/*
		 * after sending 4bytes per one time,
		 * send remainder data less then 4.
		 */
		if ((data1 - data_cnt) < 4) {
			if ((data1 - data_cnt) == 3) {
				payload = *(u8 *)(data0 + data_cnt) |
				    (*(u8 *)(data0 + (data_cnt + 1))) << 8 |
					(*(u8 *)(data0 + (data_cnt + 2))) << 16;
			dev_dbg(dsim->dev, "count = 3 payload = %x, %x %x %x\n",
				payload, *(u8 *)(data0 + data_cnt),
				*(u8 *)(data0 + (data_cnt + 1)),
				*(u8 *)(data0 + (data_cnt + 2)));
			} else if ((data1 - data_cnt) == 2) {
				payload = *(u8 *)(data0 + data_cnt) |
					(*(u8 *)(data0 + (data_cnt + 1))) << 8;
			dev_dbg(dsim->dev,
				"count = 2 payload = %x, %x %x\n", payload,
				*(u8 *)(data0 + data_cnt),
				*(u8 *)(data0 + (data_cnt + 1)));
			} else if ((data1 - data_cnt) == 1) {
				payload = *(u8 *)(data0 + data_cnt);
			}

			dsim_reg_wr_tx_payload(dsim->id, payload);
		/* send 4bytes per one time. */
		} else {
			payload = *(u8 *)(data0 + data_cnt) |
				(*(u8 *)(data0 + (data_cnt + 1))) << 8 |
				(*(u8 *)(data0 + (data_cnt + 2))) << 16 |
				(*(u8 *)(data0 + (data_cnt + 3))) << 24;

			dev_dbg(dsim->dev,
				"count = 4 payload = %x, %x %x %x %x\n",
				payload, *(u8 *)(data0 + data_cnt),
				*(u8 *)(data0 + (data_cnt + 1)),
				*(u8 *)(data0 + (data_cnt + 2)),
				*(u8 *)(data0 + (data_cnt + 3)));

			dsim_reg_wr_tx_payload(dsim->id, payload);
		}
	}
}

static int dsim_wait_for_cmd_fifo_empty(struct dsim_device *dsim, bool must_wait)
{
	int ret = 0;
	unsigned long wr_timeout = MIPI_WR_TIMEOUT;


	if (!must_wait) {
		/* timer is running, but already command is transferred */
		if (dsim_reg_header_fifo_is_empty(dsim->id))
			timer_delete(&dsim->cmd_timer);

		dsim_dbg("%s Doesn't need to wait fifo_completion\n", __func__);
		return ret;
	} else {
		timer_delete(&dsim->cmd_timer);
		dsim_dbg("%s Waiting for fifo_completion...\n", __func__);
	}

	if (!wait_for_completion_timeout(&dsim_ph_wr_comp, wr_timeout)) {
		if (dsim_reg_header_fifo_is_empty(dsim->id)) {
			reinit_completion(&dsim_ph_wr_comp);
			dsim_reg_clear_int(dsim->id, DSIM_INTSRC_SFR_PH_FIFO_EMPTY);
			return 0;
		}
		ret = -ETIMEDOUT;
	}

	if ((dsim->state == DSIM_STATE_HSCLKEN) && (ret == -ETIMEDOUT)) {
		dev_err(dsim->dev, "%s have timed out\n", __func__);
		__dsim_dump(dsim);
		dsim_reg_set_fifo_ctrl(dsim->id, DSIM_FIFOCTRL_INIT_SFR);
	}
	return ret;
}

/* wait for until SFR fifo is empty */
int dsim_wait_for_cmd_done(struct dsim_device *dsim)
{
	int ret = 0;

	mutex_lock(&dsim_rd_wr_mutex);
	ret = dsim_wait_for_cmd_fifo_empty(dsim, true);
	mutex_unlock(&dsim_rd_wr_mutex);

	return ret;
}


static bool dsim_fifo_empty_needed(struct dsim_device *dsim, unsigned int data_id,
	unsigned long data0)
{
	/* read case or partial update command */
	if (data_id == MIPI_DSI_DCS_READ
			|| data0 == MIPI_DCS_SET_PAGE_ADDRESS) {
		dsim_dbg("%s: id:%d, data=%ld\n", __func__, data_id, data0);
		return true;
	}

	/* Check a FIFO level whether writable or not */
	if (!dsim_reg_is_writable_fifo_state(dsim->id))
		return true;

	return false;
}

int dsim_write_data(struct dsim_device *dsim, unsigned int data_id,
	unsigned long data0, unsigned int data1)
{
	int ret = 0;
	bool must_wait = true;


	mutex_lock(&dsim_rd_wr_mutex);
	if (dsim->state != DSIM_STATE_HSCLKEN) {
		dev_err(dsim->dev, "DSIM is not ready. state(%d)\n", dsim->state);
		ret = -EINVAL;
		goto err_exit;
	}

	reinit_completion(&dsim_ph_wr_comp);
	dsim_reg_clear_int(dsim->id, DSIM_INTSRC_SFR_PH_FIFO_EMPTY);

	/* Run write-fail dectector */
	mod_timer(&dsim->cmd_timer, jiffies + MIPI_WR_TIMEOUT);

	switch (data_id) {
	/* short packet types of packet types for command. */
	case MIPI_DSI_GENERIC_SHORT_WRITE_0_PARAM:
	case MIPI_DSI_GENERIC_SHORT_WRITE_1_PARAM:
	case MIPI_DSI_GENERIC_SHORT_WRITE_2_PARAM:
	case MIPI_DSI_DCS_SHORT_WRITE:
	case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
	case MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE:
	case MIPI_DSI_DSC_PRA:
	case MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM:
	case MIPI_DSI_GENERIC_READ_REQUEST_1_PARAM:
	case MIPI_DSI_GENERIC_READ_REQUEST_2_PARAM:
	case MIPI_DSI_DCS_READ:
	case MIPI_DSI_COLOR_MODE_OFF:
	case MIPI_DSI_COLOR_MODE_ON:
	case MIPI_DSI_SHUTDOWN_PERIPHERAL:
	case MIPI_DSI_TURN_ON_PERIPHERAL:
		dsim_reg_wr_tx_header(dsim->id, data_id, data0, data1);
		must_wait = dsim_fifo_empty_needed(dsim, data_id, data0);
		break;

	/* long packet types of packet types for command. */
	case MIPI_DSI_GENERIC_LONG_WRITE:
	case MIPI_DSI_DCS_LONG_WRITE:
	case MIPI_DSI_DSC_PPS:
		dsim_long_data_wr(dsim, data0, data1);
		dsim_reg_wr_tx_header(dsim->id, data_id, data1 & 0xff, (data1 & 0xff00) >> 8);
		must_wait = dsim_fifo_empty_needed(dsim, data_id, *(u8 *)data0);
		break;

	default:
		dev_warn(dsim->dev, "data id %x is not supported current LSI spec.\n", data_id);
		ret = -EINVAL;
	}

	ret = dsim_wait_for_cmd_fifo_empty(dsim, must_wait);
	if (ret < 0) {
		dev_err(dsim->dev, "ID: %d : MIPI DSIM command write Timeout! 0x%lx\n",
				data_id, data0);
	}

err_exit:
	mutex_unlock(&dsim_rd_wr_mutex);
	return ret;
}

int dsim_write_hl_data(struct dsim_device *dsim, const u8 *cmd, u32 cmdSize)
{
	int ret;
	int retry;
	struct panel_private *panel = &dsim->priv;

	if (panel->lcdConnected == PANEL_DISCONNECTED)
		return cmdSize;

	//mutex_lock(&dsim->rdwr_lock);
	retry = 5;

try_write:
	if (cmdSize == 1)
		ret = dsim_write_data(dsim, MIPI_DSI_DCS_SHORT_WRITE, cmd[0], 0);
	else if (cmdSize == 2)
		ret = dsim_write_data(dsim, MIPI_DSI_DCS_SHORT_WRITE_PARAM, cmd[0], cmd[1]);
	else
		ret = dsim_write_data(dsim, MIPI_DSI_DCS_LONG_WRITE, (unsigned long)cmd, cmdSize);

	if (ret != 0) {
		if (--retry)
			goto try_write;
		else
			dsim_err("dsim write failed,  cmd : %x\n", cmd[0]);
	}
	//mutex_unlock(&dsim->rdwr_lock);
	return ret;
}

int dsim_read_hl_data(struct dsim_device *dsim, u8 addr, u32 size, u8 *buf)
{
	int ret;
	int retry = 5;
	struct panel_private *panel = &dsim->priv;

	if (panel->lcdConnected == PANEL_DISCONNECTED)
		return size;

try_read:
	ret = dsim_read_data(dsim, MIPI_DSI_DCS_READ, (u32)addr, size, buf);
//	dsim_info("%s read ret : %d\n", __func__, ret);
	if (ret != size) {
		if (--retry)
			goto try_read;
		else
			dsim_err("dsim read failed,  addr : %x\n", addr);
	}

	return ret;
}

int dsim_read_data(struct dsim_device *dsim, u32 data_id,
	 u32 addr, u32 count, u8 *buf)
{
	u32 rx_fifo, rx_size = 0;
	int i, j, ret = 0;
	u32 rx_fifo_depth = DSIM_RX_FIFO_MAX_DEPTH;
	unsigned long rd_timeout = MIPI_RD_TIMEOUT;


	if (dsim->state != DSIM_STATE_HSCLKEN) {
		dev_err(dsim->dev, "DSIM is not ready. state(%d)\n", dsim->state);
		return -EINVAL;
	}

	reinit_completion(&dsim_rd_comp);

	/* Init RX FIFO before read and clear DSIM_INTSRC */
	dsim_reg_set_fifo_ctrl(dsim->id, DSIM_FIFOCTRL_INIT_RX);
	dsim_reg_clear_int(dsim->id, DSIM_INTSRC_RX_DATA_DONE);

	/* Set the maximum packet size returned */
	dsim_write_data(dsim,
		MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE, count, 0);

	/* Read request */
	dsim_write_data(dsim, data_id, addr, 0);
	if (!wait_for_completion_timeout(&dsim_rd_comp, rd_timeout)) {
		dev_err(dsim->dev, "MIPI DSIM read Timeout!\n");
		return -ETIMEDOUT;
	}

	mutex_lock(&dsim_rd_wr_mutex);

	do {
		rx_fifo = dsim_reg_get_rx_fifo(dsim->id);

		/* Parse the RX packet data types */
		switch (rx_fifo & 0xff) {
		case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
			ret = dsim_reg_rx_err_handler(dsim->id, rx_fifo);
			if (ret < 0) {
				__dsim_dump(dsim);
				goto exit;
			}
			break;
		case MIPI_DSI_RX_END_OF_TRANSMISSION:
			dev_dbg(dsim->dev, "EoTp was received from LCD module.\n");
			break;
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
			dev_dbg(dsim->dev, "Short Packet was received from LCD module.\n");
			for (i = 0; i < count; i++)
				buf[i] = (rx_fifo >> (8 + i * 8)) & 0xff;
			rx_size = count;
			break;
		case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
			dev_dbg(dsim->dev, "Long Packet was received from LCD module.\n");
			rx_size = (rx_fifo & 0x00ffff00) >> 8;
			dev_dbg(dsim->dev, "rx fifo : %8x, response : %x, rx_size : %d\n",
					rx_fifo, rx_fifo & 0xff, rx_size);
			/*
			 * Read the whole payload, keep what fits: after a lost
			 * packet this can be the answer to an earlier, longer
			 * read.
			 */
			for (i = 0; i < rx_size >> 2; i++) {
				rx_fifo = dsim_reg_get_rx_fifo(dsim->id);
				for (j = 0; j < 4 && 4 * i + j < count; j++)
					buf[(i*4)+j] = (u8)(rx_fifo >> (j * 8)) & 0xff;
			}
			if (rx_size % 4) {
				rx_fifo = dsim_reg_get_rx_fifo(dsim->id);
				for (j = 0; j < rx_size % 4 && 4 * i + j < count; j++)
					buf[4 * i + j] =
						(u8)(rx_fifo >> (j * 8)) & 0xff;
			}
			break;
		default:
			dev_err(dsim->dev, "Packet format is invaild.\n");
			ret = -EBUSY;
			break;
		}
	} while (!dsim_reg_rx_fifo_is_empty(dsim->id) && --rx_fifo_depth);

	ret = rx_size;
	if (!rx_fifo_depth) {
		dev_err(dsim->dev, "Check DPHY values about HS clk.\n");
		__dsim_dump(dsim);
		ret = -EBUSY;
	}
exit:
	mutex_unlock(&dsim_rd_wr_mutex);

	return ret;
}

static void dsim_cmd_fail_detector(struct timer_list *t)
{
	struct dsim_device *dsim = timer_container_of(dsim, t, cmd_timer);

	dsim_dbg("%s +\n", __func__);
	if (dsim->state != DSIM_STATE_HSCLKEN) {
		dev_err(dsim->dev, "%s: DSIM is not ready. state(%d)\n",
				__func__, dsim->state);
		goto exit;
	}

	/* If already FIFO empty even though the timer is no pending */
	if (!timer_pending(&dsim->cmd_timer)
			&& dsim_reg_header_fifo_is_empty(dsim->id)) {
		reinit_completion(&dsim_ph_wr_comp);
		dsim_reg_clear_int(dsim->id, DSIM_INTSRC_SFR_PH_FIFO_EMPTY);
		goto exit;
	}

	dev_err(dsim->dev, "FIFO empty irq hasn't been occured\n");
	__dsim_dump(dsim);

exit:
	dsim_dbg("%s -\n", __func__);
}

static irqreturn_t dsim_interrupt_handler(int irq, void *dev_id)
{
	unsigned int int_src;
	struct dsim_device *dsim = dev_id;

	spin_lock(&dsim->slock);

	int_src = readl(dsim->reg_base + DSIM_INTSRC);

	/* Test bit */
	if (int_src & DSIM_INTSRC_SFR_PH_FIFO_EMPTY) {
		timer_delete(&dsim->cmd_timer);
		complete(&dsim_ph_wr_comp);
	}
	if (int_src & DSIM_INTSRC_RX_DATA_DONE)
		complete(&dsim_rd_comp);
	if (int_src & DSIM_INTSRC_ERR_RX_ECC)
		dev_err(dsim->dev, "RX ECC Multibit error was detected!\n");

	dsim_reg_clear_int(dsim->id, int_src);

	spin_unlock(&dsim->slock);

	return IRQ_HANDLED;
}

static void dsim_clocks_info(struct dsim_device *dsim)
{
	dsim_info("dsim clocks: pclk %lu Hz, escape %lu Hz, byte %lu Hz\n",
		  clk_get_rate(dsim->res.pclk),
		  clk_get_rate(dsim->res.dphy_esc),
		  clk_get_rate(dsim->res.dphy_byte));
}

/*
 * The three gates are on when the boot loader hands over.  They are
 * enabled in dsim_probe() and stay on; the stock kernel's "gates" for this
 * block are no real gates either (see decon_f.c).  Not enabled through
 * devm: a failed probe must not gate what the boot loader left on.
 */
static int dsim_get_clocks(struct dsim_device *dsim)
{
	struct device *dev = dsim->dev;

	dsim->res.pclk = devm_clk_get(dev, "dsim_pclk");
	if (IS_ERR(dsim->res.pclk))
		return dev_err_probe(dev, PTR_ERR(dsim->res.pclk), "dsim_pclk\n");

	dsim->res.dphy_esc = devm_clk_get(dev, "dphy_escclk");
	if (IS_ERR(dsim->res.dphy_esc))
		return dev_err_probe(dev, PTR_ERR(dsim->res.dphy_esc), "dphy_escclk\n");

	dsim->res.dphy_byte = devm_clk_get(dev, "dphy_byteclk");
	if (IS_ERR(dsim->res.dphy_byte))
		return dev_err_probe(dev, PTR_ERR(dsim->res.dphy_byte), "dphy_byteclk\n");

	return 0;
}

/*
 * Panel reset: raw line level, 1 = out of reset (the stock code drives the
 * GPIO number directly and ignores the flags of its device tree).
 * GPIOD_ASIS: the line keeps the boot loader's state until the first reset.
 */
static int dsim_get_gpios(struct dsim_device *dsim)
{
	struct device *dev = dsim->dev;
	struct dsim_resources *res = &dsim->res;

	res->lcd_reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(res->lcd_reset))
		return dev_err_probe(dev, PTR_ERR(res->lcd_reset), "reset gpio\n");

	res->lcd_power[0] = devm_gpiod_get_optional(dev, "power", GPIOD_ASIS);
	if (IS_ERR(res->lcd_power[0]))
		return dev_err_probe(dev, PTR_ERR(res->lcd_power[0]), "power gpio\n");
	if (!res->lcd_power[0])
		dsim_info("This board doesn't support LCD power GPIO");

	return 0;
}

/*
 * Supplies: enabled (reference taken) in probe like the stock driver does;
 * no voltage is ever set.  The 1.6 V rail of the stock code is not named in
 * this board's stock device tree and is not handled.
 */
static int dsim_get_regulator(struct dsim_device *dsim)
{
	struct device *dev = dsim->dev;
	struct dsim_resources *res = &dsim->res;

	res->regulator_30V = devm_regulator_get_optional(dev, "vci");
	if (IS_ERR(res->regulator_30V)) {
		if (PTR_ERR(res->regulator_30V) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(res->regulator_30V), "vci supply\n");
		dsim_err("%s : dsim regulator 3.0V get failed\n", __func__);
		res->regulator_30V = NULL;
	}

	res->regulator_18V = devm_regulator_get_optional(dev, "vddi");
	if (IS_ERR(res->regulator_18V)) {
		if (PTR_ERR(res->regulator_18V) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(res->regulator_18V), "vddi supply\n");
		dsim_err("%s : dsim regulator 1.8V get failed\n", __func__);
		res->regulator_18V = NULL;
	}

	return 0;
}

/* stock does this where it gets the supplies; here after the last defer */
static void dsim_enable_regulators(struct dsim_device *dsim)
{
	struct dsim_resources *res = &dsim->res;
	int ret;

	if (res->regulator_30V) {
		ret = regulator_enable(res->regulator_30V);
		if (ret)
			dsim_err("%s : dsim regulator 3.0V enable failed\n", __func__);
		else
			res->on_30V = true;
	}

	if (res->regulator_18V) {
		ret = regulator_enable(res->regulator_18V);
		if (ret)
			dsim_err("%s : dsim regulator 1.8V enable failed\n", __func__);
		else
			res->on_18V = true;
	}
}

static int dsim_reset_panel(struct dsim_device *dsim)
{
	struct dsim_resources *res = &dsim->res;

	dsim_info("%s +\n", __func__);

	gpiod_direction_output_raw(res->lcd_reset, 1);
	usleep_range(5000, 6000);
	gpiod_set_raw_value(res->lcd_reset, 0);
	usleep_range(5000, 6000);
	gpiod_set_raw_value(res->lcd_reset, 1);
	usleep_range(10000, 11000);

	dsim_dbg("%s -\n", __func__);
	return 0;
}

/* To compare the current with the screen off; the panel stays in reset. */
static bool keep_panel_power;
module_param(keep_panel_power, bool, 0644);
MODULE_PARM_DESC(keep_panel_power, "Leave the panel supplies on while the screen is off");

static int dsim_set_panel_power(struct dsim_device *dsim, bool on)
{
	struct dsim_resources *res = &dsim->res;
	int ret;
	struct panel_private *panel = &dsim->priv;

	dsim_info("%s(%d) +\n", __func__, on);

	if (on) {
		if (panel->lcdConnected == PANEL_DISCONNECTED) {
			dsim_err("%s : PANEL_DISCONNECTED -> Not Apply Panel Power!\n", __func__);
			return 0;
		}

		if (res->regulator_18V) {
			if (!res->on_18V) {
				ret = regulator_enable(res->regulator_18V);
				if (ret) {
					dsim_err("%s : dsim regulator 1.8V enable failed\n", __func__);
					return -EINVAL;
				}
				res->on_18V = true;
			}
			usleep_range(10000, 11000);
		}

		if (res->lcd_power[0]) {
			gpiod_direction_output_raw(res->lcd_power[0], 1);
			usleep_range(10000, 11000);
		}

		if (res->regulator_30V) {
			if (!res->on_30V) {
				ret = regulator_enable(res->regulator_30V);
				if (ret) {
					dsim_err("%s : dsim regulator 3.0V enable failed\n", __func__);
					return -EINVAL;
				}
				res->on_30V = true;
			}
			usleep_range(10000, 11000);
		}
	} else {
		gpiod_direction_output_raw(res->lcd_reset, 0);
		if (keep_panel_power)
			return 0;

		if (res->regulator_30V) {
			if (res->on_30V) {
				ret = regulator_disable(res->regulator_30V);
				if (ret) {
					dsim_err("%s : dsim regulator 3.0V disable failed\n", __func__);
					return -EINVAL;
				}
				res->on_30V = false;
			}
			usleep_range(5000, 6000);
		}

		if (res->lcd_power[0]) {
			gpiod_direction_output_raw(res->lcd_power[0], 0);
			usleep_range(5000, 6000);
		}

		if (res->regulator_18V) {
			if (res->on_18V) {
				ret = regulator_disable(res->regulator_18V);
				if (ret) {
					dsim_err("%s : dsim regulator 1.8V disable failed\n", __func__);
					return -EINVAL;
				}
				res->on_18V = false;
			}
			usleep_range(5000, 6000);
		}
	}

	dsim_dbg("%s(%d) -\n", __func__, on);

	return 0;
}

/*
 * D-PHY of DSIM0: the master half of the M4S4 PHY, whose slave half is
 * CSIS0 of the camera. Its isolation bit in the PMU is shared by the two;
 * the PHY driver clears it only when neither uses the PHY, the job of the
 * reference count in Samsung's phy-exynos-mipi.c. The reset bit (DISP0
 * system register 0x100c bit 2) is this half's own.
 *
 * Switching on a PHY the boot loader left running writes nothing (both
 * bits are already set), so the probe takes the PHY like any later
 * enable, where Samsung's driver skipped the first power-on instead.
 */
static void dsim_phy_power(struct dsim_device *dsim, bool on)
{
	int ret;

	if (dsim->phy_on == on)
		return;

	ret = on ? phy_power_on(dsim->phy) : phy_power_off(dsim->phy);
	if (ret) {
		dsim_err("dphy: power %s failed (%d)\n", on ? "on" : "off", ret);
		return;
	}

	dsim->phy_on = on;
}

/*
 * The link, with or without a power-on and reset of the panel.  Between
 * dsim_link_down() and dsim_link_up(dsim, false) a panel in low power mode
 * shows what is in its memory: supplies and reset line are left alone.
 * After an error the link still has to be taken down again.
 */
int dsim_link_up(struct dsim_device *dsim, bool panel_reset)
{
	int ret, lanes;

	enable_irq(dsim->irq);

	if (panel_reset)
		dsim_set_panel_power(dsim, 1);

	/* DPHY power on */
	dsim_phy_power(dsim, true);

	ret = dsim_reg_set_clocks(dsim->id, &dsim->clks_param.clks,
				  &dsim->lcd_info.dphy_pms, 1);

	lanes = dsim_reg_set_lanes(dsim->id, DSIM_LANE_CLOCK | dsim->data_lane, 1);

	dsim_reg_init(dsim->id, &dsim->lcd_info, dsim->data_lane_cnt,
			&dsim->clks_param.clks);

	if (panel_reset)
		dsim_reset_panel(dsim);

	dsim_reg_start(dsim->id, &dsim->clks_param.clks, DSIM_LANE_CLOCK | dsim->data_lane);

	dsim->state = DSIM_STATE_HSCLKEN;

	if (!dsim->phy_on)
		return -EIO;

	return ret ? ret : lanes;
}

void dsim_link_down(struct dsim_device *dsim)
{
	/* Wait for current read & write CMDs. */
	mutex_lock(&dsim_rd_wr_mutex);
	timer_delete(&dsim->cmd_timer);
	dsim->state = DSIM_STATE_SUSPEND;
	mutex_unlock(&dsim_rd_wr_mutex);

	dsim_reg_stop(dsim->id, DSIM_LANE_CLOCK | dsim->data_lane);
	disable_irq(dsim->irq);

	dsim_phy_power(dsim, false);
}

int dsim_enable(struct dsim_device *dsim)
{
	pr_info("%s ++\n", __func__);

	if (dsim->state == DSIM_STATE_HSCLKEN)
		goto exit_dsim_enable;

	/* as in stock, an error shows in the commands that follow */
	dsim_link_up(dsim, true);

	/*
	 * Panel init commands only (SLEEP_OUT, DSC, TE...).  As in stock
	 * (CONFIG_LCD_DOZE_MODE) DISPLAY_ON is sent by DECON after the first
	 * frame has gone out, see decon_panel_display_on().
	 */
	dsim->req_display_on = false;
	call_panel_ops(dsim, displayon, dsim);

exit_dsim_enable:
	pr_info("%s --\n", __func__);

	return 0;
}

int dsim_disable(struct dsim_device *dsim)
{
	if (dsim->state == DSIM_STATE_SUSPEND)
		goto exit_dsim_disable;

	call_panel_ops(dsim, suspend, dsim);

	dsim_link_down(dsim);

	dsim_set_panel_power(dsim, 0);

exit_dsim_disable:
	dsim_info("-- %s\n", __func__);

	return 0;
}


static int dsim_parse_lcd_info(struct dsim_device *dsim)
{
	u32 res[3];
	struct device_node *node;

#ifdef CONFIG_SUPPORT_CROSS_DOWNLOAD
	if(dsim->priv.panel_type)
		node = of_parse_phandle(dsim->dev->of_node, "lcd_info1", 0);
	else
		node = of_parse_phandle(dsim->dev->of_node, "lcd_info2", 0);
#else
	node = of_parse_phandle(dsim->dev->of_node, "lcd_info", 0);
#endif
	if (!node)
		return -EINVAL;
	of_property_read_u32(node, "mode", &dsim->lcd_info.mode);
	dsim_dbg("%s mode\n", dsim->lcd_info.mode ? "command" : "video");

	of_property_read_u32_array(node, "resolution", res, 2);
	dsim->lcd_info.xres = res[0];
	dsim->lcd_info.yres = res[1];
	dsim_info("LCD(%pOFn) resolution: xres(%d), yres(%d)\n",
			node, res[0], res[1]);

	of_property_read_u32_array(node, "size", res, 2);
	dsim->lcd_info.width = res[0];
	dsim->lcd_info.height = res[1];
	dsim_dbg("LCD size: width(%d), height(%d)\n", res[0], res[1]);

	of_property_read_u32(node, "timing,refresh", &dsim->lcd_info.fps);
	dsim_dbg("LCD refresh rate(%d)\n", dsim->lcd_info.fps);

	of_property_read_u32_array(node, "timing,h-porch", res, 3);
	dsim->lcd_info.hbp = res[0];
	dsim->lcd_info.hfp = res[1];
	dsim->lcd_info.hsa = res[2];
	dsim_dbg("hbp(%d), hfp(%d), hsa(%d)\n", res[0], res[1], res[2]);

	of_property_read_u32_array(node, "timing,v-porch", res, 3);
	dsim->lcd_info.vbp = res[0];
	dsim->lcd_info.vfp = res[1];
	dsim->lcd_info.vsa = res[2];
	dsim_dbg("vbp(%d), vfp(%d), vsa(%d)\n", res[0], res[1], res[2]);

	of_property_read_u32(node, "timing,dsi-hs-clk", &dsim->lcd_info.hs_clk);
	dsim->clks_param.clks.hs_clk = dsim->lcd_info.hs_clk;
	dsim_dbg("requested hs clock(%d)\n", dsim->lcd_info.hs_clk);

	of_property_read_u32_array(node, "timing,pms", res, 3);
	dsim->lcd_info.dphy_pms.p = res[0];
	dsim->lcd_info.dphy_pms.m = res[1];
	dsim->lcd_info.dphy_pms.s = res[2];
	dsim_dbg("p(%d), m(%d), s(%d)\n", res[0], res[1], res[2]);

	of_property_read_u32(node, "timing,dsi-escape-clk", &dsim->lcd_info.esc_clk);
	dsim->clks_param.clks.esc_clk = dsim->lcd_info.esc_clk;
	dsim_dbg("requested escape clock(%d)\n", dsim->lcd_info.esc_clk);

	of_property_read_u32(node, "mic_en", &dsim->lcd_info.mic_enabled);
	dsim_info("mic enabled (%d)\n", dsim->lcd_info.mic_enabled);

	of_property_read_u32(node, "mic_ratio", &dsim->lcd_info.mic_ratio);
	switch (dsim->lcd_info.mic_ratio) {
	case MIC_COMP_RATIO_1_2:
		dsim_info("mic ratio (%s)\n", "MIC_COMP_RATIO_1_2");
		break;
	case MIC_COMP_RATIO_1_3:
		dsim_info("mic ratio (%s)\n", "MIC_COMP_RATIO_1_3");
		break;
	default: /*MIC_COMP_BYPASS*/
		dsim_info("mic ratio (%s)\n", "MIC_COMP_BYPASS");
		break;
	}

	of_property_read_u32(node, "mic_ver", &dsim->lcd_info.mic_ver);
	dsim_dbg("mic version(%d)\n", dsim->lcd_info.mic_ver);

	of_property_read_u32(node, "type_of_ddi", &dsim->lcd_info.ddi_type);
	dsim_dbg("ddi type(%d)\n", dsim->lcd_info.ddi_type);

	of_property_read_u32(node, "dsc_en", &dsim->lcd_info.dsc_enabled);
	dsim_info("dsc is %s\n", dsim->lcd_info.dsc_enabled ? "enabled" : "disabled");

	if (dsim->lcd_info.dsc_enabled) {
		of_property_read_u32(node, "dsc_cnt", &dsim->lcd_info.dsc_cnt);
		dsim_info("dsc count(%d)\n", dsim->lcd_info.dsc_cnt);
		of_property_read_u32(node, "dsc_slice_num", &dsim->lcd_info.dsc_slice_num);
		dsim_info("dsc slice count(%d)\n", dsim->lcd_info.dsc_slice_num);
	}
	of_node_put(node);

	return 0;
}

static int dsim_probe(struct platform_device *pdev)
{
	int ret = 0;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct dsim_device *dsim = NULL;

	dsim = devm_kzalloc(dev, sizeof(struct dsim_device), GFP_KERNEL);
	if (!dsim)
		return -ENOMEM;

	dsim->id = of_alias_get_id(np, "dsim");
	if (dsim->id != 0)
		return dev_err_probe(dev, -EINVAL, "only dsim0 is supported\n");
	dsim_info("dsim(%d) probe start..\n", dsim->id);

	dsim->dev = &pdev->dev;

	dsim->phy = devm_phy_get(dev, "dsim");
	if (IS_ERR(dsim->phy))
		return dev_err_probe(dev, PTR_ERR(dsim->phy), "D-PHY\n");

	ret = dsim_get_gpios(dsim);
	if (ret)
		return ret;

	dsim->priv.disp_type_gpio = devm_gpiod_get_optional(dev, "disp-type", GPIOD_IN);
	if (IS_ERR(dsim->priv.disp_type_gpio))
		return dev_err_probe(dev, PTR_ERR(dsim->priv.disp_type_gpio), "disp-type gpio\n");

	ret = dsim_get_regulator(dsim);
	if (ret)
		return ret;

	ret = dsim_get_clocks(dsim);
	if (ret)
		return ret;

	ret = dsim_panel_ops_init(dsim);
	if (ret) {
		dsim_err("%s : failed to set panel ops\n", __func__);
		return ret;
	}

	call_panel_ops(dsim, early_probe, dsim);

	spin_lock_init(&dsim->slock);

	of_property_read_u32(np, "data_lane_cnt", &dsim->data_lane_cnt);
	dsim_dbg("using data lane count(%d)\n", dsim->data_lane_cnt);

	ret = dsim_parse_lcd_info(dsim);
	if (ret)
		return dev_err_probe(dev, ret, "no panel timing node\n");

	dsim->reg_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsim->reg_base))
		return PTR_ERR(dsim->reg_base);

	/* set using lanes */
	switch (dsim->data_lane_cnt) {
	case 1:
		dsim->data_lane = DSIM_LANE_DATA0;
		break;
	case 2:
		dsim->data_lane = DSIM_LANE_DATA0 | DSIM_LANE_DATA1;
		break;
	case 3:
		dsim->data_lane = DSIM_LANE_DATA0 | DSIM_LANE_DATA1 |
			DSIM_LANE_DATA2;
		break;
	case 4:
		dsim->data_lane = DSIM_LANE_DATA0 | DSIM_LANE_DATA1 |
			DSIM_LANE_DATA2 | DSIM_LANE_DATA3;
		break;
	default:
		dev_info(dsim->dev, "data lane is invalid.\n");
		return -EINVAL;
	}

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	dsim->irq = ret;

	dsim->timing.bps = 0;
	timer_setup(&dsim->cmd_timer, dsim_cmd_fail_detector, 0);
	dsim->state = DSIM_STATE_SUSPEND;

	/*
	 * Everything that can defer is behind us.  Clocks and supplies are
	 * already on (boot loader); take the references.
	 */
	ret = clk_prepare_enable(dsim->res.pclk);
	if (!ret)
		ret = clk_prepare_enable(dsim->res.dphy_esc);
	if (!ret)
		ret = clk_prepare_enable(dsim->res.dphy_byte);
	if (ret)
		return dev_err_probe(dev, ret, "clock enable\n");
	dsim_enable_regulators(dsim);

	/* the register helpers find the device through this pointer */
	dsim0_for_decon = dsim;

	ret = devm_request_irq(dev, dsim->irq, dsim_interrupt_handler, 0,
			       dev_name(dev), dsim);
	if (ret) {
		dev_err(dev, "failed to install irq\n");
		dsim0_for_decon = NULL;
		return ret;
	}

	dsim_info("before: DSIM_CLKCTRL %#x DSIM_CONFIG %#x status %#x\n",
		  dsim_read(dsim->id, DSIM_CLKCTRL), dsim_read(dsim->id, DSIM_CONFIG),
		  dsim_read(dsim->id, DSIM_LINK_STATUS));

	/* Panel power on */
	dsim_set_panel_power(dsim, 1);

	/* DPHY power on (no register change when the boot loader left it on) */
	dsim_phy_power(dsim, true);
	dsim_info("dphy: %s %s\n", dev_name(&dsim->phy->dev),
		  dsim->phy_on ? "on" : "NOT on");

	dsim_reg_set_clocks(dsim->id, &dsim->clks_param.clks, &dsim->lcd_info.dphy_pms, 1);
	dsim_reg_set_lanes(dsim->id, DSIM_LANE_CLOCK | dsim->data_lane, 1);

	/* Goto dsim_init_done when LCD_ON UBOOT is on */
	if (dsim_reg_init(dsim->id, &dsim->lcd_info, dsim->data_lane_cnt,
			&dsim->clks_param.clks) < 0) {
		dsim->handover = true;
		goto dsim_init_done;
	}

	/*
	 * Not left running by the boot loader: this is the cold path of the
	 * stock driver.  Panel reset pulse now; the panel init commands and
	 * DISPLAY_ON follow from DECON's probe (panel displayon).
	 */
	dsim_info("dsim%d: not running at probe, panel reset\n", dsim->id);
	dsim_reset_panel(dsim);

dsim_init_done:
	dsim_reg_start(dsim->id, &dsim->clks_param.clks, DSIM_LANE_CLOCK | dsim->data_lane);

	dsim->state = DSIM_STATE_HSCLKEN;

	/*
	 * Stock ignores the result.  A panel that does not answer is not an
	 * error (lcdConnected is cleared and everything turns into no-ops),
	 * and a failed dimming table is survivable; a missing backlight
	 * device is not, the brightness code dereferences it.
	 */
	ret = call_panel_ops(dsim, probe, dsim);
	if (ret)
		dsim_err("panel probe returned %d\n", ret);
	if (!dsim->priv.bd) {
		ret = ret ? ret : -ENODEV;
		goto err;
	}
	/* TODO: displayon is moved to decon probe only in case of lcd on probe */
	/* call_panel_ops(dsim, displayon, dsim); */

	dsim_clocks_info(dsim);

	dev_info(dev, "mipi-dsi driver(%s mode) has been probed%s.\n",
		dsim->lcd_info.mode == DECON_MIPI_COMMAND_MODE ? "CMD" : "VIDEO",
		dsim->handover ? ", running since the boot loader" : "");

	dsim->req_display_on = true;
	platform_set_drvdata(pdev, dsim);
	dsim->probed = true;

	return 0;

err:
	/* its handler reaches the registers through dsim0_for_decon */
	devm_free_irq(dev, dsim->irq, dsim);
	timer_delete_sync(&dsim->cmd_timer);
	dsim0_for_decon = NULL;
	return ret;
}

static void dsim_shutdown(struct platform_device *pdev)
{
	struct dsim_device *dsim = platform_get_drvdata(pdev);

	if (!dsim)
		return;
	dev_info(&pdev->dev, "%s + state:%d\n", __func__, dsim->state);
	dsim_disable(dsim);
	dev_info(&pdev->dev, "%s -\n", __func__);
}

static const struct of_device_id dsim_match[] = {
	{ .compatible = "samsung,exynos8890-mipi-dsi" },
	{},
};

static struct platform_driver dsim_driver = {
	.probe			= dsim_probe,
	.shutdown		= dsim_shutdown,
	.driver = {
		.name		= "exynos8890-mipi-dsi",
		.of_match_table	= dsim_match,
		.suppress_bind_attrs = true,
	}
};
builtin_platform_driver(dsim_driver);
