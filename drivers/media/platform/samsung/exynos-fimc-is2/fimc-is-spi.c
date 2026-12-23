/*
 * driver for FIMC-IS SPI
 *
 * Copyright (c) 2011, Samsung Electronics. All rights reserved
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY
 * or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License
 * for more details.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/sizes.h>
#include <linux/spi/spi.h>

#include "fimc-is-config.h"
#include "fimc-is-core.h"
#include "fimc-is-dt.h"
#include "fimc-is-regs.h"
#include "fimc-is-drivers.h"

#define STREAM_TO_U16(var16, p)	{(var16) = ((u16)(*((u8 *)p+1)) + \
				((u8)(*((u8 *)p) << 8))); }

int fimc_is_spi_s_pin(struct fimc_is_spi *spi, int state)
{
	struct pinctrl_state *ssn_pin;
	struct pinctrl_state *parent_pin;
	int ret = 0, ret2 = 0;

	if (!spi->use_spi_pinctrl)
		return 0;

	switch (state) {
	case SPI_PIN_STATE_HOST:
		parent_pin = spi->parent_pin_fn;
		ssn_pin = spi->pin_ssn_out;
		break;
	case SPI_PIN_STATE_ISP_FW:
		parent_pin = spi->parent_pin_fn;
		ssn_pin = spi->pin_ssn_fn;
		break;
	case SPI_PIN_STATE_IDLE_INPD:
		parent_pin = spi->parent_pin_out;
		ssn_pin = spi->pin_ssn_inpd;
		break;
	case SPI_PIN_STATE_IDLE_INPU:
		parent_pin = spi->parent_pin_out;
		ssn_pin = spi->pin_ssn_inpu;
		break;
	case SPI_PIN_STATE_IDLE:
	default:
		parent_pin = spi->parent_pin_out;
		ssn_pin = spi->pin_ssn_out;
		break;
	}

	ret = pinctrl_select_state(spi->parent_pinctrl, parent_pin);
	if (ret < 0) {
		pr_err("pinctrl_select_state is fail(%d)\n", ret);
	}

	if (ssn_pin != NULL) {
		ret2 = pinctrl_select_state(spi->pinctrl, ssn_pin);
		if (ret2 < 0) {
			pr_err("pinctrl_select_state is fail(%d)\n", ret2);
			ret |= ret2;
		}
	} else {
		info("pinctrl_select_state(%d) is not found", state);
		ret = 0;
	}

	return ret;
}

/*
 * HERO2: Samsung sends these messages as 32-bit words, with cs_change set on
 * the command, and relies on what its own spi-s3c64xx makes of that. With
 * the mainline controller driver the same messages put the command bytes on
 * the wire in the wrong order and release the chip select between command
 * and data. So: plain bytes, and command and data under one chip select
 * (spi_write_then_read() also keeps the buffers safe for DMA).
 *
 * A read is done in pieces because the controller limits the length of one
 * transfer when it uses DMA; each piece is a complete READ command (0x03) at
 * the address where the previous one ended. Nothing here writes to the
 * F-ROM: 0x99 is the flash's reset command, 0x03 its read command.
 */
#define FIMC_IS_SPI_READ_CHUNK	SZ_32K

/*
 * HERO2: the F-ROM holds the rear module's factory calibration and is never
 * changed by this kernel. Every command for it passes this check: one of
 * the commands that only read (0x03 read, 0x90 manufacturer and device ID)
 * or the reset (0x99), and only to the F-ROM's node ("samsung,fimc_is_spi0",
 * spi@14390000). Write enable, program, erase and status commands are not
 * in the list and are refused.
 */
int fimc_is_spi_rom_command(struct fimc_is_spi *spi, u8 cmd)
{
	if (!spi->device) {
		err("spi device is not probed");
		return -ENODEV;
	}

	switch (cmd) {
	case 0x03:
	case 0x90:
	case 0x99:
		break;
	default:
		err("F-ROM command 0x%02x refused: not a read", cmd);
		return -EPERM;
	}

	if (!of_device_is_compatible(spi->device->dev.of_node, "samsung,fimc_is_spi0")) {
		err("F-ROM command 0x%02x refused: %s is not the F-ROM", cmd,
		    dev_name(&spi->device->dev));
		return -EPERM;
	}

	return 0;
}

int fimc_is_spi_reset(struct fimc_is_spi *spi)
{
	int ret;
	unsigned char req_rst[1] = { 0x99 };

	ret = fimc_is_spi_rom_command(spi, req_rst[0]);
	if (ret)
		return ret;

	ret = spi_write_then_read(spi->device, req_rst, sizeof(req_rst), NULL, 0);
	if (ret) {
		err("spi sync error - can't get device information");
		ret = -EIO;
	}

	return ret;
}

int fimc_is_spi_read(struct fimc_is_spi *spi, void *buf, u32 addr, size_t size)
{
	int ret = 0;
	unsigned char req_data[4];
	size_t chunk_max, chunk;
	u8 *rx = buf;

	ret = fimc_is_spi_rom_command(spi, 0x3);
	if (ret)
		return ret;

	chunk_max = min_t(size_t, spi_max_transfer_size(spi->device),
			  FIMC_IS_SPI_READ_CHUNK);

	while (size) {
		chunk = min(size, chunk_max);

		req_data[0] = 0x3;
		req_data[1] = (addr & 0xFF0000) >> 16;
		req_data[2] = (addr & 0xFF00) >> 8;
		req_data[3] = (addr & 0xFF);

		ret = spi_write_then_read(spi->device, req_data,
					  sizeof(req_data), rx, chunk);
		if (ret) {
			err("spi sync error - can't read data");
			ret = -EIO;
			break;
		}

		addr += chunk;
		rx += chunk;
		size -= chunk;
	}

	return ret;
}

static int fimc_is_spi_probe(struct spi_device *device)
{
	int ret = 0;
	struct fimc_is_core *core;
	struct fimc_is_spi *spi;

	dbg_core("%s\n", __func__);

	if (fimc_is_dev == NULL) {
		probe_warn("fimc_is_dev is not yet probed(spi)");
		return -EPROBE_DEFER;
	}

	core = (struct fimc_is_core *)dev_get_drvdata(fimc_is_dev);
	if (!core) {
		probe_err("core is NULL");
		ret = -EINVAL;
		goto p_err;
	}

	/*
	 * HERO2: Samsung sets 48 MHz on the device when it reads the F-ROM's
	 * ID, which then holds for every later transfer (the device tree says
	 * 50 MHz). Same limit here, from the start.
	 */
	if (device->max_speed_hz > 48000000)
		device->max_speed_hz = 48000000;

	if (spi_setup(device)) {
		probe_err("failed to setup spi for fimc_is_spi\n");
		ret = -EINVAL;
		goto p_err;
	}

	if (!strncmp(device->modalias, "fimc_is_spi0", 12)) {
		spi = &core->spi0;
		spi->node = "samsung,fimc_is_spi0";
		spi->device = device;
		ret = fimc_is_spi_parse_dt(spi);
		if (ret) {
			probe_err("[%s] of_fimc_is_spi_dt parse dt failed\n", __func__);
			return ret;
		}
	}

	if (!strncmp(device->modalias, "fimc_is_spi1", 12)) {
		spi = &core->spi1;
		spi->node = "samsung,fimc_is_spi1";
		spi->device = device;
		ret = fimc_is_spi_parse_dt(spi);
		if (ret) {
			probe_err("[%s] of_fimc_is_spi_dt parse dt failed\n", __func__);
			return ret;
		}
	}

p_err:
	probe_info("[SPI] %s(%s):%d\n", __func__, device->modalias, ret);
	return ret;
}

static const struct of_device_id exynos_fimc_is_spi_match[] = {
	{
		.compatible = "samsung,fimc_is_spi0",
	},
	{
		.compatible = "samsung,fimc_is_spi1",
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_fimc_is_spi_match);

/* registered by fimc_is_init(), see fimc-is-core.c */
struct spi_driver fimc_is_spi0_driver = {
	.driver = {
		.name = "fimc_is_spi0",
		.of_match_table = exynos_fimc_is_spi_match,
		.suppress_bind_attrs = true,
	},
	.probe	= fimc_is_spi_probe,
};

struct spi_driver fimc_is_spi1_driver = {
	.driver = {
		.name = "fimc_is_spi1",
		.of_match_table = exynos_fimc_is_spi_match,
		.suppress_bind_attrs = true,
	},
	.probe	= fimc_is_spi_probe,
};
