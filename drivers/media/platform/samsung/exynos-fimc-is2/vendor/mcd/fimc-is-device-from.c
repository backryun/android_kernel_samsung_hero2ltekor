/*
 * driver for FIMC-IS FROM SPI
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
#include <linux/spi/spi.h>

#include "fimc-is-core.h"
#include "fimc-is-regs.h"
#include "fimc-is-device-from.h"

/*
 * HERO2: this file had Samsung's commands that change the F-ROM of the rear
 * camera module: write enable/disable (0x06, 0x04), page program (0x02),
 * sector and block erase (0x20, 0xD8) and the status read (0x05) that waits
 * for them. They are removed, with everything that called them: this driver
 * only reads the F-ROM. What is left is the read of the manufacturer and
 * device ID (0x90).
 */
int fimc_is_spi_read_module_id(struct fimc_is_spi *spi, void *buf, u16 addr, size_t size)
{
	unsigned char req_data[4] = { 0x90,  };
	int ret;

	ret = fimc_is_spi_rom_command(spi, req_data[0]);
	if (ret)
		return ret;

	req_data[1] = (addr & 0xFF00) >> 8;
	req_data[2] = (addr & 0xFF);

	/* bytes in this order, command and answer under one chip select */
	ret = spi_write_then_read(spi->device, req_data, sizeof(req_data), buf, size);
	if (ret) {
		err("spi sync error - can't read data");
		return -EIO;
	} else {
		return 0;
	}
}
