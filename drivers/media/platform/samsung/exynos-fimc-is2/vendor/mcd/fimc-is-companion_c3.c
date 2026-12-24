/*
 * Samsung Exynos5 SoC series FIMC-IS driver
 *
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/crc32.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <linux/regulator/consumer.h>

#include "fimc-is-binary.h"
#include "fimc-is-sec-define.h"

#ifdef CONFIG_COMPANION_DCDC_USE
#include "fimc-is-fan53555.h"
#include "fimc-is-ncp6335b.h"
#endif

#include "fimc-is-config.h"
#include "fimc-is-i2c.h"
#include "fimc-is-core.h"
#include "fimc-is-companion.h"
#include "fimc-is-companion_address_c3.h"
#include "fimc-is-device-ischain.h"
#include "fimc-is-regs.h"
#include "fimc-is-vender-specific.h"
#include "fimc-is-supply.h"


#define COMP_FW_EVT0			"companion_fw_evt0.bin"
#define COMP_FW_SDCARD			"companion_fw.bin"
#define COMP_SETFILE_MASTER_SDCARD	"companion_master_setfile.bin"
#define COMP_SETFILE_MODE_SDCARD	"companion_mode_setfile.bin"
#define COMP_LSC			"lsc"
#define COMP_PDAF_SHAD			"pdaf_shad"
#define COMP_DEFAULT_LSC		"companion_default_lsc.bin"

#define FIMC_IS_COMPANION_FW_START_ADDR			(0x00080000)
#define FIMC_IS_COMPANION_CAL_START_ADDR		(0x0003F5E0)
#define FIMC_IS_COMPANION_CAL_SIZE			(0x8A20)
#define FIMC_IS_COMPANION_CRC_ENABLE_ADDR		(0x6C00)
#define FIMC_IS_COMPANION_CRC_START_ADDR		(0x6C04)
#define FIMC_IS_COMPANION_CRC_SIZE_ADDR			(0x6C08)
#define FIMC_IS_COMPANION_CRC_DATA_ADDR			(0x6C0C)
#define FIMC_IS_COMPANION_CRC_FINISH_ADDR		(0x6C14)

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
#define FIMC_IS_COMPANION_FIRMWARE_CRC32_ADDR		(0x00)
#define FIMC_IS_COMPANION_PDAF_SHAD_CRC32_ADDR		(0x04)
#define FIMC_IS_COMPANION_LSC_MAIN_GRID_CRC32_ADDR	(0x08)
#define FIMC_IS_COMPANION_LSC_FRONT_GRID_CRC32_ADDR	(0x0C)
#define FIMC_IS_COMPANION_SIGNATURE_ADDR		(0x0002)
#define FIMC_IS_COMPANION_SIGNATURE_1ST_VALUE		(0x00A0)
#define FIMC_IS_COMPANION_SIGNATURE_2ND_VALUE_EVT0	(0x10A0)
#define FIMC_IS_COMPANION_SIGNATURE_2ND_VALUE_EVT1	(0x10A1)
#define FIMC_IS_COMPANION_VALID_CRC			(0x0001)
#endif

#define FIMC_IS_COMPANION_HOST_INTRP_FLASH_CMD		(0x6806)
#define FIMC_IS_COMPANION_LSC_ADDR			(0x000CE810)
#define FIMC_IS_COMPANION_LSC_SIZE			5880
#define FIMC_IS_COMPANION_LSC_PARAMETER_ADDR		(0x000CFF0C)
#define FIMC_IS_COMPANION_LSC_PARAMETER_SIZE		228
#define FIMC_IS_COMPANION_LSC_ADDR_FRONT		(0x000CD020)
#define FIMC_IS_COMPANION_LSC_SIZE_FRONT		5880
#define FIMC_IS_COMPANION_LSC_PARAMETER_ADDR_FRONT	(0x000CE71C)
#define FIMC_IS_COMPANION_LSC_PARAMETER_SIZE_FRONT	228
#define FIMC_IS_COMPANION_PDAF_SHAD_ADDR		(0x000CCBDC)
#define FIMC_IS_COMPANION_PDAF_SHAD_SIZE		1056

#define FIMC_IS_COMPANION_FW_EVT1
#define FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR   (0x0044)

#define COMP_SETFILE_VIRSION_SIZE			16
#define COMP_MAGIC_NUMBER				(0x73c1)

#define FIMC_IS_COMPANION_LSC_I0_SIZE			8
#define FIMC_IS_COMPANION_LSC_J0_SIZE			8
#define FIMC_IS_COMPANION_LSC_A_SIZE			16
#define FIMC_IS_COMPANION_LSC_K4_SIZE			16
#define FIMC_IS_COMPANION_LSC_SCALE_SIZE		8
#define FIMC_IS_COMPANION_GRASTUNING_AWBASHCORD_SIZE        14
#define FIMC_IS_COMPANION_GRASTUNING_AWBASHCORDINDEXES_SIZE 14
#define FIMC_IS_COMPANION_GRASTUNING_GASALPHA_SIZE          56
#define FIMC_IS_COMPANION_GRASTUNING_GASBETA_SIZE           56
#define FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORALPHA_SIZE   8
#define FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORBETA_SIZE    8
#define FIMC_IS_COMPANION_GRASTUNING_GASINDOORALPHA_SIZE    8
#define FIMC_IS_COMPANION_GRASTUNING_GASINDOORBETA_SIZE     8
#define FIMC_IS_COMPANION_COEF_OFFSET_R_SIZE     2
#define FIMC_IS_COMPANION_COEF_OFFSET_G_SIZE     2
#define FIMC_IS_COMPANION_COEF_OFFSET_B_SIZE     2
#define FIMC_IS_COMPANION_WCOEF1_SIZE	10
#define FIMC_IS_COMPANION_AF_INF_SIZE	2
#define FIMC_IS_COMPANION_AF_MACRO_SIZE	2
#define LITTLE_ENDIAN 0
#define BIG_ENDIAN 1

extern bool companion_lsc_isvalid;
extern bool companion_front_lsc_isvalid;
extern bool crc32_c1_check;
extern bool crc32_c1_check_front;
extern bool is_dumped_c1_fw_loading_needed;
#ifdef CONFIG_COMPANION_FACTORY_VALIDATION
extern int comp_fac_i2c_check;
extern u16 comp_fac_valid_check;
#endif
static u16 companion_ver;
bool pdaf_shad_valid;

/* HERO2: what this file sent and what the last load found, for the companion test */
static struct fimc_is_comp_stat comp_stat;

void fimc_is_comp_stat_reset(void)
{
	memset(&comp_stat, 0, sizeof(comp_stat));
	comp_stat.fw_crc = 1;
	comp_stat.crc = 1;
}

void fimc_is_comp_get_stat(struct fimc_is_comp_stat *st)
{
	*st = comp_stat;
	st->version = companion_ver;
}

enum {
        COMPANION_FW = 0,
        COMPANION_MASTER,
        COMPANION_MODE,
        COMPANION_CAL,
};

/*
 * HERO2: the companion chip is the only device on the second camera SPI
 * port (spi@143a0000, its node compatible "samsung,fimc_is_spi1"). The
 * first port (spi@14390000, "samsung,fimc_is_spi0") has the rear module's
 * F-ROM with the factory calibration, for which the companion's write
 * command, 0x02, is a page program. Every SPI message of this file is
 * checked here before it goes out: only to the companion's node, and only
 * on a bus without the F-ROM. The same for the companion's I2C port (node
 * "samsung,fimc_is_i2c0"): never a bus with the front module's EEPROM.
 * The node that passed is remembered (device tree nodes stay), so the
 * check costs a comparison per message.
 */
static bool fimc_is_comp_node_ok(struct device_node *np, const char *compat,
				 const char *forbidden)
{
	struct device_node *bus, *other;

	if (!np || !of_device_is_compatible(np, compat))
		return false;

	bus = of_get_parent(np);
	other = bus ? of_get_compatible_child(bus, forbidden) : NULL;
	of_node_put(other);
	of_node_put(bus);

	return bus && !other;
}

static bool fimc_is_comp_spi_target(struct spi_device *spi)
{
	static struct device_node *checked;

	if (spi && spi->dev.of_node && spi->dev.of_node == READ_ONCE(checked))
		return true;

	if (!spi || !fimc_is_comp_node_ok(spi->dev.of_node, "samsung,fimc_is_spi1",
					  "samsung,fimc_is_spi0")) {
		pr_err_ratelimited("[@][COMP] SPI message refused: %s is not the companion\n",
				   spi ? dev_name(&spi->dev) : "no device");
		comp_stat.refused++;
		return false;
	}

	WRITE_ONCE(checked, spi->dev.of_node);
	return true;
}

static bool fimc_is_comp_i2c_target(struct i2c_client *client)
{
	static struct device_node *checked;

	if (client && client->dev.of_node && client->dev.of_node == READ_ONCE(checked))
		return true;

	if (!client || !fimc_is_comp_node_ok(client->dev.of_node, "samsung,fimc_is_i2c0",
					     "samsung,front-eeprom-i2c")) {
		pr_err_ratelimited("[@][COMP] I2C transfer refused: %s is not the companion\n",
				   client ? dev_name(&client->dev) : "no device");
		comp_stat.refused++;
		return false;
	}

	WRITE_ONCE(checked, client->dev.of_node);
	return true;
}

/* for the companion test: both ports pass the check */
int fimc_is_comp_check_targets(struct fimc_is_core *core)
{
	if (!core->spi1.device || !core->client0)
		return -ENODEV;

	if (!fimc_is_comp_spi_target(core->spi1.device) ||
	    !fimc_is_comp_i2c_target(core->client0))
		return -EPERM;

	return 0;
}

/*
 * HERO2: Samsung sends the command of a read as one 32-bit word and reads
 * the data as one 16-bit word (then swaps its bytes), with cs_change on the
 * command, and relies on what its own spi-s3c64xx makes of that (the bytes
 * on the wire in memory order, one chip select). With the mainline
 * controller driver the words go out in the wrong byte order, as found for
 * the F-ROM (fimc-is-spi.c) and, on the earlier 5.10 port, for this chip.
 * So: plain bytes in wire order, command and data under one chip select,
 * at Samsung's 12.5 MHz. The value is big-endian on the wire.
 */
static int fimc_is_comp_spi_single_read(struct fimc_is_core *core, u16 addr, u16 *data)
{
	int ret = 0;
	u8 tx_buf[4];
	u8 rx_buf[2] = { };
	struct spi_transfer t[2] = { };
	struct spi_device *spi;

	if (WARN_ON(!core->spi1.device))
		return -EINVAL;

	spi = core->spi1.device;
	if (!fimc_is_comp_spi_target(spi))
		return -EPERM;

	tx_buf[0] = 0x03; /* read cmd */
	tx_buf[1] = (addr >> 8) & 0xFF; /* address */
	tx_buf[2] = (addr >> 0) & 0xFF; /* address */
	tx_buf[3] = 0xFF; /* 8-bit dummy */

	t[0].tx_buf = tx_buf;
	t[0].len = sizeof(tx_buf);
	t[0].bits_per_word = 8;
	t[0].speed_hz = 12500000;

	t[1].rx_buf = rx_buf;
	t[1].len = sizeof(rx_buf);
	t[1].bits_per_word = 8;
	t[1].speed_hz = 12500000;

	comp_stat.spi_msgs++;
	comp_stat.spi_bytes += sizeof(tx_buf) + sizeof(rx_buf);
	ret = spi_sync_transfer(spi, t, ARRAY_SIZE(t));
	if (ret)
		err("spi sync error - can't read data");

	*data = (rx_buf[0] << 8) | rx_buf[1];

	return ret;
}

static int fimc_is_comp_spi_single_write(struct spi_device *spi, u16 addr, u16 data)
{
	int ret = 0;
	u8 tx_buf[5];

	if (!fimc_is_comp_spi_target(spi))
		return -EPERM;

	tx_buf[0] = 0x02; /* write cmd */
	tx_buf[1] = (addr >> 8) & 0xFF; /* address */
	tx_buf[2] = (addr >> 0) & 0xFF; /* address */
	tx_buf[3] = (data >>  8) & 0xFF; /* data */
	tx_buf[4] = (data >>  0) & 0xFF; /* data */

	spi->bits_per_word = 8;
	comp_stat.spi_msgs++;
	comp_stat.spi_bytes += 5;
	ret = spi_write(spi, &tx_buf[0], 5);
	if (ret)
		err("spi sync error - can't read data");

	return ret;
}

/*
 * HERO2: bytes in wire order, see fimc_is_comp_spi_single_read(). The
 * controller driver fills and empties the FIFO one word at a time. With words
 * of one byte that takes longer than the transfer itself, so send whole
 * 32-bit words where the length allows it. The controller sends the high byte
 * of a word first: swap them. Changes @buf.
 *
 * The controller driver cuts a transfer of 256 bytes, the size of the FIFO,
 * or more into pieces of 255. That is no whole number of words, such a piece
 * never ends, and only the result of the last piece is reported. So stay
 * below 255.
 */
#define FIMC_IS_COMP_SPI_MSG_MAX	252

static bool fimc_is_comp_spi_bytes;	/* words failed: bytes from now on */

static int fimc_is_comp_spi_send(struct spi_device *spi, u8 *buf, size_t len)
{
	struct spi_transfer t = { .tx_buf = buf, .len = len, .bits_per_word = 8 };
	int ret;

	if (!(len % 4) && len <= FIMC_IS_COMP_SPI_MSG_MAX &&
	    !READ_ONCE(fimc_is_comp_spi_bytes)) {
		swab32_array((u32 *)buf, len / 4);
		t.bits_per_word = 32;
	}

	comp_stat.spi_msgs++;
	comp_stat.spi_bytes += len;
	ret = spi_sync_transfer(spi, &t, 1);
	if (ret && t.bits_per_word == 32) {
		err("%zu bytes in 32-bit words failed (%d), bytes from now on", len, ret);
		WRITE_ONCE(fimc_is_comp_spi_bytes, true);
	}
	return ret;
}

/* Burst mode: <command><address><data data data ...>
 * Burst width: Maximun value is 512.
 */
static int fimc_is_comp_spi_burst_write(struct spi_device *spi,
	u8 *buf, size_t size, size_t burst_width, int endian)
{
	int ret = 0;
	ulong i = 0, j = 0;
	u8 tx_buf[512] __aligned(4);
	size_t burst_size;

	if (!fimc_is_comp_spi_target(spi))
		return -EPERM;

	burst_width = min_t(size_t, burst_width, FIMC_IS_COMP_SPI_MSG_MAX);

	/* check multiples of 2 */
	burst_width = ((burst_width + 2 - 1) / 2 * 2) - 3;

	burst_size = size / burst_width * burst_width;

	for (i = 0; i < burst_size; i += burst_width) {
		tx_buf[0] = 0x02; /* write cmd */
		tx_buf[1] = 0x6F; /* address */
		tx_buf[2] = 0x12; /* address */
		if (endian == LITTLE_ENDIAN) {
			for (j = 0; j < burst_width; j++)
				tx_buf[j + 3] = *(buf + i + j); /* data for big endian */
		} else if (endian == BIG_ENDIAN) {
			for (j = 0; j < burst_width; j += 2) {
				tx_buf[j + 3] = *(buf + i + j + 1); /* data for little endian */
				tx_buf[j + 4] = *(buf + i + j);
			}
		}

		ret = fimc_is_comp_spi_send(spi, tx_buf, j + 3);
		if (ret) {
			err("spi write error - can't write data");
			goto p_err;
		}
	}

	tx_buf[0] = 0x02; /* write cmd */
	tx_buf[1] = 0x6F; /* address */
	tx_buf[2] = 0x12; /* address */
	if (endian == LITTLE_ENDIAN) {
		for (j = 0; j < (size - burst_size); j ++) {
			tx_buf[j + 3] = *(buf + i + j); /* data for big endian */
		}
	} else if (endian == BIG_ENDIAN) {
		for (j = 0; j < (size - burst_size); j += 2) {
			tx_buf[j + 3] = *(buf + i + j + 1); /* data for little endian */
			tx_buf[j + 4] = *(buf + i + j);
		}
	}

	ret = fimc_is_comp_spi_send(spi, tx_buf, j + 3);
	if (ret)
		err("spi write error - can't write data");


p_err:
	return ret;
}

static int fimc_is_comp_i2c_read(struct i2c_client *client, u16 addr, u16 *data)
{
	int err;
	u8 rxbuf[2], txbuf[2];
	struct i2c_msg msg[2];

	if (!fimc_is_comp_i2c_target(client))
		return -EPERM;

	rxbuf[0] = (addr & 0xff00) >> 8;
	rxbuf[1] = (addr & 0xff);

	msg[0].addr = client->addr;
	msg[0].flags = 0;
	msg[0].len = 2;
	msg[0].buf = rxbuf;

	msg[1].addr = client->addr;
	msg[1].flags = I2C_M_RD;
	msg[1].len = 2;
	msg[1].buf = txbuf;

	comp_stat.i2c_msgs++;
	err = i2c_transfer(client->adapter, msg, 2);
	if (unlikely(err != 2)) {
		err("%s: register read fail", __func__);
		return -EIO;
	}

	*data = ((txbuf[0] << 8) | txbuf[1]);
	return 0;
}

static int __used fimc_is_comp_i2c_write(struct i2c_client *client ,u16 addr, u16 data)
{
        int retries = I2C_RETRY_COUNT;
        int ret = 0, err = 0;
        u8 buf[4] = {0,};
        struct i2c_msg msg = {
                .flags  = 0,
                .len    = 4,
                .buf    = buf,
        };

        if (!fimc_is_comp_i2c_target(client))
                return -EPERM;

        msg.addr = client->addr;
        buf[0] = addr >> 8;
        buf[1] = addr;
        buf[2] = data >> 8;
        buf[3] = data & 0xff;

        do {
                comp_stat.i2c_msgs++;
                ret = i2c_transfer(client->adapter, &msg, 1);
                if (likely(ret == 1))
                        break;

                usleep_range(10000,11000);
                err = ret;
        } while (--retries > 0);

        /* Retry occured */
        if (unlikely(retries < I2C_RETRY_COUNT)) {
                err("i2c_write: error %d, write (%04X, %04X), retry %d",
                        err, addr, data, I2C_RETRY_COUNT - retries);
        }

        if (unlikely(ret != 1)) {
                err("I2C does not work\n");
                return -EIO;
        }

        return 0;
}

static int fimc_is_comp_single_write(struct fimc_is_core *core , u16 addr, u16 data)
{
	int ret = 0;

#ifdef USE_SPI
	struct spi_device *device = core->spi1.device;
	ret = fimc_is_comp_spi_single_write(device, addr, data);
	if (ret) {
		err("spi_single_write() fail");
	}
#else
	struct i2c_client *client = core->client0;
	fimc_is_s_int_comb_isp(core, true, INTMR2_INTMCIS22); /* interrupt on */
	ret = fimc_is_comp_i2c_write(client, addr, data);
	if (ret) {
		err("i2c write fail");
	}
	fimc_is_s_int_comb_isp(core, false, INTMR2_INTMCIS22); /* interrupt off */
#endif

	return ret;
}

static int fimc_is_comp_single_read(struct fimc_is_core *core , u16 addr, u16 *data)
{
	int ret = 0;
//#ifdef USE_SPI
#if 1
	ret = fimc_is_comp_spi_single_read(core, addr, data);
	if (ret) {
		err("spi_single_read() fail");
	}
#else
	struct i2c_client *client = core->client0;
	fimc_is_s_int_comb_isp(core, true, INTMR2_INTMCIS22); /* I2C0 interrupt on */
	ret = fimc_is_comp_i2c_read(client, addr, data);
	if (ret) {
		err("i2c read fail");
	}
	fimc_is_s_int_comb_isp(core, false, INTMR2_INTMCIS22); /* I2C0 interrupt off */
#endif

	return ret;
}

int fimc_is_comp_get_crc(struct fimc_is_core *core, u32 addr, int size, char* crc)
{
	int ret = 0;
	int fail_count = 0;
	int retry_count = 1000;
	u16 data[2];

	data[0] = 0xffff;
	data[1] = 0xffff;

	/* set CRC32 seed */
	ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_DATA_ADDR, 0x0000);
	if (ret) {
		fail_count++;
		err("CRC_DATA_ADDR write fail");
	}
	ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_DATA_ADDR + 2, 0x0000);
	if (ret) {
		fail_count++;
		err("CRC_DATA_ADDR + 2 write fail");
	}

	/* set Start Address of memory */
	if (addr == FIMC_IS_COMPANION_FW_START_ADDR) {
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_START_ADDR, 0x0000);
		if (ret) {
			fail_count++;
			err("CRC_START_ADDR write fail");
		}
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_START_ADDR + 2, 0x0000);
		if (ret) {
			fail_count++;
			err("CRC_START_ADDR + 2 write fail");
		}
	} else {
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_START_ADDR, (u16) ((addr - 0x80000) & 0x0000FFFF));
		if (ret) {
			fail_count++;
			err("CRC_START_ADDR write fail");
		}
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_START_ADDR + 2, 
										(u16) (((addr - 0x80000) & 0xFFFF0000) >> 16));
		if (ret) {
			fail_count++;
			err("CRC_START_ADDR + 2 write fail");
		}
	}

	/* set Size in bytes */
	ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_SIZE_ADDR, (u16) (size & 0x0000FFFF));
	if (ret) {
		fail_count++;
		err("CRC_SIZE_ADDR write fail");
	}
	ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_SIZE_ADDR + 2, (u16) ((size & 0xFFFF0000) >> 16));
	if (ret) {
		fail_count++;
		err("CRC_SIZE_ADDR + 2 write fail");
	}    

	/* start CRC calculation */
	ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_ENABLE_ADDR, 0x0001);
	if (ret) {
		fail_count++;
		err("CRC_ENABLE_ADDR write fail");
	}

	/* wating CRC finish. Until 0x0001 */
	while (retry_count--) {
		ret = fimc_is_comp_single_read(core, FIMC_IS_COMPANION_CRC_FINISH_ADDR, &data[0]);
		if (ret) {
			err("CRC_FINISH_ADDR read fail %d", retry_count);
		}

		if (data[0] == 0x0001) {
			info("%s: CRC calculation finish(%d)!\n", __func__, retry_count);

			/* stop CRC routine */
			ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_CRC_ENABLE_ADDR, 0x0000);
			if (ret) {
				fail_count++;
				err("CRC_ENABLE_ADDR write fail");
			}
			break;
		}
		usleep_range(1000, 1000);
	}

	/* read CRC calculation result */
	if (retry_count <= 0) {
		fail_count++;
		err("CRC calculation is not finished!");
	} else {
		ret = fimc_is_comp_single_read(core, FIMC_IS_COMPANION_CRC_DATA_ADDR, &data[0]);
		if (ret) {
			fail_count++;
			err("API_SFLASH_CRC32 read fail");
		}
		ret = fimc_is_comp_single_read(core, FIMC_IS_COMPANION_CRC_DATA_ADDR + 2, &data[1]);
		if (ret) {
			fail_count++;
			err("API_SFLASH_CRC32 + 2 read fail");
		}
		memcpy(crc, &data[0], 2);
		memcpy(crc + 2, &data[1], 2);
	}

	if (fail_count)
		ret = -1;
	else
		ret = 0;

	return ret;
}

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
static int fimc_is_comp_compare_crc_value(char* v1, char* v2)
{
	int ret = 0;

	if (memcmp((const void *)v1, (const void *)v2, FIMC_IS_COMPANION_CRC_SIZE)) {
		info("value is not same!\n");
		info("Value 1 = 0x%02x%02x%02x%02x\n",
				v1[0], v1[1], v1[2], v1[3]);
		info("Value 2 = 0x%02x%02x%02x%02x\n",
				v2[0], v2[1], v2[2], v2[3]);
		ret = -EINVAL;
		goto p_err;
	}

p_err:
	return ret;
}

static int fimc_is_comp_check_signature(struct fimc_is_core *core, u16 addr, char* value)
{
	int ret = 0;
	u16 data;

	ret = fimc_is_comp_single_read(core, addr, &data);
	if (ret) {
		err("Check Signature read fail");
		return -EINVAL;
	}

	if (memcmp((const void *)value, (const void *)&data, 2)) {
		err("0x%04x signature is not same!\n", addr);
		info("0x%04x signature = 0x%02x%02x\n",
				addr, value[0], value[1]);
		info("companion signature = 0x%04x\n", data);
		ret = -EINVAL;
		goto p_err;
	} else {
		info("0x%04x signature is same!\n", addr);
	}

p_err:
	return ret;
}
#endif

static int fimc_is_comp_check_crc32(struct fimc_is_core *core, u32 addr, int size, char* crc32)
{
	int ret = 0;
	char calc_crc[FIMC_IS_COMPANION_CRC_SIZE];

	ret = fimc_is_comp_get_crc(core, addr, size, calc_crc);
	if (ret) {
		err("fimc_is_comp_get_crc(0x%08x) fail", addr);
		ret = -EINVAL;
		goto p_err;
	}

	if (memcmp((const void *)crc32, (const void *)calc_crc, FIMC_IS_COMPANION_CRC_SIZE)) {
		err("0x%08x crc32 is not same!\n", addr);
		info("0x%08x crc32 = 0x%02x%02x%02x%02x\n",
				addr, crc32[0], crc32[1], crc32[2], crc32[3]);
		info("companion crc32 = 0x%02x%02x%02x%02x\n",
				calc_crc[0],
				calc_crc[1],
				calc_crc[2],
				calc_crc[3]);
		ret = -EINVAL;
		goto p_err;
	} else {
		info("0x%08x crc32 is same!\n", addr);
	}

p_err:
	return ret;
}

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
int fimc_is_comp_check_crc_with_signature(struct fimc_is_core *core)
{
	int ret = 0;
	struct fimc_is_from_info *sysfs_finfo;
	struct fimc_is_companion_retention *ret_data;
	struct fimc_is_vender_specific *specific;
	char *cal_buf;
	char *pcalc_crc;
	char calc_crc[FIMC_IS_COMPANION_CRC_SIZE * FIMC_IS_COMPANION_CRC_OBJECT];
	char firmware_crc[FIMC_IS_COMPANION_CRC_SIZE];
	char pdaf_shad_crc[FIMC_IS_COMPANION_CRC_SIZE];
	char lsc_main_grid_crc[FIMC_IS_COMPANION_CRC_SIZE];
	char lsc_front_grid_crc[FIMC_IS_COMPANION_CRC_SIZE];
	u16 data[2];
	int i;

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	char isValid[2];
#endif

	pcalc_crc = calc_crc;

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN)
	fimc_is_comp_single_write(core, 0x642C, 0x2000);
	fimc_is_comp_single_write(core, 0x642E, 0xB72C);
#elif defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	fimc_is_comp_single_write(core, 0x642C, 0x000C);
	fimc_is_comp_single_write(core, 0x642E, 0xCBB0);
	fimc_is_comp_single_read(core, 0x6F12, &data[0]);
	fimc_is_comp_single_read(core, 0x6F12, &data[1]);
	memcpy(pcalc_crc, &data[0], 2);
	isValid[0] = (FIMC_IS_COMPANION_VALID_CRC & 0x00ff);
	isValid[1] = (FIMC_IS_COMPANION_VALID_CRC & 0xff00) >> 8;
	if (memcmp((const void *)pcalc_crc, (const void *)isValid, 2)) {
		info("crc is not valid! do not check crc.\n");
		info("Companion Valid = 0x%02x\n", pcalc_crc[0]);
		return 0;
	}
#endif
	for (i = 0; i < FIMC_IS_COMPANION_CRC_OBJECT; i++) {
		fimc_is_comp_single_read(core, 0x6F12, &data[0]);
		fimc_is_comp_single_read(core, 0x6F12, &data[1]);
		memcpy(pcalc_crc, &data[1], 2);
		memcpy(pcalc_crc + 2, &data[0], 2);
		pcalc_crc += 4;
	}

	memcpy(firmware_crc,
		calc_crc + FIMC_IS_COMPANION_FIRMWARE_CRC32_ADDR,
		FIMC_IS_COMPANION_CRC_SIZE);
	memcpy(pdaf_shad_crc,
		calc_crc + FIMC_IS_COMPANION_PDAF_SHAD_CRC32_ADDR,
		FIMC_IS_COMPANION_CRC_SIZE);
	memcpy(lsc_main_grid_crc,
		calc_crc + FIMC_IS_COMPANION_LSC_MAIN_GRID_CRC32_ADDR,
		FIMC_IS_COMPANION_CRC_SIZE);
	memcpy(lsc_front_grid_crc,
		calc_crc + FIMC_IS_COMPANION_LSC_FRONT_GRID_CRC32_ADDR,
		FIMC_IS_COMPANION_CRC_SIZE);

	specific = core->vender.private_data;
	ret_data = &specific->retention_data;

	ret = fimc_is_comp_compare_crc_value(firmware_crc, ret_data->firmware_crc32);
	if (ret < 0) {
		info("firmware crc is not same!\n");
		return ret;
	}

	if (core->current_position == SENSOR_POSITION_REAR) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		fimc_is_sec_get_cal_buf(&cal_buf);
	} else {
		fimc_is_sec_get_sysfs_finfo_front(&sysfs_finfo);
		fimc_is_sec_get_front_cal_buf(&cal_buf);
	}

	if (fimc_is_sec_check_from_ver(core, core->current_position)) {
		if(core->current_position == SENSOR_POSITION_REAR) {
			if (companion_lsc_isvalid) {
				ret = fimc_is_comp_compare_crc_value(lsc_main_grid_crc,
					&cal_buf[sysfs_finfo->lsc_gain_crc_addr]);
				if (ret < 0) {
					info("LSC MAIN GRID crc is not same!\n");
					return ret;
				}
			}
			if (pdaf_shad_valid) {
				ret = fimc_is_comp_compare_crc_value(pdaf_shad_crc,
					&cal_buf[sysfs_finfo->pdaf_shad_crc_addr]);
				if (ret < 0) {
					info("PDAF SHAD crc is not same!\n");
					return ret;
				}
			}
		} else {
			if (companion_front_lsc_isvalid ) {
				ret = fimc_is_comp_compare_crc_value(lsc_front_grid_crc,
					&cal_buf[sysfs_finfo->lsc_gain_crc_addr]);
			}
			if (ret < 0) {
				info("LSC FRONT GRID crc is not same!\n");
				return ret;
			}
		}
	}

	return ret;
}
#endif

int fimc_is_comp_check_cal_crc(struct fimc_is_core *core)
{
	int ret = 0;
	struct fimc_is_from_info *sysfs_finfo;
	char *cal_buf;

	if (core->current_position == SENSOR_POSITION_REAR) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		fimc_is_sec_get_cal_buf(&cal_buf);
	} else {
		fimc_is_sec_get_sysfs_finfo_front(&sysfs_finfo);
		fimc_is_sec_get_front_cal_buf(&cal_buf);
	}

	if (fimc_is_sec_check_from_ver(core, core->current_position)) {
		if(core->current_position == SENSOR_POSITION_REAR) {
			if (companion_lsc_isvalid) {
				ret = fimc_is_comp_check_crc32(core,
					FIMC_IS_COMPANION_LSC_ADDR,
					FIMC_IS_COMPANION_LSC_SIZE,
					&cal_buf[sysfs_finfo->lsc_gain_crc_addr]);
			}
			if (pdaf_shad_valid) {
				ret |= fimc_is_comp_check_crc32(core,
					FIMC_IS_COMPANION_PDAF_SHAD_ADDR,
					FIMC_IS_COMPANION_PDAF_SHAD_SIZE,
					&cal_buf[sysfs_finfo->pdaf_shad_crc_addr]);
			}
		} else {
			if (companion_front_lsc_isvalid ) {
				ret = fimc_is_comp_check_crc32(core,
					FIMC_IS_COMPANION_LSC_ADDR_FRONT,
					FIMC_IS_COMPANION_LSC_SIZE_FRONT,
					&cal_buf[sysfs_finfo->lsc_gain_crc_addr]);
			}
		}
	}

	return ret;
}

/*
 * HERO2: Samsung also takes these binaries from /data/media/0 (non-ship
 * builds) and, for the firmware, from the file that the F-ROM's copy was
 * dumped into. Files are not read here: the F-ROM's copy is taken from the
 * memory fimc_is_sec_read_companion_fw() left it in, everything else comes
 * from request_firmware().
 */
static int fimc_is_comp_load_binary(struct fimc_is_core *core, char *name, int bin_type)
{
	int ret = 0;
	size_t size = 0;
	const struct firmware *fw_blob = NULL;
	const u8 *src = NULL;
	ulong i;
	u8 *buf = NULL;
	u32 data, cal_addr;
	char version_str[60];
	u16 addr1, addr2;
	char companion_rev[12] = {0, };
	struct fimc_is_from_info *sysfs_finfo;
	struct fimc_is_from_info *sysfs_pinfo;
	struct fimc_is_companion_retention *ret_data;
	struct fimc_is_vender_specific *specific;
	int retry_count = 0;
	ktime_t t0 = ktime_get();

	if (WARN_ON(!core || !core->pdev || !core->preproc.pdev || !name))
		return -EINVAL;

	specific = core->vender.private_data;
	ret_data = &specific->retention_data;
	fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
	fimc_is_sec_get_sysfs_pinfo(&sysfs_pinfo);

	if (is_dumped_c1_fw_loading_needed && bin_type == COMPANION_FW) {
		ret = fimc_is_sec_dump_get(FIMC_IS_SEC_DUMP_COMPANION_FW, &src, &size);
		if (ret) {
			warn("the F-ROM's copy of %s is not in memory", sysfs_finfo->load_c1_fw_name);
			return -EIO;
		}
		info("start, F-ROM copy of %s, size %zu Bytes\n", sysfs_finfo->load_c1_fw_name, size);
	} else {
		retry_count = 3;
		ret = request_firmware(&fw_blob, name, &core->preproc.pdev->dev);
		while (--retry_count && ret == -EAGAIN) {
			err("request_firmware retry(count:%d)", retry_count);
			ret = request_firmware(&fw_blob, name, &core->preproc.pdev->dev);
		}

		if (ret) {
			err("request_firmware is fail(ret:%d). fw name: %s", ret, name);
			return -EINVAL;
		}

		src = fw_blob->data;
		size = fw_blob->size;
	}

	if (size < 16 || size < COMP_SETFILE_VIRSION_SIZE) {
		err("%s is too small (%zu)", name, size);
		ret = -EINVAL;
		goto p_err;
	}

	buf = vmalloc(size);
	if (!buf) {
		err("failed to allocate memory");
		ret = -ENOMEM;
		goto p_err;
	}
	memcpy(buf, src, size);

	if (bin_type == COMPANION_FW) {
		if (!fw_blob) {
			strncpy(sysfs_pinfo->concord_header_ver, buf + size - 16, FIMC_IS_HEADER_VER_SIZE);
			fimc_is_sec_set_loaded_c1_fw(sysfs_pinfo->concord_header_ver);
		}
		memcpy(companion_rev, buf + size - 16, 11);
		ret_data->firmware_size = (int)size;
		memset(ret_data->firmware_crc32, 0, sizeof(ret_data->firmware_crc32));
		memcpy(ret_data->firmware_crc32, buf + size - FIMC_IS_COMPANION_CRC_SIZE,
		       FIMC_IS_COMPANION_CRC_SIZE);
		info("Companion firmware size = %d firmware crc32 = 0x%02x%02x%02x%02x\n",
				ret_data->firmware_size,
				ret_data->firmware_crc32[0],
				ret_data->firmware_crc32[1],
				ret_data->firmware_crc32[2],
				ret_data->firmware_crc32[3]);
	}

	if (!strcmp(name, COMP_FW_EVT0)) {
		ret = fimc_is_comp_spi_burst_write(core->spi1.device, buf, size, 256, LITTLE_ENDIAN);
		if (ret) {
			err("fimc_is_comp_spi_write() fail");
			goto p_err;
		}
		info("%s version : %s\n", name, companion_rev);
	} else if (!strcmp(name, sysfs_finfo->load_c1_fw_name)) {
		ret = fimc_is_comp_spi_burst_write(core->spi1.device, buf, size, 256, LITTLE_ENDIAN);
		if (ret) {
			err("fimc_is_comp_spi_write() fail");
			goto p_err;
		}
		info("%s version : %s\n", name, companion_rev);
	} else if (!strcmp(name, COMP_DEFAULT_LSC)) {
		cal_addr = MEM_GRAS_B;
		addr1 = (cal_addr >> 16) & 0xFFFF;
		addr2 = cal_addr & 0xFFFF;
		ret = fimc_is_comp_single_write(core, 0x6428, addr1);
		if (ret) {
			err("%s:fimc_is_comp_single_write(0x6428) write fail", name);
		}
		ret = fimc_is_comp_single_write(core, 0x642A, addr2);
		if (ret) {
			err("%s:fimc_is_comp_single_write(0x642A) write fail", name);
		}
		ret = fimc_is_comp_spi_burst_write(core->spi1.device, buf, size, 256, BIG_ENDIAN);
		if (ret) {
			err("%s:fimc_is_comp_spi_burst_writes() fail", name);
			goto p_err;
		}
	} else {
		ulong offset = size - COMP_SETFILE_VIRSION_SIZE;
		for (i = 0; i < offset; i += 4) {
			data =	*(buf + i + 0) << 24 |
				*(buf + i + 1) << 16 |
				*(buf + i + 2) << 8 |
				*(buf + i + 3) << 0;
			if(!strcmp(name, sysfs_finfo->load_c1_mastersetf_name)) {
				ret = fimc_is_comp_spi_single_write(core->spi1.device, (data >> 16), (u16)data);
				if (ret) {
					err("fimc_is_comp_spi_setf_write() fail");
					break;
				}
			} else {
				ret = fimc_is_comp_single_write(core, (data >> 16), (u16)data);
				if (ret) {
					err("fimc_is_comp_write() fail");
					break;
				}
			}
		}

		memcpy(version_str, buf + offset, COMP_SETFILE_VIRSION_SIZE);
		version_str[COMP_SETFILE_VIRSION_SIZE] = '\0';

		info("%s version : %s\n", name, version_str);
	}

p_err:
	info("Companion: %s: %zu bytes, sent in %lld us (%d)\n", name, size,
	     ktime_us_delta(ktime_get(), t0), ret);
	if (!ret && bin_type == COMPANION_FW)
		comp_stat.fw_bytes = size;
	else if (!ret && (bin_type == COMPANION_MASTER || bin_type == COMPANION_MODE))
		comp_stat.setf_bytes += size;
	vfree(buf);
	release_firmware(fw_blob);

	return ret;
}

static int fimc_is_comp_load_cal(struct fimc_is_core *core, char *name, int position)
{
	int ret = 0, endian;
	u32 data_size = 0, offset;
	struct fimc_is_from_info *sysfs_finfo;
	char *cal_buf;
	u16 data1, data2;
	u32 comp_addr = 0;

	if (position == SENSOR_POSITION_REAR) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		fimc_is_sec_get_cal_buf(&cal_buf);
	} else {
		fimc_is_sec_get_sysfs_finfo_front(&sysfs_finfo);
		fimc_is_sec_get_front_cal_buf(&cal_buf);
	}
	info("Camera: SPI write cal data, name = %s\n", name);

	if (!strcmp(name, COMP_LSC)) {
		offset = sysfs_finfo->lsc_gain_start_addr;
		if (position == SENSOR_POSITION_REAR) {
			data_size = FIMC_IS_COMPANION_LSC_SIZE;
			comp_addr = MEM_GRAS_B;
			endian = LITTLE_ENDIAN;
		} else {
			data_size = FIMC_IS_COMPANION_LSC_SIZE_FRONT;
			comp_addr = MEM_GRAS_B_front;
			endian = LITTLE_ENDIAN;
		}
	} else if (!strcmp(name, COMP_PDAF_SHAD)) {
		data_size = FIMC_IS_COMPANION_PDAF_SHAD_SIZE;
		offset = sysfs_finfo->pdaf_shad_start_addr;
		comp_addr = memoriesOffsets_PAF_SHAD1;
		endian = LITTLE_ENDIAN;
	} else {
		err("wrong companion cal data name\n");
		return -EINVAL;
	}
	data1 = comp_addr >> 16;
	data2 = (u16)comp_addr;
	ret = fimc_is_comp_single_write(core, 0x6428, data1);
	if (ret) {
		err("%s:fimc_is_comp_single_write(0x6428) i2c write fail",__FUNCTION__);
	}
	ret = fimc_is_comp_single_write(core, 0x642A, data2);
	if (ret) {
		err("%s:fimc_is_comp_single_write(0x642A) i2c write fail", __FUNCTION__);
	}

	ret = fimc_is_comp_spi_burst_write(core->spi1.device, cal_buf + offset, data_size, 256, endian);
	if (ret) {
		err("fimc_is_comp_spi_write_cal() fail\n");
	}
	return ret;
}

static int fimc_is_comp_load_i2c_cal(struct fimc_is_core *core, u32 addr, int position)
{
	int ret = 0;
	u8 *buf = NULL;
	u32 i, data_size = 0;
	u16 data1, data2, data3 = 0;
	u32 comp_addr = 0;
	struct fimc_is_from_info *sysfs_finfo;
	char *cal_buf;

	if (position == SENSOR_POSITION_REAR) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		fimc_is_sec_get_cal_buf(&cal_buf);
	} else {
		fimc_is_sec_get_sysfs_finfo_front(&sysfs_finfo);
		fimc_is_sec_get_front_cal_buf(&cal_buf);
	}

	if (addr == sysfs_finfo->lsc_i0_gain_addr) {
		data_size = FIMC_IS_COMPANION_LSC_I0_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_uParabolicCenterX;
		else
			comp_addr = grasTuning_uParabolicCenterX_front;
	} else if (addr == sysfs_finfo->lsc_j0_gain_addr) {
		data_size = FIMC_IS_COMPANION_LSC_J0_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_uParabolicCenterY;
		else
			comp_addr = grasTuning_uParabolicCenterY_front;
	} else if (addr == sysfs_finfo->lsc_a_gain_addr) {
		data_size = FIMC_IS_COMPANION_LSC_A_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_uBiQuadFactorA;
		else
			comp_addr = grasTuning_uBiQuadFactorA_front;
	} else if (addr == sysfs_finfo->lsc_k4_gain_addr) {
		data_size = FIMC_IS_COMPANION_LSC_K4_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_uBiQuadFactorB;
		else
			comp_addr = grasTuning_uBiQuadFactorB_front;
	} else if (addr == sysfs_finfo->lsc_scale_gain_addr) {
		data_size = FIMC_IS_COMPANION_LSC_SCALE_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_uBiQuadScaleShiftAdder;
		else
			comp_addr = grasTuning_uBiQuadScaleShiftAdder_front;
	} else if (addr == sysfs_finfo->grasTuning_AwbAshCord_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_AWBASHCORD_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_AwbAshCord;
		else
			comp_addr = grasTuning_AwbAshCord_front;
	} else if (addr == sysfs_finfo->grasTuning_awbAshCordIndexes_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_AWBASHCORDINDEXES_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_awbAshCordIndexes;
		else
			comp_addr = grasTuning_awbAshCordIndexes_front;
	} else if (addr == sysfs_finfo->grasTuning_GASAlpha_M__N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASALPHA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASAlpha;
		else
			comp_addr = grasTuning_GASAlpha_front;
	} else if (addr == sysfs_finfo->grasTuning_GASBeta_M__N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASBETA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASBeta;
		else
			comp_addr = grasTuning_GASBeta_front;
	} else if (addr == sysfs_finfo->grasTuning_GASOutdoorAlpha_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORALPHA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASOutdoorAlpha;
		else
			comp_addr = grasTuning_GASOutdoorAlpha_front;
	} else if (addr == sysfs_finfo->grasTuning_GASOutdoorBeta_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORBETA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASOutdoorBeta;
		else
			comp_addr = grasTuning_GASOutdoorBeta_front;
	} else if (addr == sysfs_finfo->grasTuning_GASIndoorAlpha_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASINDOORALPHA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASIndoorAlpha;
		else
			comp_addr = grasTuning_GASIndoorAlpha_front;
	} else if (addr == sysfs_finfo->grasTuning_GASIndoorBeta_N_addr) {
		data_size = FIMC_IS_COMPANION_GRASTUNING_GASINDOORBETA_SIZE;
		if (position == SENSOR_POSITION_REAR)
			comp_addr = grasTuning_GASIndoorBeta;
		else
			comp_addr = grasTuning_GASIndoorBeta_front;
	} else {
		err("wrong companion cal data name\n");
		return -EINVAL;
	}
	data1 = comp_addr >> 16;
	data2 = (u16)comp_addr;

	ret = fimc_is_comp_i2c_write(core->client0, 0x6028, data1);
	if (ret) {
		err("fimc_is_comp_load_i2c_cal() i2c write fail");
	}
	ret = fimc_is_comp_i2c_write(core->client0, 0x602A, data2);
	if (ret) {
		err("fimc_is_comp_load_i2c_cal() i2c write fail");
	}

	buf = cal_buf + addr;

	if ((companion_lsc_isvalid && position == SENSOR_POSITION_REAR)
		|| (companion_front_lsc_isvalid && position == SENSOR_POSITION_FRONT)) {
		for (i = 0; i < data_size; i += 2) {
			data3 =	(*(buf + i + 1) << 8) | (*(buf + i));
			ret = fimc_is_comp_i2c_write(core->client0, 0x6F12, data3);
			if (ret) {
				err("fimc_is_comp_i2c_write() fail");
				break;
			}
		}
	}

	return ret;
}

/*
 * HERO2: the same values as the 13 calls of fimc_is_comp_load_i2c_cal() below.
 * Samsung sends them word by word over the chip's I2C port, which is
 * bit-banged. That took 165 ms per module at each open. In the chip the 13
 * pieces lie one behind the other, so this is one SPI message. The chip then
 * works out the CRC of what it got.
 */
static int fimc_is_comp_load_spi_cal(struct fimc_is_core *core, int position)
{
	struct fimc_is_from_info *f;
	u8 buf[FIMC_IS_COMPANION_LSC_PARAMETER_SIZE];
	char *cal_buf;
	unsigned int i, j, n = 0;
	__le32 crc;
	u32 addr;
	int ret;

	BUILD_BUG_ON(grasTuning_GASIndoorBeta - grasTuning_uParabolicCenterX +
		     FIMC_IS_COMPANION_GRASTUNING_GASINDOORBETA_SIZE != sizeof(buf));
	BUILD_BUG_ON(grasTuning_GASIndoorBeta_front - grasTuning_uParabolicCenterX_front +
		     FIMC_IS_COMPANION_GRASTUNING_GASINDOORBETA_SIZE != sizeof(buf));

	if (position == SENSOR_POSITION_REAR) {
		if (!companion_lsc_isvalid)
			return 0;
		fimc_is_sec_get_sysfs_finfo(&f);
		fimc_is_sec_get_cal_buf(&cal_buf);
		addr = grasTuning_uParabolicCenterX;
	} else {
		if (!companion_front_lsc_isvalid)
			return 0;
		fimc_is_sec_get_sysfs_finfo_front(&f);
		fimc_is_sec_get_front_cal_buf(&cal_buf);
		addr = grasTuning_uParabolicCenterX_front;
	}

	/* in the order of the chip's addresses */
	const struct {
		u32 from;
		u32 size;
	} piece[] = {
		{ f->lsc_i0_gain_addr, FIMC_IS_COMPANION_LSC_I0_SIZE },
		{ f->lsc_j0_gain_addr, FIMC_IS_COMPANION_LSC_J0_SIZE },
		{ f->lsc_a_gain_addr, FIMC_IS_COMPANION_LSC_A_SIZE },
		{ f->lsc_k4_gain_addr, FIMC_IS_COMPANION_LSC_K4_SIZE },
		{ f->lsc_scale_gain_addr, FIMC_IS_COMPANION_LSC_SCALE_SIZE },
		{ f->grasTuning_AwbAshCord_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_AWBASHCORD_SIZE },
		{ f->grasTuning_awbAshCordIndexes_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_AWBASHCORDINDEXES_SIZE },
		{ f->grasTuning_GASAlpha_M__N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASALPHA_SIZE },
		{ f->grasTuning_GASBeta_M__N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASBETA_SIZE },
		{ f->grasTuning_GASOutdoorAlpha_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORALPHA_SIZE },
		{ f->grasTuning_GASOutdoorBeta_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASOUTDOORBETA_SIZE },
		{ f->grasTuning_GASIndoorAlpha_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASINDOORALPHA_SIZE },
		{ f->grasTuning_GASIndoorBeta_N_addr,
		  FIMC_IS_COMPANION_GRASTUNING_GASINDOORBETA_SIZE },
	};

	/* The I2C port gets each 16-bit word with its high byte first, too */
	for (i = 0; i < ARRAY_SIZE(piece); i++) {
		if (n + piece[i].size > sizeof(buf))
			return -EINVAL;
		for (j = 0; j < piece[i].size; j += 2) {
			buf[n++] = cal_buf[piece[i].from + j + 1];
			buf[n++] = cal_buf[piece[i].from + j];
		}
	}
	if (n != sizeof(buf))
		return -EINVAL;

	ret = fimc_is_comp_single_write(core, 0x6428, addr >> 16);
	if (!ret)
		ret = fimc_is_comp_single_write(core, 0x642A, (u16)addr);
	if (!ret)
		ret = fimc_is_comp_spi_burst_write(core->spi1.device, buf, n, 256,
						   LITTLE_ENDIAN);
	if (ret)
		return ret;

	crc = cpu_to_le32(~crc32_le(~0, buf, n));
	return fimc_is_comp_check_crc32(core, addr, n, (char *)&crc);
}

#ifdef CONFIG_COMPANION_DCDC_USE
/*
 * HERO2: Samsung keeps the power bin of the companion chip, one digit, in
 * the file /data/camera/ISP_CV. Here it is kept in memory: 0 means that it
 * was not read from the chip since boot.
 */
static char fimc_is_isp_cv;

bool fimc_is_comp_isp_cv_exists(void)
{
	return fimc_is_isp_cv != 0;
}

/* the power bin digit, '0'..'6'; 0: not read since boot */
char fimc_is_comp_isp_cv(void)
{
	return fimc_is_isp_cv;
}

int fimc_is_power_binning(void *core_data)
{
	struct fimc_is_core *core = core_data;
	struct fimc_is_vender_specific *specific = core->vender.private_data;
	struct dcdc_power *dcdc = &specific->companion_dcdc;
	int ret = 0;
	int err_check = 0, vout_sel = 0;
	u16 bin_value = 0x80, wafer_value = 0x80;
	int vout = 0;
	char buf[2]={0,};

	if ((DCDC_VENDOR_NONE == dcdc->type) || !dcdc->name) {
		err("DCDC power not exist");
		return -ENODEV;
	}

	if (fimc_is_comp_isp_cv_exists()) {
		buf[0] = fimc_is_isp_cv;
		if (kstrtoint(buf, 10, &vout_sel))
			err("convert fail");

		vout = dcdc->get_vout_val(vout_sel);
		ret = dcdc->set_vout(dcdc->client, vout);
		if (ret < 0 )
			err("dcdc set_vout(%d). sel %d", ret, vout_sel);

		info("[%s::%d][BIN_INFO::%s, sel %d] read path(%s), DCDC %s(%sV)\n",
				__FUNCTION__, __LINE__, buf, vout_sel, FIMC_IS_ISP_CV,
				dcdc->name, dcdc->get_vout_str(vout_sel));
		return vout_sel;
	}

	ret = fimc_is_comp_spi_single_write(core->spi1.device, 0x642C, 0x5000);
	if (ret) {
		err_check = 1;
		err("spi_single_write() fail");
	}

	ret = fimc_is_comp_spi_single_write(core->spi1.device, 0x642E, 0x5002);
	if (ret) {
		err_check = 1;
		err("spi_single_write() fail");
	}

	ret = fimc_is_comp_single_read(core, 0x6F12, &bin_value);
	if (ret) {
		err_check = 1;
		err("fimc_is_comp_single_read() fail");
	}

	ret = fimc_is_comp_spi_single_write(core->spi1.device, 0x642C, 0x5000);
	if (ret) {
		err_check = 1;
		err("spi_single_write() fail");
	}

	ret = fimc_is_comp_spi_single_write(core->spi1.device, 0x642E, 0x5018);
	if (ret) {
		err_check = 1;
		err("spi_single_write() fail");
	}

	ret = fimc_is_comp_single_read(core, 0x6F12, &wafer_value);
	if (ret) {
		err_check = 1;
		err("fimc_is_comp_single_read() fail");
	}

	info("[%s::%d][BIN_INFO::0x%04x][WAFER_INFO::0x%04x]\n",
		__FUNCTION__, __LINE__, bin_value, wafer_value);

	if (bin_value & 0x3F) {
		if (bin_value & (1 << CC_BIN6)) {
			buf[0] = '6';
		} else if (bin_value & (1 << CC_BIN5)) {
			buf[0] = '5';
		} else if (bin_value & (1 << CC_BIN4)) {
			buf[0] = '4';
		} else if (bin_value & (1 << CC_BIN3)) {
			buf[0] = '3';
		} else if (bin_value & (1 << CC_BIN2)) {
			buf[0] = '2';
		} else if (bin_value & (1 << CC_BIN1)) {
			buf[0] = '1';
		} else {
			buf[0] = '0'; /* Default voltage */
		}
	} else if (((wafer_value & 0x3E0) >> 5) == 0x11) {
		buf[0] = '6'; /* 0.825V */
	} else {
		buf[0] = '0'; /* Default voltage for EVT1 */
		err_check = 1;
	}
	if (kstrtoint(buf, 10, &vout_sel))
		err("convert fail");

	if (dcdc->type != DCDC_VENDOR_PMIC) {
		vout = dcdc->get_vout_val(vout_sel);
		ret = dcdc->set_vout(dcdc->client, vout);
		if (ret) {
			err("dcdc set_vout(%d), sel %d", ret, vout_sel);
		} else {
			info("%s: DCDC %s, sel %d %sV\n", __func__,
				dcdc->name, vout_sel, dcdc->get_vout_str(vout_sel));
		}
	}

	if (err_check == 0)
		fimc_is_isp_cv = buf[0];
	comp_stat.bin_read = true;
	comp_stat.bin = bin_value;
	comp_stat.wafer = wafer_value;
	comp_stat.bin_err = err_check;

	info("[%s::%d][BIN_INFO::0x%04x][WAFER_INFO::0x%04x] buf(%s), write %s. sel %d\n",
		__FUNCTION__, __LINE__, bin_value, wafer_value, buf,
		err_check ? "skipped" : FIMC_IS_ISP_CV, vout_sel);

	return vout_sel;
}
#endif

int fimc_is_comp_is_valid(void *core_data)
{
	struct fimc_is_core *core = core_data;
	int ret = 0;
	u16 companion_id = 0;

	if (!core->spi1.device) {
		info("spi1 device is not available\n");
		goto exit;
	}

	/* check validation(Read data must be 0x73C3) */
	fimc_is_comp_i2c_read(core->client0, 0x0, &companion_id);
	info("Companion validation: 0x%04x\n", companion_id);
	comp_stat.validation = companion_id;

exit:
	return ret;
}

#ifdef CONFIG_COMPANION_FACTORY_VALIDATION
int fimc_is_comp_is_valid_fac(void *core_data)
{
	struct fimc_is_core *core = core_data;
	int ret = 0;
	u16 companion_id = 0;

	if (!core->spi1.device) {
		info("spi1 device is not available\n");
		goto exit;
	}

	/* check validation(Read data must be 0x73C3) */
	ret = fimc_is_comp_i2c_read(core->client0, 0x0, &companion_id);
	info("Companion validation: 0x%04x ret:%d\n", companion_id, ret);

	comp_fac_i2c_check = ret;
	comp_fac_valid_check = companion_id;

exit:
	return ret;
}
#endif

int fimc_is_comp_read_ver(void *core_data)
{
	struct fimc_is_core *core = core_data;
	int ret = 0;

	if (!core->client0) {
		info("i2c device is not available\n");
		goto p_err;
	}

	companion_ver = 0;
	/* check companion version(EVT0, EVT1) */
	fimc_is_comp_i2c_read(core->client0, 0x02, &companion_ver);
	info("Companion version: 0x%04x\n", companion_ver);

p_err:
	return ret;
}

#ifdef CONFIG_COMPANION_FACTORY_VALIDATION
int fimc_is_comp_fac_valid(void *core_data)
{
	struct fimc_is_core *core = core_data;
	int ret = 0;
	struct fimc_is_device_preproc *device_preproc;
	struct fimc_is_vender_specific *specific;

	device_preproc = &core->preproc;
	specific = core->vender.private_data;
	ret = fimc_is_preproc_fac_valid_check(device_preproc, specific->rear_sensor_id, 0);
	info("%s: rear_sensor_id:0x%04x ret:%d\n", __func__, specific->rear_sensor_id, ret);

	return ret;
}
#endif

u16 fimc_is_comp_get_ver(void)
{
	return (companion_ver & 0x00FF);
}

int fimc_is_comp_loadcal(void *core_data, int position)
{
	struct fimc_is_core *core = core_data;
	struct fimc_is_from_info *sysfs_finfo;
	int ret = 0;
	struct exynos_platform_fimc_is *core_pdata = NULL;

	core_pdata = dev_get_platdata(fimc_is_dev);
	if (!core_pdata) {
		err("core->pdata is null");
		goto p_err;
	}

	if (!core->spi1.device) {
		pr_debug("spi1 device is not available");
		goto p_err;
	}

	if (!fimc_is_sec_check_from_ver(core, position)) {
		err("%s: error, not implemented! skip..", __func__);
		return 0;
	}

	if ((!crc32_c1_check && (position == SENSOR_POSITION_REAR))
	|| (!crc32_c1_check_front && (position == SENSOR_POSITION_FRONT))) {
		pr_debug("CRC check fail.Do not apply cal data.");
		return 0;
	}

	if(position == SENSOR_POSITION_REAR) {
		pdaf_shad_valid = false;
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
	} else {
		fimc_is_sec_get_sysfs_finfo_front(&sysfs_finfo);
	}

	if (fimc_is_sec_check_from_ver(core, position) &&
	    fimc_is_comp_load_spi_cal(core, position)) {
		warn("calibration of module %d over SPI failed, now over I2C", position);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->lsc_i0_gain_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->lsc_i0_gain_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->lsc_j0_gain_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail",sysfs_finfo->lsc_j0_gain_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->lsc_a_gain_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->lsc_a_gain_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->lsc_k4_gain_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->lsc_k4_gain_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->lsc_scale_gain_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->lsc_scale_gain_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_AwbAshCord_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_AwbAshCord_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_awbAshCordIndexes_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_awbAshCordIndexes_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASAlpha_M__N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASAlpha_M__N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASBeta_M__N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASBeta_M__N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASOutdoorAlpha_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASOutdoorAlpha_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASOutdoorBeta_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASOutdoorBeta_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASIndoorAlpha_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASIndoorAlpha_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
		ret = fimc_is_comp_load_i2c_cal(core, sysfs_finfo->grasTuning_GASIndoorBeta_N_addr, position);
		if (ret) {
			err("fimc_is_comp_load_binary(0x%04x) fail", sysfs_finfo->grasTuning_GASIndoorBeta_N_addr);
			goto p_err;
		}
		usleep_range(1000, 1000);
	}

	if (fimc_is_sec_check_from_ver(core, position)) {
		if ((companion_lsc_isvalid && position == SENSOR_POSITION_REAR)
		||(companion_front_lsc_isvalid && position == SENSOR_POSITION_FRONT)) {
			ret = fimc_is_comp_load_cal(core, COMP_LSC, position);
			if (ret) {
				err("fimc_is_comp_load_binary(%s) fail", COMP_LSC);
				goto p_err;
			}
			info("LSC from FROM loaded\n");
		}
#ifdef USE_DEFAULT_CAL
		else {
			ret = fimc_is_comp_load_binary(core, COMP_DEFAULT_LSC, COMPANION_CAL);
			if (ret) {
				err("fimc_is_comp_load_binary(%s) fail", COMP_DEFAULT_LSC);
				goto p_err;
			}
			info("Default LSC loaded\n");
		}
#endif
		usleep_range(1000, 1000);
	} else {
		info("Did not load LSC cal data\n");
	}

	if(position == SENSOR_POSITION_REAR) {
		if (fimc_is_sec_check_from_ver(core, position)) {
			ret = fimc_is_comp_load_cal(core, COMP_PDAF_SHAD, position);
			if (ret) {
				err("fimc_is_comp_load_binary(%s) fail", COMP_PDAF_SHAD);
				goto p_err;
			}
			pdaf_shad_valid = true;
			usleep_range(1000, 1000);

		} else {
			info("Did not load PDAF cal data\n");
		}
	}

	usleep_range(5000, 5000);

p_err:
	return 0;
}

#ifdef C3_CSI_ERROR_RECOVERY
void fimc_is_comp_csi_recovery(void *core_data)
{
	int ret = 0;
	struct fimc_is_core *core = core_data;

	ret = fimc_is_comp_spi_single_write(core->spi1.device, 0x1450, 0x0804);
	if (ret) {
		err("spi_single_write() fail");
	}

	info("CSI recovery is applied.");

	return;
}
#endif

#ifdef CONFIG_PREPROCESSOR_STANDBY_USE
int fimc_is_comp_retention(void *core_data)
{
	int ret = 0;
	struct fimc_is_core *core = core_data;
	struct exynos_platform_fimc_is *core_pdata = NULL;
	struct fimc_is_companion_retention *ret_data;
#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	char signature[2];
#endif
	struct fimc_is_vender_specific *specific = core->vender.private_data;
#ifdef C3_CSI_ERROR_RECOVERY
	struct fimc_is_from_info *sysfs_finfo;
#endif
	info("%s: start\n", __func__);

	core_pdata = dev_get_platdata(fimc_is_dev);
	if (!core_pdata) {
		err("core->pdata is null");
	}

	if (!core->spi1.device) {
		err("spi1 device is not available");
		goto p_err;
	}

	ret_data = &specific->retention_data;
#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	signature[0] = (FIMC_IS_COMPANION_SIGNATURE_1ST_VALUE & 0x00ff);
	signature[1] = (FIMC_IS_COMPANION_SIGNATURE_1ST_VALUE & 0xff00) >> 8;
	ret = fimc_is_comp_check_signature(core,
			FIMC_IS_COMPANION_SIGNATURE_ADDR,
			signature);
	if (ret) {
		err("check signature fail. (%d)", FIMC_IS_COMPANION_SIGNATURE_1ST_VALUE);
	}
#else
	fimc_is_comp_is_valid(core);
	usleep_range(1000, 1200);
#endif

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	ret = fimc_is_comp_check_crc_with_signature(core);
	if (ret) {
		err("fimc_is_comp_check_crc_with_signature fail");
		ret = -EINVAL;
		goto p_err;
	}
	info("signature crc check success!\n");
#endif

#ifdef CONFIG_COMPANION_STANDBY_CRC
	ret = fimc_is_comp_single_write(core, 0x0008, 0x0001);
	if (ret) {
		err("initialization for CRC Checking write fail");
	}
	usleep_range(1000, 1000);

#if !defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) && !defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	ret = fimc_is_comp_check_crc32(core,
			FIMC_IS_COMPANION_FW_START_ADDR,
			ret_data->firmware_size - FIMC_IS_COMPANION_CRC_SIZE,
			ret_data->firmware_crc32);

	if (ret) {
		err("fimc_is_comp_check_crc32(firmware) fail");
		ret = -EINVAL;
		goto p_err;
	}

	if (fimc_is_sec_check_from_ver(core, core->current_position)) {
		ret = fimc_is_comp_check_cal_crc(core);
		if (ret) {
			err("fimc_is_comp_check_crc32(cal) fail");
			ret = -EINVAL;
			goto p_err;
		}
	}
#endif
#endif

	/* ARM Reset & Memory Remap */
	ret = fimc_is_comp_single_write(core, 0x6048, 0x0001);
	if (ret) {
		err("ARM Reset & Memory Remap write fail");
	}

#if !defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) && !defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	/* Clear Signature */
	ret = fimc_is_comp_single_write(core, 0x0000, 0xBEEF);
	if (ret) {
		err("Clear Signature write fail");
	}
#endif

	/* ARM Go */
	ret = fimc_is_comp_single_write(core, 0x6014, 0x0001);
	if (ret) {
		err("ARM Go write fail");
	}

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN) || defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN)
	usleep_range(10000, 10000);
#elif defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_CLOSE)
	usleep_range(1000, 1000);
#endif
	ret = fimc_is_comp_read_ver(core);
	if (ret) {
		err("fimc_is_comp_read_ver fail");
	}

	if ((companion_ver != FIMC_IS_COMPANION_SIGNATURE_2ND_VALUE_EVT0) &&
	    (companion_ver != FIMC_IS_COMPANION_SIGNATURE_2ND_VALUE_EVT1)) {
	    	err("check 2nd signature fail");
		ret = -EINVAL;
		goto p_err;
	}

#if defined(CONFIG_COMPANION_AUTOMATIC_CRC_ON_OPEN)
	ret = fimc_is_comp_check_crc_with_signature(core);
	if (ret) {
		err("fimc_is_comp_check_crc_with_signature fail");
		ret = -EINVAL;
		goto p_err;
	}
	info("signature crc check success!\n");
#endif
#else
	usleep_range(1000, 1000);

	ret = fimc_is_comp_read_ver(core);
	if (ret) {
		err("fimc_is_comp_read_ver fail");
	}
#endif

#ifdef C3_CSI_ERROR_RECOVERY
	if ((companion_ver & 0x00FF) == FIMC_IS_COMPANION_VERSION_EVT0) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		if (sysfs_finfo->concord_header_ver[9] == '1') {
			fimc_is_comp_csi_recovery(core);
		}
	}
#endif

	/* Use M2M Cal Data */
	if(fimc_is_sec_check_from_ver(core, core->current_position)) {
		if ((companion_lsc_isvalid && core->current_position == SENSOR_POSITION_REAR)
			||(companion_front_lsc_isvalid && core->current_position == SENSOR_POSITION_FRONT)) {
			ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0001);
		} else {
			err("Companion cal data is not valid. Does not use M2M cal Data.)");
			ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0000);
		}
	} else {
		err("Camera module is not valid. Does not use M2M cal Data.)");
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0000);
	}
	if (ret) {
		err("Use M2M Cal Data write fail");
	}

p_err:
	return ret;
}
#endif

int fimc_is_comp_loadfirm(void *core_data)
{
	int ret = 0;
	int retry_count = 3;
	bool bytes;
	struct fimc_is_core *core = core_data;
	struct exynos_platform_fimc_is *core_pdata = NULL;
	struct fimc_is_from_info *sysfs_finfo;
	struct fimc_is_companion_retention *ret_data;
	struct fimc_is_vender_specific *specific;

	core_pdata = dev_get_platdata(fimc_is_dev);
	if (!core_pdata) {
		err("core->pdata is null");
	}

	if (!core->spi1.device) {
		err("spi1 device is not available");
		goto p_err;
	}

	specific = core->vender.private_data;
	ret_data = &specific->retention_data;
	fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
	fimc_is_comp_is_valid(core);

retry:
	comp_stat.fw_loads++;
	ret = fimc_is_comp_single_write(core, 0x0008, 0x0001);
	if (ret) {
		err("Initialization for download write fail");
	}
	usleep_range(1000, 1000);

	ret = fimc_is_comp_single_write(core, 0x6428, 0x0008);
	if (ret) {
		err("Upload firmware into RAM write(0x6428) fail");
	}

	ret = fimc_is_comp_single_write(core, 0x642A, 0x0000);
	if (ret) {
		err("Upload firmware into RAM write(0x642A) fail");
	}

	bytes = READ_ONCE(fimc_is_comp_spi_bytes);
	ret = fimc_is_comp_load_binary(core, sysfs_finfo->load_c1_fw_name, COMPANION_FW);
	if (ret) {
		err("fimc_is_comp_load_firmware fail");
		/* Once more from the start if it has just gone over to bytes */
		if (!bytes && READ_ONCE(fimc_is_comp_spi_bytes))
			goto retry;
		goto p_err;
	}

	ret = fimc_is_comp_loadcal(core, SENSOR_POSITION_REAR);
#ifdef CONFIG_CAMERA_EEPROM_SUPPORT_FRONT
	ret |= fimc_is_comp_loadcal(core, SENSOR_POSITION_FRONT);
#endif
	if (ret) {
		err("fimc_is_comp_loadcal() fail");
		goto p_err;
	}

	ret = fimc_is_comp_check_crc32(core,
			FIMC_IS_COMPANION_FW_START_ADDR,
			ret_data->firmware_size - FIMC_IS_COMPANION_CRC_SIZE,
			ret_data->firmware_crc32);
	comp_stat.fw_crc = ret;
	if (ret)
		WRITE_ONCE(fimc_is_comp_spi_bytes, true);	/* for the retry */

	if (fimc_is_sec_check_from_ver(core, core->current_position)) {
		ret |= fimc_is_comp_check_cal_crc(core);
	}
	comp_stat.crc = ret;

	if ((ret < 0) && (retry_count > 0)) {
		retry_count--;
		goto retry;
	}

	/* ARM Reset & Memory Remap */
	ret = fimc_is_comp_single_write(core, 0x6048, 0x0001);
	if (ret) {
		err("ARM Reset & Memory Remap write fail");
	}

	/* Clear Signature */
#if 0 /* disable for C3 */
	ret = fimc_is_comp_single_write(core, 0x0000, 0xBEEF);
	if (ret) {
		err("Clear Signature write fail");
	}
#endif

	/* ARM Go */
	ret = fimc_is_comp_single_write(core, 0x6014, 0x0001);
	if (ret) {
		err("ARM Go write fail");
	}

	usleep_range(1000, 1000);

	ret = fimc_is_comp_read_ver(core);
	if (ret) {
		err("fimc_is_comp_read_ver fail");
	}

#ifdef C3_CSI_ERROR_RECOVERY
	if ((companion_ver & 0x00FF) == FIMC_IS_COMPANION_VERSION_EVT0) {
		fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);
		if (sysfs_finfo->concord_header_ver[9] == '1') {
			fimc_is_comp_csi_recovery(core);
		}
	}
#endif

	/* Use M2M Cal Data */
	if(fimc_is_sec_check_from_ver(core, core->current_position)) {
		if ((companion_lsc_isvalid && core->current_position == SENSOR_POSITION_REAR)
			||(companion_front_lsc_isvalid && core->current_position == SENSOR_POSITION_FRONT)) {
			ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0001);
		} else {
			err("Companion cal data is not valid. Does not use M2M cal Data.)");
			ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0000);
		}
	} else {
		err("Camera module is not valid. Does not use M2M cal Data.)");
		ret = fimc_is_comp_single_write(core, FIMC_IS_COMPANION_USING_M2M_CAL_DATA_ADDR, 0x0000);
	}
	if (ret) {
		err("Use M2M Cal Data write fail");
	}

p_err:
	return ret;
}

int fimc_is_comp_loadsetf(void *core_data)
{
	int ret = 0;
	struct fimc_is_core *core = core_data;
	struct fimc_is_from_info *sysfs_finfo;

	if (!core->spi1.device) {
		pr_debug("spi1 device is not available");
		goto p_err;
	}

	fimc_is_sec_get_sysfs_finfo(&sysfs_finfo);

	ret = fimc_is_comp_load_binary(core, sysfs_finfo->load_c1_mastersetf_name, COMPANION_MASTER);
	if (ret) {
		err("fimc_is_comp_load_binary(%s) fail", sysfs_finfo->load_c1_mastersetf_name);
		goto p_err;
	}

	usleep_range(1000, 1000);

	ret = fimc_is_comp_load_binary(core, sysfs_finfo->load_c1_modesetf_name, COMPANION_MODE);
	if (ret) {
		err("fimc_is_comp_load_binary(%s) fail", sysfs_finfo->load_c1_modesetf_name);
		goto p_err;
	}

p_err:
	return ret;
}

void fimc_is_s_int_comb_isp(void *core_data, bool on, u32 ch)
{
	struct fimc_is_core *core = core_data;
	u32 cfg = ~0x0;

	if(on) {
		cfg &= ~ch;
		writel(cfg, core->regs + INTMR2);
	} else {
		cfg = 0xFFFFFFFF;
		writel(cfg, core->regs + INTMR2);
	}
}

#ifndef CONFIG_COMPANION_DCDC_USE
/* Temporary Fixes. Set voltage to 0.85V for EVT0, 0.8V for EVT1 */
int fimc_is_comp_set_voltage(char *volt_name, int uV)
{
	return fimc_is_supply_set_voltage(NULL, volt_name, uV);
}
#endif
