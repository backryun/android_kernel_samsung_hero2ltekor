/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The drivers of the parts of FIMC-IS.  They are registered in a fixed order
 * from the one module_init in fimc-is-core.c.
 */
#ifndef FIMC_IS_DRIVERS_H
#define FIMC_IS_DRIVERS_H

#include <linux/i2c.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>

extern struct spi_driver fimc_is_spi0_driver;
extern struct spi_driver fimc_is_spi1_driver;
extern struct i2c_driver fimc_is_i2c0_driver;
extern struct i2c_driver sensor_4e6_vision_driver;
extern struct i2c_driver ois_i2c_driver;
extern struct i2c_driver af_i2c_driver;
extern struct i2c_driver sensor_eeprom_driver;
extern struct platform_driver fimc_is_preproc_driver;
extern struct platform_driver fimc_is_sensor_driver;
extern struct platform_driver sensor_2l1_driver;
extern struct platform_driver sensor_imx260_driver;
extern struct platform_driver sensor_4e6_driver;
extern struct platform_driver sensor_4e6_c2_driver;

#endif
