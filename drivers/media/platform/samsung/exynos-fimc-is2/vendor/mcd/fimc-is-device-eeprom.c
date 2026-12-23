
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/version.h>
#include <linux/gpio.h>
#include <linux/clk.h>
#include <linux/regulator/consumer.h>
#include <linux/videodev2.h>
#include <linux/videodev2_exynos_camera.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/platform_device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <exynos-fimc-is-sensor.h>
#include "fimc-is-core.h"
#include "fimc-is-device-sensor.h"
#include "fimc-is-resourcemgr.h"
#include "fimc-is-hw.h"
#include "fimc-is-device-eeprom.h"
#include "fimc-is-vender-specific.h"
#include "fimc-is-drivers.h"

#define DRIVER_NAME "fimc_is_eeprom_i2c"
#define DRIVER_NAME_REAR "rear-eeprom-i2c"
#define DRIVER_NAME_FRONT "front-eeprom-i2c"
#define REAR_DATA 0
#define FRONT_DATA 1


/*
 * Samsung Exynos5 SoC series FIMC-IS driver
 *
 * exynos5 fimc-is core functions
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

int fimc_is_eeprom_parse_dt(struct i2c_client *client)
{
	int ret = 0;

	return ret;
}

static const struct of_device_id exynos_fimc_is_sensor_eeprom_match[] = {
	{
		.compatible = "samsung,rear-eeprom-i2c", .data = (void *)REAR_DATA
	},
	{
		.compatible = "samsung,front-eeprom-i2c", .data = (void *)FRONT_DATA
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_fimc_is_sensor_eeprom_match);

static const struct i2c_device_id sensor_eeprom_idt[] = {
	{ DRIVER_NAME_REAR, REAR_DATA },
	{ DRIVER_NAME_FRONT, FRONT_DATA },
	{ }
};

static int sensor_eeprom_probe(struct i2c_client *client)
{
	struct fimc_is_core *core;
	struct fimc_is_device_eeprom *device;
	struct fimc_is_vender_specific *specific;
	/* which module's EEPROM: from the compatible or the I2C device name */
	unsigned long driver_data = (unsigned long)i2c_get_match_data(client);

	if (!fimc_is_dev)
		return -EPROBE_DEFER;

	core = (struct fimc_is_core *)dev_get_drvdata(fimc_is_dev);
	if (!core)
		return -EPROBE_DEFER;

	specific = core->vender.private_data;
	if (!specific) {
		probe_err("the vendor part is not probed");
		return -EINVAL;
	}

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		probe_err("No I2C functionality found\n");
		return -ENODEV;
	}

	if (driver_data != REAR_DATA && driver_data != FRONT_DATA) {
		probe_err("rear eeprom device is failed!");
		return -ENODEV;
	}

	device = kzalloc(sizeof(struct fimc_is_device_eeprom), GFP_KERNEL);
	if (!device) {
		probe_err("fimc_is_device_eeprom is NULL");
		return -ENOMEM;
	}

	device->client = client;
	device->core = core;
	device->driver_data = driver_data;

	i2c_set_clientdata(client, device);

	if (client->dev.of_node) {
		if(fimc_is_eeprom_parse_dt(client)) {
			probe_err("parsing device tree is fail");
			kfree(device);
			return -ENODEV;
		}
	}

	/* published last: the sysfs code reads the EEPROM through these */
	if (driver_data == REAR_DATA)
		specific->eeprom_client0 = client;
	else
		specific->eeprom_client1 = client;

	probe_info("%s %s[%ld]: fimc_is_sensor_eeprom probed!\n",
		dev_driver_string(&client->dev), dev_name(&client->dev), driver_data);

	return 0;
}

/* registered by fimc_is_init(), see fimc-is-core.c */
struct i2c_driver sensor_eeprom_driver = {
	.driver = {
		.name	= DRIVER_NAME,
		.of_match_table = exynos_fimc_is_sensor_eeprom_match,
		.suppress_bind_attrs = true,
	},
	.probe	= sensor_eeprom_probe,
	.id_table = sensor_eeprom_idt
};
