// SPDX-License-Identifier: GPL-2.0
/*
 *  Universal sensors core class
 *
 *  Author : Ryunkyun Park <ryun.park@samsung.com>
 *
 *  /sys/class/sensors/<name>: where Samsung's sensor HAL and factory
 *  software look for per-sensor attributes.
 */

#include <linux/module.h>
#include <linux/types.h>
#include <linux/init.h>
#include <linux/device.h>
#include <linux/err.h>

#include "ssp.h"

static const struct class sensors_class = {
	.name = "sensors",
};

static bool sensors_class_registered;

/**
 * sensors_register - create /sys/class/sensors/<name> with attributes
 * @pdev: where to store the new device (NULL on failure)
 * @drvdata: what dev_get_drvdata() returns in the attribute callbacks
 * @attributes: NULL terminated
 * @name: directory name
 */
int sensors_register(struct device **pdev, void *drvdata,
	struct device_attribute *attributes[], char *name)
{
	struct device *dev;
	int i;

	*pdev = NULL;
	if (!sensors_class_registered)
		return -ENODEV;

	dev = device_create(&sensors_class, NULL, 0, drvdata, "%s", name);
	if (IS_ERR(dev)) {
		pr_err("[SENSORS CORE] device_create failed! [%ld]\n",
		       PTR_ERR(dev));
		return PTR_ERR(dev);
	}

	for (i = 0; attributes[i] != NULL; i++)
		if (device_create_file(dev, attributes[i]) < 0)
			pr_err("[SENSOR CORE] fail device_create_file (%s, attributes[%d])\n",
			       name, i);

	*pdev = dev;
	return 0;
}

void sensors_unregister(struct device *dev,
	struct device_attribute *attributes[])
{
	int i;

	if (!dev)
		return;

	for (i = 0; attributes[i] != NULL; i++)
		device_remove_file(dev, attributes[i]);
	device_unregister(dev);
}

int sensors_class_init(void)
{
	int ret = class_register(&sensors_class);

	if (ret) {
		pr_err("[SENSORS CORE] class_register failed (%d)\n", ret);
		return ret;
	}
	sensors_class_registered = true;
	return 0;
}

void sensors_class_exit(void)
{
	sensors_class_registered = false;
	class_unregister(&sensors_class);
}
