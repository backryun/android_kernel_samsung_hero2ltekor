/* SPDX-License-Identifier: GPL-2.0 */
/*
 * /sys/class/sec: the directory Samsung's Android user space looks in for
 * the board devices (tsp, sec_touchkey, sec_key, ...), and the "enabled"
 * attribute it expects on their input devices.
 */
#ifndef _LINUX_INPUT_SEC_CLASS_H
#define _LINUX_INPUT_SEC_CLASS_H

struct device;
struct input_dev;

struct device *sec_device_create(void *drvdata, const char *name);
void sec_device_destroy(struct device *dev);

int devm_sec_input_enabled_add(struct device *parent, struct input_dev *input,
			       int (*set)(struct input_dev *input, bool on));

#endif
