// SPDX-License-Identifier: GPL-2.0
/*
 * /sys/class/sec for Samsung's Android user space.
 *
 * Samsung's kernels keep this class in drivers/staging/samsung/sec_sysfs.c
 * and give every input device an "enabled" attribute in the input core.
 * Here both are helpers that the board's input drivers call.
 */

#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/input/sec_class.h>
#include <linux/kstrtox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

static const struct class sec_class = {
	.name = "sec",
};

static bool sec_class_registered;

/**
 * sec_device_create - create /sys/class/sec/<name>
 * @drvdata: what dev_get_drvdata() returns in the attribute callbacks
 * @name: directory name
 *
 * Returns the device or an ERR_PTR().  The device has no devt.
 */
struct device *sec_device_create(void *drvdata, const char *name)
{
	if (!sec_class_registered)
		return ERR_PTR(-ENODEV);

	return device_create(&sec_class, NULL, MKDEV(0, 0), drvdata, "%s",
			     name);
}
EXPORT_SYMBOL_GPL(sec_device_create);

void sec_device_destroy(struct device *dev)
{
	if (!IS_ERR_OR_NULL(dev))
		device_unregister(dev);
}
EXPORT_SYMBOL_GPL(sec_device_destroy);

struct sec_input_enabled {
	struct device_attribute attr;
	struct input_dev *input;
	int (*set)(struct input_dev *input, bool on);
	struct mutex lock;
	bool enabled;
};

static ssize_t enabled_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct sec_input_enabled *en =
		container_of(attr, struct sec_input_enabled, attr);

	return sysfs_emit(buf, "%d\n", en->enabled);
}

static ssize_t enabled_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct sec_input_enabled *en =
		container_of(attr, struct sec_input_enabled, attr);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	guard(mutex)(&en->lock);

	if (on == en->enabled)
		return count;

	ret = en->set(en->input, on);
	if (ret)
		return ret;

	en->enabled = on;

	return count;
}

static void sec_input_enabled_remove(void *data)
{
	struct sec_input_enabled *en = data;

	device_remove_file(&en->input->dev, &en->attr);
}

/**
 * devm_sec_input_enabled_add - give a registered input device "enabled"
 * @parent: device whose driver owns @input; the attribute goes when it unbinds
 * @input: registered input device
 * @set: called with the new state when user space changes it
 *
 * The attribute reads 1 at first: the device is expected to run.
 */
int devm_sec_input_enabled_add(struct device *parent, struct input_dev *input,
			       int (*set)(struct input_dev *input, bool on))
{
	struct sec_input_enabled *en;
	int ret;

	en = devm_kzalloc(parent, sizeof(*en), GFP_KERNEL);
	if (!en)
		return -ENOMEM;

	en->input = input;
	en->set = set;
	en->enabled = true;
	mutex_init(&en->lock);

	sysfs_attr_init(&en->attr.attr);
	en->attr.attr.name = "enabled";
	en->attr.attr.mode = 0664;
	en->attr.show = enabled_show;
	en->attr.store = enabled_store;

	ret = device_create_file(&input->dev, &en->attr);
	if (ret)
		return ret;

	return devm_add_action_or_reset(parent, sec_input_enabled_remove, en);
}
EXPORT_SYMBOL_GPL(devm_sec_input_enabled_add);

static int __init sec_class_init(void)
{
	int ret;

	ret = class_register(&sec_class);
	if (ret)
		return ret;

	sec_class_registered = true;

	return 0;
}
subsys_initcall(sec_class_init);

static void __exit sec_class_exit(void)
{
	sec_class_registered = false;
	class_unregister(&sec_class);
}
module_exit(sec_class_exit);

MODULE_DESCRIPTION("Samsung /sys/class/sec helpers");
MODULE_LICENSE("GPL");
