// SPDX-License-Identifier: GPL-2.0
/*
 * Factory calibration values for the sensor hub.
 *
 * Samsung's driver opens files below /efs from kernel context (filp_open
 * under set_fs(KERNEL_DS)), both to read the factory's calibration values
 * and to store new ones.  This driver opens no file.  User space hands the
 * content of each calibration file to the driver once per boot, through
 * the binary attributes
 *
 *	/sys/class/sec/sensorhub/factory_cal/accel		12 bytes
 *	/sys/class/sec/sensorhub/factory_cal/gyro		12 bytes
 *	/sys/class/sec/sensorhub/factory_cal/mag_hw_offset	 3 bytes
 *	/sys/class/sec/sensorhub/factory_cal/baro_delta		text, <= 10
 *	/sys/class/sec/sensorhub/factory_cal/prox_cal		1 to 4 bytes
 *
 * ("cat /efs/FactoryApp/gyro_cal_data > .../factory_cal/gyro"), before the
 * location hub daemon brings the hub up.  The bytes are kept as they are
 * and the places that used to read the file take them from here, with the
 * result a read of that file would have had; a value that was never
 * written reads as a missing file (-ENOENT), which is normal for some of
 * them.  Nothing is ever stored: every place that used to write a file
 * calls ssp_cal_write_refused() and keeps the new value in memory.
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <linux/stringify.h>
#include <linux/sysfs.h>

#include "ssp.h"

#define SSP_CAL_SIZE	16

static struct {
	u8 data[SSP_CAL_SIZE];
	size_t len;
} ssp_cal[SSP_CAL_MAX];
static DEFINE_MUTEX(ssp_cal_lock);

/**
 * ssp_cal_read - the start of a factory calibration value
 * @id: which one
 * @buf: where to
 * @size: bytes wanted
 *
 * Returns the number of bytes copied (at most @size), or -ENOENT if user
 * space has not provided the value.
 */
int ssp_cal_read(enum ssp_cal_id id, void *buf, size_t size)
{
	int ret = -ENOENT;

	mutex_lock(&ssp_cal_lock);
	if (ssp_cal[id].len) {
		ret = min(size, ssp_cal[id].len);
		memcpy(buf, ssp_cal[id].data, ret);
	}
	mutex_unlock(&ssp_cal_lock);
	return ret;
}

/**
 * ssp_cal_write_refused - stand-in for Samsung's writes to /efs
 * @path: the file the vendor driver would have written
 *
 * Returns -EROFS.
 */
int ssp_cal_write_refused(const char *path)
{
	pr_info("[SSP]: not writing %s: factory calibration is read-only here\n",
		path);
	return -EROFS;
}

static ssize_t ssp_cal_attr_read(struct file *file, struct kobject *kobj,
				 const struct bin_attribute *attr, char *buf,
				 loff_t off, size_t count)
{
	unsigned long id = (unsigned long)attr->private;
	ssize_t ret;

	mutex_lock(&ssp_cal_lock);
	ret = memory_read_from_buffer(buf, count, &off, ssp_cal[id].data,
				      ssp_cal[id].len);
	mutex_unlock(&ssp_cal_lock);
	return ret;
}

/* One write holds the whole value; an empty file never gets here. */
static ssize_t ssp_cal_attr_write(struct file *file, struct kobject *kobj,
				  const struct bin_attribute *attr, char *buf,
				  loff_t off, size_t count)
{
	unsigned long id = (unsigned long)attr->private;

	if (off || !count || count > SSP_CAL_SIZE)
		return -EINVAL;
	mutex_lock(&ssp_cal_lock);
	memcpy(ssp_cal[id].data, buf, count);
	ssp_cal[id].len = count;
	mutex_unlock(&ssp_cal_lock);
	return count;
}

#define SSP_CAL_ATTR(_id, _name)						\
	static const struct bin_attribute ssp_cal_attr_##_name = {	\
		.attr = { .name = __stringify(_name), .mode = 0600 },	\
		.private = (void *)_id,					\
		.size = SSP_CAL_SIZE,					\
		.read = ssp_cal_attr_read,				\
		.write = ssp_cal_attr_write,				\
	}

SSP_CAL_ATTR(SSP_CAL_ACCEL, accel);
SSP_CAL_ATTR(SSP_CAL_GYRO, gyro);
SSP_CAL_ATTR(SSP_CAL_MAG_HW_OFFSET, mag_hw_offset);
SSP_CAL_ATTR(SSP_CAL_BARO_DELTA, baro_delta);
SSP_CAL_ATTR(SSP_CAL_PROX, prox_cal);

static const struct bin_attribute *const ssp_cal_attrs[] = {
	&ssp_cal_attr_accel,
	&ssp_cal_attr_gyro,
	&ssp_cal_attr_mag_hw_offset,
	&ssp_cal_attr_baro_delta,
	&ssp_cal_attr_prox_cal,
	NULL,
};

const struct attribute_group ssp_cal_group = {
	.name = "factory_cal",
	.bin_attrs = ssp_cal_attrs,
};
