// SPDX-License-Identifier: GPL-2.0-only
/*
 * Record buffer for the sensor hub's IIO devices.
 *
 * The sensor HAL reads fixed size records from /dev/iio:deviceN: the hub's
 * data for one sensor followed by a 64 bit time stamp, 9 to 72 bytes.  The
 * driver describes such a record to the IIO core as one "channel".
 *
 * The generic kfifo buffer takes its element size from the core, and the
 * core pads a scan to a multiple of its largest element with ALIGN(), which
 * wants a power of two.  For a 14 byte accelerometer record that gives 18
 * byte elements (Samsung's 3.18 core did not pad, and the HAL expects 14).
 * The record layout is a contract between this driver and the HAL, not
 * something for the core to compute, so the driver brings its own buffer:
 * the kfifo buffer of drivers/iio/buffer/kfifo_buf.c with the element size
 * fixed at allocation.
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/kfifo.h>
#include <linux/log2.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/iio/iio.h>
#include <linux/iio/buffer.h>
#include <linux/iio/buffer_impl.h>

#include "ssp_iio.h"

struct ssp_iio_buffer {
	struct iio_buffer buffer;
	struct kfifo kf;
	struct mutex user_lock;
	unsigned int record_size;
	bool update_needed;
};

#define to_ssp_iio_buffer(r) container_of(r, struct ssp_iio_buffer, buffer)

static int ssp_iio_buffer_request_update(struct iio_buffer *r)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);
	int ret = 0;

	mutex_lock(&buf->user_lock);
	if (buf->update_needed) {
		kfifo_free(&buf->kf);
		if (r->length == 0 ||
		    roundup_pow_of_two(r->length) > UINT_MAX / buf->record_size)
			ret = -EINVAL;
		else
			ret = __kfifo_alloc((struct __kfifo *)&buf->kf,
					    r->length, buf->record_size,
					    GFP_KERNEL);
		if (ret >= 0)
			buf->update_needed = false;
	} else {
		kfifo_reset_out(&buf->kf);
	}
	mutex_unlock(&buf->user_lock);

	return ret;
}

/* The core's idea of the scan size is not used: see the top of the file */
static int ssp_iio_buffer_set_bytes_per_datum(struct iio_buffer *r, size_t bpd)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);

	r->bytes_per_datum = buf->record_size;
	return 0;
}

static int ssp_iio_buffer_set_length(struct iio_buffer *r, unsigned int length)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);

	/* Avoid an invalid state */
	if (length < 2)
		length = 2;
	if (r->length != length) {
		r->length = length;
		buf->update_needed = true;
	}
	return 0;
}

static int ssp_iio_buffer_store_to(struct iio_buffer *r, const void *data)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);

	if (kfifo_in(&buf->kf, data, 1) != 1)
		return -EBUSY;
	return 0;
}

static int ssp_iio_buffer_read(struct iio_buffer *r, size_t n, char __user *ubuf)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);
	int ret, copied;

	if (mutex_lock_interruptible(&buf->user_lock))
		return -ERESTARTSYS;

	if (!kfifo_initialized(&buf->kf) || n < kfifo_esize(&buf->kf))
		ret = -EINVAL;
	else
		ret = kfifo_to_user(&buf->kf, ubuf, n, &copied);
	mutex_unlock(&buf->user_lock);
	if (ret < 0)
		return ret;

	return copied;
}

static size_t ssp_iio_buffer_data_available(struct iio_buffer *r)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);
	size_t samples;

	mutex_lock(&buf->user_lock);
	samples = kfifo_len(&buf->kf);
	mutex_unlock(&buf->user_lock);
	return samples;
}

static void ssp_iio_buffer_release(struct iio_buffer *r)
{
	struct ssp_iio_buffer *buf = to_ssp_iio_buffer(r);

	mutex_destroy(&buf->user_lock);
	kfifo_free(&buf->kf);
	kfree(buf);
}

static const struct iio_buffer_access_funcs ssp_iio_buffer_access_funcs = {
	.store_to = ssp_iio_buffer_store_to,
	.read = ssp_iio_buffer_read,
	.data_available = ssp_iio_buffer_data_available,
	.request_update = ssp_iio_buffer_request_update,
	.set_bytes_per_datum = ssp_iio_buffer_set_bytes_per_datum,
	.set_length = ssp_iio_buffer_set_length,
	.release = ssp_iio_buffer_release,
	.modes = INDIO_BUFFER_SOFTWARE,
};

static void ssp_iio_buffer_put(void *buffer)
{
	iio_buffer_put(buffer);
}

/**
 * devm_ssp_iio_buffer_setup - give an IIO device its record buffer
 * @dev: device whose life time bounds the buffer
 * @indio_dev: not yet registered
 * @record_size: bytes per record as user space reads them
 */
int devm_ssp_iio_buffer_setup(struct device *dev, struct iio_dev *indio_dev,
			      unsigned int record_size)
{
	struct ssp_iio_buffer *buf;
	int ret;

	if (!record_size)
		return -EINVAL;

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf->record_size = record_size;
	buf->update_needed = true;
	iio_buffer_init(&buf->buffer);
	buf->buffer.access = &ssp_iio_buffer_access_funcs;
	buf->buffer.bytes_per_datum = record_size;
	buf->buffer.length = 2;
	mutex_init(&buf->user_lock);

	ret = devm_add_action_or_reset(dev, ssp_iio_buffer_put, &buf->buffer);
	if (ret)
		return ret;

	indio_dev->modes |= INDIO_BUFFER_SOFTWARE;

	return iio_device_attach_buffer(indio_dev, &buf->buffer);
}

/**
 * ssp_iio_buffer_select_record - make the buffer startable from sysfs
 * @indio_dev: registered
 * @scan_index: of the device's one channel
 *
 * The HAL sets buffer/length and writes 1 to buffer/enable; it does not touch
 * scan_elements.  Samsung's 3.18 IIO core starts a buffer with an empty scan
 * mask as long as the time stamp is on, today's core wants a scan element.
 * There is one channel per device and nothing to choose, so it is selected
 * here once and for all.
 */
void ssp_iio_buffer_select_record(struct iio_dev *indio_dev,
				  unsigned int scan_index)
{
	struct iio_buffer *buffer = indio_dev->buffer;

	if (buffer && buffer->scan_mask)
		__set_bit(scan_index, buffer->scan_mask);
}
