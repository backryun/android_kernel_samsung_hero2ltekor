/*
 * Samsung EXYNOS FIMC-IS (Imaging Subsystem) driver
 *
 * Copyright (C) 2015 Samsung Electronics Co., Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/device.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/firmware.h>

#include "fimc-is-binary.h"

/*
 * HERO2: Samsung's loader first reads the binary with kernel_read() from a
 * path of the Android file systems (/system/vendor/firmware, /data) and only
 * then asks request_firmware(). A driver does not open files on this kernel:
 * every binary comes from request_firmware(), under the same name.
 */

/* vmalloc() is a macro on this kernel and has no address to take */
static void *fimc_is_binary_vmalloc(unsigned long size)
{
	return vmalloc(size);
}

static void fimc_is_binary_vfree(const void *buf)
{
	vfree(buf);
}

/**
  * setup_binary_loader: customize an instance of the binary loader
  * @bin: pointer to fimc_is_binary structure
  * @retry_cnt: retry count of request_firmware
  * @retry_err: specific error number for retry of request_firmware
  * @alloc: custom allocation function for file system loading
  * @free: custom free function for file system loading
  **/
void setup_binary_loader(struct fimc_is_binary *bin,
				unsigned int retry_cnt, int retry_err,
				void *(*alloc)(unsigned long size),
				void (*free)(const void *buf))
{
	bin->retry_cnt = retry_cnt;
	bin->retry_err = retry_err;

	if (alloc && free) {
		bin->alloc = alloc;
		bin->free = free;
	} else {
		/* set vmalloc/vfree as a default */
		bin->alloc = fimc_is_binary_vmalloc;
		bin->free =  fimc_is_binary_vfree;
	}

	bin->customized = (unsigned long)bin;
}

 /**
  * request_binary: send loading request to the loader
  * @bin: pointer to fimc_is_binary structure
  * @path: path of binary file
  * @name: name of binary file
  * @device: device for which binary is being loaded
  **/
int request_binary(struct fimc_is_binary *bin, const char *path,
				const char *name, struct device *device)
{
	unsigned int retry_cnt = 0;
	int retry_err = 0;
	int ret;

	bin->data = NULL;
	bin->size = 0;
	bin->fw = NULL;

	/* whether the loader is customized or not */
	if (bin->customized != (unsigned long)bin) {
		bin->alloc = fimc_is_binary_vmalloc;
		bin->free =  fimc_is_binary_vfree;
	} else {
		retry_cnt = bin->retry_cnt;
		retry_err = bin->retry_err;
	}

	/* @path is where Samsung read the file itself; see above */
	if (!device)
		return -ENOENT;

	/* ask to 'request_firmware' */
	do {
		ret = request_firmware(&bin->fw, name, device);

		if (!ret) {
			bin->data = (void *)bin->fw->data;
			bin->size = bin->fw->size;

			break;
		}

		/*
		 * if no specific error for retry is given;
		 * whatever any error is occurred, we should retry
		 */
		if (!bin->retry_err)
			retry_err = ret;
	} while (retry_cnt-- && (retry_err == ret));

	return ret;
}

/**
 * release_firmware: release the resource related to a binary
 * @bin: binary resource to release
**/
void release_binary(struct fimc_is_binary *bin)
{
	if (bin->fw)
		release_firmware(bin->fw);
	else if (bin->data)
		bin->free(bin->data);
}

/**
 * was_loaded_by: how was a binary loaded
 * @bin: pointer to fimc_is_binary structure
**/
int was_loaded_by(struct fimc_is_binary *bin)
{
	if (bin->fw)
		return 1;	/* by request_firmware */
	else if (bin->data)
		return 0;	/* a buffer of the caller */
	else
		return -EINVAL;
}
