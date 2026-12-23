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

#include <linux/module.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/device.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <video/videonode.h>
#include <asm/cacheflush.h>
#include <linux/firmware.h>
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/videodev2.h>
#include <linux/videodev2_exynos_camera.h>
#include <linux/vmalloc.h>
#include <linux/interrupt.h>
#include <linux/of.h>

#include "fimc-is-core.h"
#include "fimc-is-cmd.h"
#include "fimc-is-regs.h"
#include "fimc-is-err.h"

/*
 * Video buffers.  No ION and no videobuf2-ion on this kernel: the planes are
 * handled by videobuf2-dma-contig for the camera device.  Its DMA API runs
 * through the IOMMU (the sysmmus named in the "iommus" property), so a plane
 * need not be physically contiguous; its pages are mapped into one range of
 * the device address space.
 */
static ulong plane_dvaddr(ulong cookie, u32 plane_no)
{
	dma_addr_t *dva = (dma_addr_t *)cookie;

	if (WARN_ON(!dva))
		return 0;

	return (ulong)*dva;
}

static ulong plane_kvaddr(struct vb2_buffer *vb, u32 plane_no)
{
	void *kvaddr = vb2_plane_vaddr(vb, plane_no);

	return (ulong)kvaddr;
}

static ulong plane_cookie(struct vb2_buffer *vb, u32 plane_no)
{
	void *cookie = vb2_plane_cookie(vb, plane_no);

	return (ulong)cookie;
}

const struct fimc_is_vb2 fimc_is_vb2_dc = {
	.ops		= &vb2_dma_contig_memops,
	.plane_dvaddr	= plane_dvaddr,
	.plane_kvaddr	= plane_kvaddr,
	.plane_cookie	= plane_cookie,
};

/*
 * Cache maintenance on a part of a plane, addressed by the plane's cookie.
 * Used for the metadata planes the kernel itself reads and writes.  The
 * pages behind the device addresses need not be contiguous: page by page.
 */
static void plane_sync(ulong cookie, off_t offset, size_t size,
	enum dma_data_direction dir, bool for_device)
{
	dma_addr_t *dva = (dma_addr_t *)cookie;
	struct device *dev = fimc_is_dev;
	dma_addr_t addr;

	if (!dva || !dev || !size)
		return;

	addr = *dva + offset;
	while (size) {
		size_t len = min_t(size_t, size, PAGE_SIZE - offset_in_page(addr));

		if (for_device)
			dma_sync_single_for_device(dev, addr, len, dir);
		else
			dma_sync_single_for_cpu(dev, addr, len, dir);
		addr += len;
		size -= len;
	}
}

void fimc_is_mem_plane_sync_for_device(ulong cookie, off_t offset,
	size_t size, enum dma_data_direction dir)
{
	plane_sync(cookie, offset, size, dir, true);
}

void fimc_is_mem_plane_sync_for_cpu(ulong cookie, off_t offset,
	size_t size, enum dma_data_direction dir)
{
	plane_sync(cookie, offset, size, dir, false);
}

/*
 * The driver's own memory: the block the image processor's firmware runs
 * in and shares with the kernel.  One coherent allocation of the camera
 * device.  Coherent memory needs no cache maintenance: the sync calls of
 * Samsung's code are kept as empty functions.
 *
 * Where it goes in the device address space: the ISP core wants it on a
 * 64 MiB boundary (FIMC_IS_FW_BASE_MASK), and it has to be the lowest
 * thing in the address space, below every buffer the firmware is given
 * later (on the earlier 5.10 port the firmware took a data abort on
 * buffers above its own memory: round 229).  Samsung's IOVMM put it at
 * the start of its window, 0x10000000.  exynos-iommu reserves everything
 * below that window for this device; iommu-dma allocates from the top of
 * the coherent mask down, aligned to the size rounded up to a power of
 * two (64 MiB for the ~54 MiB block).  With the coherent mask lowered to
 * the end of the first 64 MiB of the window for this one allocation, the
 * only place it can get is the start of the window.  Any other address
 * fails the allocation.
 */
#define FIMC_IS_FW_IOVA		0x10000000
#define FIMC_IS_FW_IOVA_LIMIT	(FIMC_IS_FW_IOVA + FIMC_IS_FW_BASE_MASK)
struct fimc_is_priv_buf {
	struct device	*dev;
	size_t		size;
	void		*kvaddr;
	dma_addr_t	dvaddr;
};

void *fimc_is_mem_private_alloc(struct fimc_is_mem *mem, size_t size)
{
	struct fimc_is_priv_buf *buf;
	u64 mask;
	int ret;

	if (!mem || !mem->alloc_ctx)
		return ERR_PTR(-ENODEV);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->dev = mem->alloc_ctx;
	buf->size = PAGE_ALIGN(size);
	if (buf->size > FIMC_IS_FW_BASE_MASK + 1) {
		kfree(buf);
		return ERR_PTR(-EINVAL);
	}

	mask = buf->dev->coherent_dma_mask;
	ret = dma_set_coherent_mask(buf->dev, FIMC_IS_FW_IOVA_LIMIT);
	if (!ret)
		buf->kvaddr = dma_alloc_coherent(buf->dev, buf->size,
						 &buf->dvaddr, GFP_KERNEL);
	dma_set_coherent_mask(buf->dev, mask);
	if (!buf->kvaddr) {
		dev_err(buf->dev, "firmware memory: %zu bytes below %#x not allocated (%d)\n",
			buf->size, FIMC_IS_FW_IOVA_LIMIT, ret);
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	if (buf->dvaddr != FIMC_IS_FW_IOVA) {
		dev_err(buf->dev, "firmware memory at %pad, not at %#x\n",
			&buf->dvaddr, FIMC_IS_FW_IOVA);
		dma_free_coherent(buf->dev, buf->size, buf->kvaddr,
				  buf->dvaddr);
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}
	dev_info(buf->dev, "firmware memory: %#zx bytes at %pad\n", buf->size,
		 &buf->dvaddr);

	return buf;
}

void fimc_is_mem_private_free(void *cookie)
{
	struct fimc_is_priv_buf *buf = cookie;

	if (IS_ERR_OR_NULL(buf))
		return;

	dma_free_coherent(buf->dev, buf->size, buf->kvaddr, buf->dvaddr);
	kfree(buf);
}

dma_addr_t fimc_is_mem_private_dvaddr(void *cookie)
{
	struct fimc_is_priv_buf *buf = cookie;

	return buf->dvaddr;
}

void *fimc_is_mem_private_kvaddr(void *cookie)
{
	struct fimc_is_priv_buf *buf = cookie;

	return buf->kvaddr;
}

void fimc_is_mem_private_sync_for_device(void *cookie, off_t offset,
	size_t size, enum dma_data_direction dir)
{
}

void fimc_is_mem_private_sync_for_cpu(void *cookie, off_t offset,
	size_t size, enum dma_data_direction dir)
{
}

/*
 * Every user (the core and each sensor device) gets the same allocator
 * device, the camera core: one device address space for all video nodes.
 */
int fimc_is_mem_probe(struct fimc_is_mem *this,
	struct platform_device *pdev)
{
	if (!fimc_is_dev)
		return -EPROBE_DEFER;

	this->pdev = to_platform_device(fimc_is_dev);
	this->vb2 = &fimc_is_vb2_dc;
	this->alloc_ctx = fimc_is_dev;

	return 0;
}
