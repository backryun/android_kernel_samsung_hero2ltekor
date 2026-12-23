/*
 * drivers/media/platform/exynos/mfc/s5p_mfc_mem.h
 *
 * Copyright (c) 2010 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#ifndef __S5P_MFC_MEM_H
#define __S5P_MFC_MEM_H __FILE__

#include <linux/platform_device.h>
#include <linux/dma-mapping.h>
#include <media/videobuf2-v4l2.h>

#include "s5p_mfc_common.h"

/*
 * HERO2: memory handling on this kernel.
 *
 * Samsung's driver sat on its own videobuf2 allocator for ION
 * (videobuf2-ion) and on exynos-iovmm.  Here:
 *  - queue buffers are dma-bufs only (what the codec user space of the
 *    phone hands in), attached with the small allocator in s5p_mfc_mem.c;
 *    the IOMMU (exynos-iommu behind the DMA API) makes them contiguous
 *    for the device;
 *  - the driver's own buffers come from dma_alloc_coherent() and are
 *    described by struct s5p_mfc_priv_buf, the "cookie" the old helpers
 *    passed around;
 *  - the firmware gets a fixed place, see s5p_mfc_mem.c.
 */

/* I/O virtual address of the firmware: the lowest address the MFC sees */
#define MFC_FW_IOVA_BASE	0x10000000UL
/* Firmware, device context and the pool of instance context buffers */
#define MFC_FW_REGION_SIZE	SZ_16M
/* The pool starts here inside the region */
#define MFC_FW_POOL_OFFSET	SZ_2M
#define MFC_FW_POOL_SHIFT	17	/* 128 KiB chunks */
#define MFC_FW_POOL_CHUNKS	\
	((MFC_FW_REGION_SIZE - MFC_FW_POOL_OFFSET) >> MFC_FW_POOL_SHIFT)

/* Everything the device addresses lies below this (31 bits) */
#define MFC_DMA_MASK		DMA_BIT_MASK(31)

struct s5p_mfc_priv_buf {
	struct s5p_mfc_dev *mdev;
	size_t size;
	void *virt;
	dma_addr_t dma;
	/* from the pool behind the firmware: first chunk, number of chunks */
	bool pooled;
	unsigned int chunk;
	unsigned int nr_chunks;
};

/* Offset base used to differentiate between CAPTURE and OUTPUT
*  while mmaping */
#define DST_QUEUE_OFF_BASE      (TASK_SIZE / 2)

static inline dma_addr_t s5p_mfc_mem_plane_addr(
	struct s5p_mfc_ctx *c, struct vb2_buffer *v, unsigned int n)
{
	dma_addr_t *addr = vb2_plane_cookie(v, n);

	return addr ? *addr : 0;
}

void *s5p_mfc_mem_alloc_priv(void *alloc_ctx, size_t size);
void *s5p_mfc_mem_alloc_pool(struct s5p_mfc_dev *dev, size_t size);
void s5p_mfc_mem_free_priv(void *cookie);

static inline dma_addr_t s5p_mfc_mem_daddr_priv(void *cookie)
{
	struct s5p_mfc_priv_buf *buf = cookie;

	return buf->dma;
}

static inline void *s5p_mfc_mem_vaddr_priv(void *cookie)
{
	struct s5p_mfc_priv_buf *buf = cookie;

	return buf->virt;
}

/*
 * Cache maintenance.  The driver's own buffers are coherent mappings.  A
 * dma-buf of a queue stays mapped for the device as long as it sits in its
 * videobuf2 slot (the firmware goes on using a frame as a reference after
 * it was dequeued for display), so the exporter's synchronisation at map
 * time happens once only: the data written by user space before each QBUF
 * and the frame written by the hardware before each DQBUF are synchronised
 * here, as videobuf2-ion did for Samsung.
 */
void s5p_mfc_mem_sync_vb(struct vb2_buffer *vb, u32 num_planes, bool for_cpu);

static inline int s5p_mfc_mem_prepare(struct vb2_buffer *vb)
{
	s5p_mfc_mem_sync_vb(vb, vb->num_planes, false);
	return 0;
}

static inline void s5p_mfc_mem_finish(struct vb2_buffer *vb)
{
	s5p_mfc_mem_sync_vb(vb, vb->num_planes, true);
}

static inline void s5p_mfc_mem_set_cacheable(void *alloc_ctx, bool cacheable)
{
}

static inline void s5p_mfc_mem_clean_priv(void *vb_priv, void *start,
					  off_t offset, size_t size)
{
}

static inline void s5p_mfc_mem_inv_priv(void *vb_priv, void *start,
					off_t offset, size_t size)
{
}

/* The kernel wrote into the buffer: write the caches back */
static inline int s5p_mfc_mem_clean_vb(struct vb2_buffer *vb, u32 num_planes)
{
	s5p_mfc_mem_sync_vb(vb, num_planes, false);
	return 0;
}

/*
 * Samsung invalidated the caches here before reading a stream buffer
 * through the kernel mapping.  The kernel and user space see the same
 * cache lines on this CPU; nothing to do.
 */
static inline int s5p_mfc_mem_inv_vb(struct vb2_buffer *vb, u32 num_planes)
{
	return 0;
}

static inline int s5p_mfc_mem_flush_vb(struct vb2_buffer *vb, u32 num_planes)
{
	s5p_mfc_mem_sync_vb(vb, num_planes, false);
	return 0;
}

const struct vb2_mem_ops *s5p_mfc_mem_ops(void);

/* A buffer of user space (dma-buf fd) mapped into the kernel */
int s5p_mfc_mem_get_user_shared_handle(struct s5p_mfc_ctx *ctx,
				       struct mfc_user_shared_handle *handle);
void s5p_mfc_mem_cleanup_user_shared_handle(
				struct mfc_user_shared_handle *handle);

int s5p_mfc_alloc_firmware(struct s5p_mfc_dev *dev);
int s5p_mfc_load_firmware(struct s5p_mfc_dev *dev);
int s5p_mfc_release_firmware(struct s5p_mfc_dev *dev);

#endif /* __S5P_MFC_MEM_H */
