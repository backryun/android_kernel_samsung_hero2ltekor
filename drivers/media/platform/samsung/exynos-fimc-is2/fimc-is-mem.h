/*
 * Samsung Exynos5 SoC series FIMC-IS driver
 *
 *
 * Copyright (c) 2011 Samsung Electronics Co., Ltd
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#ifndef FIMC_IS_MEM_H
#define FIMC_IS_MEM_H

#include <linux/platform_device.h>
#include <linux/dma-mapping.h>
#include <linux/dma-direction.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

struct fimc_is_minfo {
	dma_addr_t	base;		/* buffer base */
	size_t		size;		/* total length */
	dma_addr_t	vaddr_base;	/* buffer base */
	dma_addr_t	vaddr_curr;	/* current addr */
	void		*bitproc_buf;
	void		*fw_cookie;

	dma_addr_t	dvaddr;
	ulong		kvaddr;
	u32		dvaddr_debug;
	ulong		kvaddr_debug;
	u32		dvaddr_fshared;
	ulong		kvaddr_fshared;
	u32		dvaddr_region;
	ulong		kvaddr_region;
	u32		dvaddr_shared; /*shared region of is region*/
	ulong		kvaddr_shared;
	u32		dvaddr_odc;
	ulong		kvaddr_odc;
	u32		dvaddr_dis;
	ulong		kvaddr_dis;
	u32		dvaddr_3dnr;
	ulong		kvaddr_3dnr;
	u32		dvaddr_fd[3];	/* FD map buffer region */
	ulong		kvaddr_fd[3];	/* NUM_FD_INTERNAL_BUF = 3 */
	u32		dvaddr_vra;
	ulong		kvaddr_vra;
};

/*
 * Memory of the video nodes: videobuf2-dma-contig through the DMA API of
 * the camera device (fimc_is), which sits behind the six camera sysmmus and
 * so gives all nodes one device address space, as Samsung's videobuf2-ion
 * context did.  The "cookie" of a plane is what vb2_plane_cookie() returns
 * for that allocator: a pointer to the plane's device address.
 */
struct fimc_is_vb2 {
	const struct vb2_mem_ops *ops;

	unsigned long (*plane_dvaddr)(ulong cookie, u32 plane_no);
	unsigned long (*plane_kvaddr)(struct vb2_buffer *vb, u32 plane_no);
	unsigned long (*plane_cookie)(struct vb2_buffer *vb, u32 plane_no);
};

struct fimc_is_mem {
	struct platform_device		*pdev;
	/* the device every buffer is allocated or mapped for */
	struct device			*alloc_ctx;

	const struct fimc_is_vb2	*vb2;
};

extern const struct fimc_is_vb2 fimc_is_vb2_dc;

int fimc_is_mem_probe(struct fimc_is_mem *this,
	struct platform_device *pdev);

/* the driver's own memory (firmware and its shared regions) */
void *fimc_is_mem_private_alloc(struct fimc_is_mem *mem, size_t size);
void fimc_is_mem_private_free(void *cookie);
dma_addr_t fimc_is_mem_private_dvaddr(void *cookie);
void *fimc_is_mem_private_kvaddr(void *cookie);
void fimc_is_mem_private_sync_for_device(void *cookie, off_t offset,
	size_t size, enum dma_data_direction dir);
void fimc_is_mem_private_sync_for_cpu(void *cookie, off_t offset,
	size_t size, enum dma_data_direction dir);

/* cache maintenance on a part of a plane of a video buffer */
void fimc_is_mem_plane_sync_for_device(ulong cookie, off_t offset,
	size_t size, enum dma_data_direction dir);
void fimc_is_mem_plane_sync_for_cpu(ulong cookie, off_t offset,
	size_t size, enum dma_data_direction dir);

#endif
