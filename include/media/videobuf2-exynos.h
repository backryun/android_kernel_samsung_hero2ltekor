/* SPDX-License-Identifier: GPL-2.0 */
/*
 * CPU caches of the dma-bufs in the queues of Samsung's media drivers
 *
 * Samsung's videobuf2 mapped a dma-buf each time it was queued and undid the
 * mapping when it was dequeued, and that kept the CPU caches right.  Today's
 * videobuf2 keeps the mapping as long as the same buffer comes back with the
 * same index, and leaves the caches to user space (DMA_BUF_IOCTL_SYNC).  The
 * camera HAL, gralloc and libscaler of this phone do not call that.
 *
 * ION does nothing here for a buffer that is not cached for the CPU, which is
 * what most of them are.
 */
#ifndef _MEDIA_VIDEOBUF2_EXYNOS_H
#define _MEDIA_VIDEOBUF2_EXYNOS_H

#include <linux/dma-buf.h>
#include <media/videobuf2-core.h>

/* buf_prepare: what the CPU wrote goes to memory before the device starts */
static inline void vb2_exynos_sync_for_device(struct vb2_buffer *vb)
{
	unsigned int i;

	if (vb->memory != VB2_MEMORY_DMABUF)
		return;

	for (i = 0; i < vb->num_planes; i++)
		if (!vb->planes[i].dbuf_duplicated)
			dma_buf_end_cpu_access(vb->planes[i].dbuf,
					       DMA_BIDIRECTIONAL);
}

/* buf_finish of a capture queue: the CPU sees what the device wrote */
static inline void vb2_exynos_sync_for_cpu(struct vb2_buffer *vb)
{
	unsigned int i;

	if (vb->memory != VB2_MEMORY_DMABUF)
		return;

	for (i = 0; i < vb->num_planes; i++)
		if (!vb->planes[i].dbuf_duplicated)
			dma_buf_begin_cpu_access(vb->planes[i].dbuf,
						 DMA_BIDIRECTIONAL);
}

#endif
