/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ION on Exynos 8890: heap ids, Samsung's allocation flags and the helpers
 * Samsung's display, GPU, codec, camera and scaler drivers expect.
 *
 * Heap ids and flag values are the ones of Samsung's 3.18 kernel for this
 * SoC (its header of the same name and its ION uapi header) and of the open
 * user space libraries (libion_exynos).
 */
#ifndef _LINUX_EXYNOS_ION_H
#define _LINUX_EXYNOS_ION_H

#include <linux/dma-direction.h>
#include <linux/ion.h>
#include <linux/types.h>

struct device;
struct dma_buf;
struct sg_table;

/* Heap ids: bit numbers of the heap mask, as in the stock device tree. */
#define ION_EXYNOS_HEAP_ID_SYSTEM		0
#define ION_EXYNOS_HEAP_ID_CRYPTO		1
#define ION_EXYNOS_HEAP_ID_VIDEO_FW		2
#define ION_EXYNOS_HEAP_ID_VIDEO_STREAM		3
#define ION_EXYNOS_HEAP_ID_RESERVED		4
#define ION_EXYNOS_HEAP_ID_VIDEO_FRAME		5
#define ION_EXYNOS_HEAP_ID_VIDEO_SCALER		6
#define ION_EXYNOS_HEAP_ID_VIDEO_NFW		7
#define ION_EXYNOS_HEAP_ID_GPU_CRC		8
#define ION_EXYNOS_HEAP_ID_GPU_BUFFER		9
#define ION_EXYNOS_HEAP_ID_CAMERA		10
#define ION_EXYNOS_HEAP_ID_SECURE_CAMERA	11

#define EXYNOS_ION_HEAP_SYSTEM_MASK		BIT(ION_EXYNOS_HEAP_ID_SYSTEM)
#define EXYNOS_ION_HEAP_CRYPTO_MASK		BIT(ION_EXYNOS_HEAP_ID_CRYPTO)
#define EXYNOS_ION_HEAP_VIDEO_FW_MASK		BIT(ION_EXYNOS_HEAP_ID_VIDEO_FW)
#define EXYNOS_ION_HEAP_VIDEO_STREAM_MASK	BIT(ION_EXYNOS_HEAP_ID_VIDEO_STREAM)
#define EXYNOS_ION_HEAP_VIDEO_FRAME_MASK	BIT(ION_EXYNOS_HEAP_ID_VIDEO_FRAME)
#define EXYNOS_ION_HEAP_VIDEO_SCALER_MASK	BIT(ION_EXYNOS_HEAP_ID_VIDEO_SCALER)
#define EXYNOS_ION_HEAP_VIDEO_NFW_MASK		BIT(ION_EXYNOS_HEAP_ID_VIDEO_NFW)

/*
 * Allocation flags next to ION_FLAG_CACHED (1).  User space passes them;
 * this ION accepts all of them and acts on none:
 *  - CACHED_NEEDS_SYNC, SYNC_FORCE: cache maintenance happens when a device
 *    maps the buffer and in DMA_BUF_IOCTL_SYNC;
 *  - NOZEROED: buffers are always handed out zeroed;
 *  - MAY_HWRENDER: a hint;
 *  - PROTECTED: content protection is not implemented, the buffer is
 *    ordinary memory (a one-time warning is logged).
 */
#define ION_FLAG_CACHED_NEEDS_SYNC	2
#define ION_FLAG_PRESERVE_KMAP		4
#define ION_FLAG_NOZEROED		8
#define ION_FLAG_PROTECTED		16
#define ION_FLAG_SYNC_FORCE		32
#define ION_FLAG_MAY_HWRENDER		64

#ifdef CONFIG_ION_EXYNOS

/*
 * Cache maintenance on a buffer outside of a DMA mapping, for drivers that
 * keep a buffer mapped to their device and hand it back and forth with the
 * CPU.  Nothing is done for buffers that are not cached for the CPU
 * (allocated without ION_FLAG_CACHED) and for dma-bufs that are not ION's.
 * @dev is unused; it is there because Samsung's drivers pass it.
 */
void exynos_ion_sync_dmabuf_for_device(struct device *dev,
				       struct dma_buf *dmabuf, size_t size,
				       enum dma_data_direction dir);
void exynos_ion_sync_dmabuf_for_cpu(struct device *dev,
				    struct dma_buf *dmabuf, size_t size,
				    enum dma_data_direction dir);
void exynos_ion_sync_sg_for_device(struct device *dev, size_t size,
				   struct sg_table *sgt,
				   enum dma_data_direction dir);
void exynos_ion_sync_sg_for_cpu(struct device *dev, size_t size,
				struct sg_table *sgt,
				enum dma_data_direction dir);
void exynos_ion_sync_vaddr_for_device(struct device *dev, void *vaddr,
				      size_t size, off_t offset,
				      enum dma_data_direction dir);
void exynos_ion_sync_vaddr_for_cpu(struct device *dev, void *vaddr,
				   size_t size, off_t offset,
				   enum dma_data_direction dir);

/* 1: cached for the CPU and needs explicit syncs, 0: not, -EINVAL: not ION */
int ion_cached_needsync_dmabuf(struct dma_buf *dmabuf);

/*
 * Physical address and length of an ION buffer made of one contiguous
 * piece (the replacement of ion_phys()); -EINVAL otherwise.
 */
int exynos_ion_dmabuf_phys(struct dma_buf *dmabuf, phys_addr_t *phys,
			   size_t *len);

/*
 * Base and size of the memory region behind a contiguous heap.
 * @heap_id is an ION_EXYNOS_HEAP_ID_* value.  Unlike on 3.18 this also
 * answers for CMA regions.
 */
int ion_exynos_contig_heap_info(int heap_id, phys_addr_t *phys, size_t *size);

#else

static inline void exynos_ion_sync_dmabuf_for_device(struct device *dev,
						     struct dma_buf *dmabuf,
						     size_t size,
						     enum dma_data_direction dir)
{
}

static inline void exynos_ion_sync_dmabuf_for_cpu(struct device *dev,
						  struct dma_buf *dmabuf,
						  size_t size,
						  enum dma_data_direction dir)
{
}

static inline void exynos_ion_sync_sg_for_device(struct device *dev,
						 size_t size,
						 struct sg_table *sgt,
						 enum dma_data_direction dir)
{
}

static inline void exynos_ion_sync_sg_for_cpu(struct device *dev, size_t size,
					      struct sg_table *sgt,
					      enum dma_data_direction dir)
{
}

static inline void exynos_ion_sync_vaddr_for_device(struct device *dev,
						    void *vaddr, size_t size,
						    off_t offset,
						    enum dma_data_direction dir)
{
}

static inline void exynos_ion_sync_vaddr_for_cpu(struct device *dev,
						 void *vaddr, size_t size,
						 off_t offset,
						 enum dma_data_direction dir)
{
}

static inline int ion_cached_needsync_dmabuf(struct dma_buf *dmabuf)
{
	return -EINVAL;
}

static inline int exynos_ion_dmabuf_phys(struct dma_buf *dmabuf,
					 phys_addr_t *phys, size_t *len)
{
	return -ENODEV;
}

static inline int ion_exynos_contig_heap_info(int heap_id, phys_addr_t *phys,
					      size_t *size)
{
	return -ENODEV;
}

#endif /* CONFIG_ION_EXYNOS */

#endif /* _LINUX_EXYNOS_ION_H */
