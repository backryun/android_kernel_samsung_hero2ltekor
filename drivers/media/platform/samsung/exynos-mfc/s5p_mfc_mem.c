/*
 * drivers/media/platform/exynos/mfc/s5p_mfc_mem.c
 *
 * Copyright (c) 2010 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * HERO2: rewritten for this kernel (DMA API through exynos-iommu instead
 * of videobuf2-ion and exynos-iovmm), see s5p_mfc_mem.h.
 */

#include <linux/module.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/iosys-map.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "s5p_mfc_mem.h"

/*
 * videobuf2 memory operations: dma-buf import only.
 *
 * Like videobuf2-dma-contig's dma-buf half, with two differences: the
 * scatter list is kept (for the cache synchronisation, s5p_mfc_mem.h), and
 * the length of the mapping is taken from the DMA addresses, not from the
 * number of entries: an exporter may leave the entry count of the list
 * unchanged when the IOMMU has merged it into one range.
 */
struct s5p_mfc_dmabuf {
	struct device *dev;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	dma_addr_t dma_addr;
	unsigned long size;
	enum dma_data_direction dir;
	struct iosys_map map;
	bool vmapped;
};

static void *s5p_mfc_dmabuf_attach(struct vb2_buffer *vb, struct device *dev,
				   struct dma_buf *dbuf, unsigned long size)
{
	struct s5p_mfc_dmabuf *buf;

	if (dbuf->size < size)
		return ERR_PTR(-EFAULT);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->dev = dev;
	buf->size = size;
	/* For the cache synchronisation only; see s5p_mfc_dmabuf_map() */
	buf->dir = vb->vb2_queue->dma_dir;
	buf->att = dma_buf_attach(dbuf, dev);
	if (IS_ERR(buf->att)) {
		void *err = ERR_CAST(buf->att);

		kfree(buf);
		return err;
	}

	/*
	 * The mapping is DMA_BIDIRECTIONAL, and undoing such a mapping
	 * invalidates the CPU caches of the buffer.  videobuf2 undoes it late:
	 * when another dma-buf is queued with the same index.  User space owns
	 * the buffer again by then and may be writing the next frame into it;
	 * what it had written so far was thrown away, and the decoder read the
	 * previous contents.  So the mapping of what user space fills leaves
	 * the caches alone, and s5p_mfc_mem_prepare() writes them back each
	 * time the buffer is queued.
	 */
	if (buf->dir == DMA_TO_DEVICE)
		buf->att->dma_map_attrs |= DMA_ATTR_SKIP_CPU_SYNC;

	return buf;
}

static int s5p_mfc_dmabuf_map(void *priv)
{
	struct s5p_mfc_dmabuf *buf = priv;
	struct scatterlist *s;
	struct sg_table *sgt;
	dma_addr_t expected;
	unsigned long len = 0;
	unsigned int i;

	if (buf->sgt)
		return 0;

	/*
	 * Always readable and writable for the device, whatever the queue.
	 * The direction becomes the permission of the IOMMU mapping (the
	 * exynos-iommu driver gives a v5+ sysmmu read-only or write-only
	 * pages; Samsung's own IOMMU code mapped everything both ways), and
	 * the decoder reads the frames it has written: they are its reference
	 * pictures. A capture buffer mapped DMA_FROM_DEVICE ends in "[READ]
	 * ACCESS PROTECTION FAULT" at the second frame of a stream.  With the
	 * bitstream mapped DMA_TO_DEVICE an H.264 stream of the size of the
	 * screen ended in "[WRITE] ACCESS PROTECTION FAULT".
	 */
	sgt = dma_buf_map_attachment_unlocked(buf->att, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		dev_err(buf->dev, "cannot map a dma-buf for the device (%ld)\n",
			PTR_ERR(sgt));
		return PTR_ERR(sgt);
	}

	expected = sg_dma_address(sgt->sgl);
	for_each_sg(sgt->sgl, s, sgt->nents, i) {
		if (!sg_dma_len(s) || sg_dma_address(s) != expected)
			break;
		len += sg_dma_len(s);
		expected += sg_dma_len(s);
	}

	if (len < buf->size) {
		dev_err(buf->dev,
			"dma-buf is not contiguous for the device: %lu of %lu bytes\n",
			len, buf->size);
		dma_buf_unmap_attachment_unlocked(buf->att, sgt,
						  DMA_BIDIRECTIONAL);
		return -EFAULT;
	}

	buf->dma_addr = sg_dma_address(sgt->sgl);
	buf->sgt = sgt;

	return 0;
}

static void s5p_mfc_dmabuf_unmap(void *priv)
{
	struct s5p_mfc_dmabuf *buf = priv;

	if (!buf->sgt)
		return;

	dma_buf_unmap_attachment_unlocked(buf->att, buf->sgt,
					  DMA_BIDIRECTIONAL);
	buf->sgt = NULL;
	buf->dma_addr = 0;
}

static void s5p_mfc_dmabuf_detach(void *priv)
{
	struct s5p_mfc_dmabuf *buf = priv;

	if (buf->vmapped)
		dma_buf_vunmap_unlocked(buf->att->dmabuf, &buf->map);
	s5p_mfc_dmabuf_unmap(buf);
	dma_buf_detach(buf->att->dmabuf, buf->att);
	kfree(buf);
}

static void *s5p_mfc_dmabuf_vaddr(struct vb2_buffer *vb, void *priv)
{
	struct s5p_mfc_dmabuf *buf = priv;

	if (!buf->vmapped) {
		if (dma_buf_vmap_unlocked(buf->att->dmabuf, &buf->map))
			return NULL;
		if (buf->map.is_iomem) {
			dma_buf_vunmap_unlocked(buf->att->dmabuf, &buf->map);
			return NULL;
		}
		buf->vmapped = true;
	}

	return buf->map.vaddr;
}

static void *s5p_mfc_dmabuf_cookie(struct vb2_buffer *vb, void *priv)
{
	struct s5p_mfc_dmabuf *buf = priv;

	return &buf->dma_addr;
}

static const struct vb2_mem_ops s5p_mfc_dmabuf_memops = {
	.attach_dmabuf	= s5p_mfc_dmabuf_attach,
	.detach_dmabuf	= s5p_mfc_dmabuf_detach,
	.map_dmabuf	= s5p_mfc_dmabuf_map,
	.unmap_dmabuf	= s5p_mfc_dmabuf_unmap,
	.vaddr		= s5p_mfc_dmabuf_vaddr,
	.cookie		= s5p_mfc_dmabuf_cookie,
};

const struct vb2_mem_ops *s5p_mfc_mem_ops(void)
{
	return &s5p_mfc_dmabuf_memops;
}

void s5p_mfc_mem_sync_vb(struct vb2_buffer *vb, u32 num_planes, bool for_cpu)
{
	struct s5p_mfc_dmabuf *buf;
	unsigned int i;

	if (vb->memory != VB2_MEMORY_DMABUF)
		return;

	for (i = 0; i < num_planes && i < vb->num_planes; i++) {
		buf = vb->planes[i].mem_priv;
		if (!buf || !buf->sgt)
			continue;

		if (for_cpu)
			dma_sync_sgtable_for_cpu(buf->dev, buf->sgt, buf->dir);
		else
			dma_sync_sgtable_for_device(buf->dev, buf->sgt,
						    buf->dir);
	}
}

/*
 * The driver's own buffers.  alloc_ctx is the struct s5p_mfc_dev (what
 * the vb2-ion context used to be).  Returns an ERR_PTR() on failure, as
 * vb2_ion_private_alloc() did.
 */
void *s5p_mfc_mem_alloc_priv(void *alloc_ctx, size_t size)
{
	struct s5p_mfc_dev *dev = alloc_ctx;
	struct s5p_mfc_priv_buf *buf;

	if (!dev || !size)
		return ERR_PTR(-EINVAL);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->mdev = dev;
	buf->size = PAGE_ALIGN(size);
	buf->virt = dma_alloc_coherent(dev->device, buf->size, &buf->dma,
				       GFP_KERNEL);
	if (!buf->virt) {
		kfree(buf);
		return ERR_PTR(-ENOMEM);
	}

	/*
	 * The firmware takes every address relative to its own base and
	 * refuses what lies below it.
	 */
	if (dev->fw_info.ofs && buf->dma < dev->fw_info.ofs)
		dev_err(dev->device,
			"buffer %pad (%zu bytes) lies below the firmware base %#lx\n",
			&buf->dma, buf->size, dev->fw_info.ofs);

	return buf;
}

/*
 * Instance context buffers: from the pool right behind the firmware, where
 * Samsung's kernel has them too (its allocator hands out addresses upwards
 * from the firmware).  Falls back to an ordinary buffer when the pool is
 * used up.
 */
void *s5p_mfc_mem_alloc_pool(struct s5p_mfc_dev *dev, size_t size)
{
	struct s5p_mfc_priv_buf *buf;
	unsigned int nr = DIV_ROUND_UP(size, 1UL << MFC_FW_POOL_SHIFT);
	unsigned long start;

	if (!dev->fw_info.virt || !size)
		return s5p_mfc_mem_alloc_priv(dev, size);

	buf = kzalloc(sizeof(*buf), GFP_KERNEL);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	mutex_lock(&dev->fw_pool_lock);
	start = bitmap_find_next_zero_area(dev->fw_pool, MFC_FW_POOL_CHUNKS,
					   0, nr, 0);
	if (start < MFC_FW_POOL_CHUNKS)
		bitmap_set(dev->fw_pool, start, nr);
	mutex_unlock(&dev->fw_pool_lock);

	if (start >= MFC_FW_POOL_CHUNKS) {
		kfree(buf);
		dev_warn(dev->device,
			 "context pool used up, %zu bytes from elsewhere\n",
			 size);
		return s5p_mfc_mem_alloc_priv(dev, size);
	}

	buf->mdev = dev;
	buf->pooled = true;
	buf->chunk = start;
	buf->nr_chunks = nr;
	buf->size = (size_t)nr << MFC_FW_POOL_SHIFT;
	buf->virt = dev->fw_info.virt + MFC_FW_POOL_OFFSET +
		    (start << MFC_FW_POOL_SHIFT);
	buf->dma = dev->fw_info.ofs + MFC_FW_POOL_OFFSET +
		   (start << MFC_FW_POOL_SHIFT);
	memset(buf->virt, 0, buf->size);

	return buf;
}

void s5p_mfc_mem_free_priv(void *cookie)
{
	struct s5p_mfc_priv_buf *buf = cookie;
	struct s5p_mfc_dev *dev;

	if (IS_ERR_OR_NULL(buf))
		return;

	dev = buf->mdev;
	if (buf->pooled) {
		mutex_lock(&dev->fw_pool_lock);
		bitmap_clear(dev->fw_pool, buf->chunk, buf->nr_chunks);
		mutex_unlock(&dev->fw_pool_lock);
	} else {
		dma_free_coherent(dev->device, buf->size, buf->virt, buf->dma);
	}
	kfree(buf);
}

/*
 * User space shares a small buffer with the driver by handing in its
 * dma-buf fd (dynamic DPB bookkeeping of the decoder, temporal layer and
 * ROI data of the encoder).  Samsung imported it as an ION handle.
 */
int s5p_mfc_mem_get_user_shared_handle(struct s5p_mfc_ctx *ctx,
				       struct mfc_user_shared_handle *handle)
{
	struct iosys_map map;
	int ret;

	handle->dmabuf = dma_buf_get(handle->fd);
	if (IS_ERR(handle->dmabuf)) {
		mfc_err_ctx("Failed to import fd\n");
		ret = PTR_ERR(handle->dmabuf);
		handle->dmabuf = NULL;
		return ret;
	}

	ret = dma_buf_vmap_unlocked(handle->dmabuf, &map);
	if (ret || map.is_iomem) {
		mfc_err_ctx("Failed to get kernel virtual address\n");
		if (!ret)
			dma_buf_vunmap_unlocked(handle->dmabuf, &map);
		dma_buf_put(handle->dmabuf);
		handle->dmabuf = NULL;
		return ret ? ret : -EINVAL;
	}

	handle->virt = map.vaddr;
	handle->size = handle->dmabuf->size;

	return 0;
}

void s5p_mfc_mem_cleanup_user_shared_handle(
				struct mfc_user_shared_handle *handle)
{
	if (handle->dmabuf) {
		if (handle->virt) {
			struct iosys_map map =
				IOSYS_MAP_INIT_VADDR(handle->virt);

			dma_buf_vunmap_unlocked(handle->dmabuf, &map);
		}
		dma_buf_put(handle->dmabuf);
	}

	handle->dmabuf = NULL;
	handle->virt = NULL;
	handle->size = 0;
	handle->fd = -1;
}

/*
 * Allocate the firmware region.
 *
 * The firmware addresses every buffer relative to its own base
 * (RISC_BASE_ADDRESS) and refuses whatever lies below it.  Samsung's
 * kernel hands out I/O virtual addresses upwards from 0x10000000, so there
 * the firmware, the first allocation, is the lowest by construction.  The
 * DMA API of this kernel works downwards from the top.  The sysmmu driver
 * keeps everything below 0x10000000 out of the allocator (reserved
 * region); the firmware is put exactly at 0x10000000 by allocating a
 * naturally aligned 16 MiB block under an address limit that leaves no
 * other place for it.  The block is: firmware (1 MiB), device context,
 * and from 2 MiB on the pool for the context buffers of the instances.
 */
int s5p_mfc_alloc_firmware(struct s5p_mfc_dev *dev)
{
	struct device *device;
	struct s5p_mfc_buf_size_v6 *buf_size;
	size_t firmware_size;
	u64 mask;
	int ret;

	mfc_debug_enter();

	if (!dev) {
		mfc_err("no mfc device to run\n");
		return -EINVAL;
	}

	device = dev->device;
	buf_size = dev->variant->buf_size->buf;
	firmware_size = dev->variant->buf_size->firmware_code;
	dev->fw_region_size = firmware_size + buf_size->dev_ctx;

	if (dev->fw_info.alloc)
		return 0;

	if (dev->fw_region_size > MFC_FW_POOL_OFFSET)
		return -EINVAL;

	mask = device->coherent_dma_mask;
	ret = dma_set_coherent_mask(device,
				    MFC_FW_IOVA_BASE + MFC_FW_REGION_SIZE - 1);
	if (ret) {
		mfc_err_dev("cannot limit the address of the firmware\n");
		return ret;
	}
	dev->fw_info.virt = dma_alloc_coherent(device, MFC_FW_REGION_SIZE,
					       &dev->fw_info.dma, GFP_KERNEL);
	dma_set_coherent_mask(device, mask);

	if (!dev->fw_info.virt) {
		mfc_err_dev("Allocating bitprocessor buffer failed\n");
		return -ENOMEM;
	}

	dev->fw_info.ofs = dev->fw_info.dma;
	dev->fw_info.alloc = dev->fw_info.virt;
	bitmap_zero(dev->fw_pool, MFC_FW_POOL_CHUNKS);

	mfc_info_dev("firmware region: %#lx, %u MiB (context pool from %#lx)\n",
		     dev->fw_info.ofs, (unsigned int)(MFC_FW_REGION_SIZE >> 20),
		     dev->fw_info.ofs + MFC_FW_POOL_OFFSET);

	if (dev->fw_info.ofs != MFC_FW_IOVA_BASE) {
		/*
		 * Without the sysmmu (or with one that does not reserve the
		 * low addresses) later buffers can end up below the base.
		 */
		mfc_err_dev("firmware is at %#lx instead of %#lx\n",
			    dev->fw_info.ofs, MFC_FW_IOVA_BASE);
	}

	if (dev->fw_info.ofs &
	    ((1 << dev->variant->buf_align->mfc_base_align) - 1)) {
		mfc_err_dev("The base memory is not aligned to %dBytes.\n",
			    1 << dev->variant->buf_align->mfc_base_align);
		s5p_mfc_release_firmware(dev);
		return -EIO;
	}

	mfc_debug_leave();

	return 0;
}

/* Load firmware to MFC */
int s5p_mfc_load_firmware(struct s5p_mfc_dev *dev)
{
	const struct firmware *fw_blob;
	size_t firmware_size;
	int err;

	if (!dev) {
		mfc_err("no mfc device to run\n");
		return -EINVAL;
	}

	firmware_size = dev->variant->buf_size->firmware_code;

	/* Firmare has to be present as a separate file or compiled
	 * into kernel. */
	mfc_debug_enter();
	mfc_debug(2, "Requesting fw\n");
	err = request_firmware(&fw_blob, MFC_FW_NAME, dev->v4l2_dev.dev);

	if (err != 0) {
		mfc_err_dev("Firmware %s is not present (%d)\n", MFC_FW_NAME,
			    err);
		return -EINVAL;
	}

	mfc_debug(2, "Ret of request_firmware: %d Size: %zu\n", err, fw_blob->size);

	if (fw_blob->size > firmware_size) {
		mfc_err_dev("MFC firmware is too big to be loaded.\n");
		release_firmware(fw_blob);
		return -ENOMEM;
	}

	if (dev->fw_info.alloc == 0 || dev->fw_info.ofs == 0) {
		mfc_err_dev("MFC firmware is not allocated or was not mapped correctly.\n");
		release_firmware(fw_blob);
		return -EINVAL;
	}
	dev->fw_size = fw_blob->size;
	memcpy(dev->fw_info.virt, fw_blob->data, fw_blob->size);
	mfc_info_dev("firmware %s loaded, %zu bytes\n", MFC_FW_NAME,
		     fw_blob->size);
	release_firmware(fw_blob);
	mfc_debug_leave();
	return 0;
}

/* Release firmware memory */
int s5p_mfc_release_firmware(struct s5p_mfc_dev *dev)
{
	/* Before calling this function one has to make sure
	 * that MFC is no longer processing */
	if (!dev) {
		mfc_err("no mfc device to run\n");
		return -EINVAL;
	}

	if (!dev->fw_info.alloc)
		return -EINVAL;

	dma_free_coherent(dev->device, MFC_FW_REGION_SIZE, dev->fw_info.virt,
			  dev->fw_info.dma);

	dev->fw_info.virt =  0;
	dev->fw_info.ofs = 0;
	dev->fw_info.dma = 0;
	dev->fw_info.alloc = 0;

	return 0;
}

MODULE_IMPORT_NS("DMA_BUF");
