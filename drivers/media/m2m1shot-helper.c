// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/media/m2m1shot-helper.c
 *
 * Copyright (C) 2014 Samsung Electronics Co., Ltd.
 *
 * Contact: Cho KyongHo <pullip.cho@samsung.com>
 */
#include <linux/dma-mapping.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include <media/m2m1shot-helper.h>

/*
 * HERO2: no ION and no Exynos IOVMM on 6.18. A buffer is mapped with the
 * DMA API for the device (dma-iommu through exynos-iommu), and the
 * mapping does the cache maintenance: dma_buf_map_attachment() and
 * dma_map_sgtable() clean the CPU caches for the device, the unmapping
 * invalidates them for the CPU. Samsung's m2m1shot_sync_for_device() and
 * m2m1shot_sync_for_cpu() are gone for that reason.
 */

int m2m1shot_map_dma_buf(struct device *dev,
			struct m2m1shot_buffer_plane_dma *plane,
			enum dma_data_direction dir)
{
	if (plane->dmabuf) {
		plane->sgt = dma_buf_map_attachment_unlocked(plane->attachment,
							     dir);
		if (IS_ERR(plane->sgt)) {
			dev_err(dev, "%s: failed to map attacment of dma_buf\n",
					__func__);
			return PTR_ERR(plane->sgt);
		}
	}

	return 0;
}
EXPORT_SYMBOL_GPL(m2m1shot_map_dma_buf);

void m2m1shot_unmap_dma_buf(struct device *dev,
			struct m2m1shot_buffer_plane_dma *plane,
			enum dma_data_direction dir)
{
	if (plane->dmabuf)
		dma_buf_unmap_attachment_unlocked(plane->attachment,
						  plane->sgt, dir);
}
EXPORT_SYMBOL_GPL(m2m1shot_unmap_dma_buf);

/* The size of the device address range that starts at the first segment */
static size_t m2m1shot_contiguous_size(struct sg_table *sgt)
{
	struct scatterlist *s;
	dma_addr_t expected = sg_dma_address(sgt->sgl);
	size_t size = 0;
	unsigned int i;

	for_each_sgtable_dma_sg(sgt, s, i) {
		if (sg_dma_address(s) != expected)
			break;
		expected += sg_dma_len(s);
		size += sg_dma_len(s);
	}

	return size;
}

static void m2m1shot_unpin_userptr(struct sg_table *sgt,
				   enum dma_data_direction dir)
{
	struct sg_page_iter piter;

	for_each_sgtable_page(sgt, &piter, 0) {
		struct page *page = sg_page_iter_page(&piter);

		unpin_user_pages_dirty_lock(&page, 1, dir != DMA_TO_DEVICE);
	}
	sg_free_table(sgt);
	kfree(sgt);
}

/* Pins the user pages of @start/@size and maps them for @dev */
static struct sg_table *m2m1shot_map_userptr(struct device *dev,
					     unsigned long start, size_t size,
					     enum dma_data_direction dir)
{
	unsigned int offset = offset_in_page(start);
	unsigned long nr_pages = PFN_UP(offset + size);
	unsigned int gup_flags = (dir != DMA_TO_DEVICE) ? FOLL_WRITE : 0;
	struct sg_table *sgt;
	struct page **pages;
	long pinned;
	int ret;

	if (!size || nr_pages > INT_MAX)
		return ERR_PTR(-EINVAL);

	pages = kvmalloc_array(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return ERR_PTR(-ENOMEM);

	pinned = pin_user_pages_fast(start & PAGE_MASK, nr_pages, gup_flags,
				     pages);
	if (pinned != (long)nr_pages) {
		dev_err(dev, "%s: failed to pin user buffer @ %#lx/%#zx (%ld)\n",
			__func__, start, size, pinned);
		ret = (pinned < 0) ? pinned : -EFAULT;
		goto err_unpin;
	}

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt) {
		ret = -ENOMEM;
		goto err_unpin;
	}

	ret = sg_alloc_table_from_pages(sgt, pages, nr_pages, offset, size,
					GFP_KERNEL);
	if (ret)
		goto err_sgt;

	kvfree(pages);

	ret = dma_map_sgtable(dev, sgt, dir, 0);
	if (ret) {
		m2m1shot_unpin_userptr(sgt, dir);
		return ERR_PTR(ret);
	}

	return sgt;
err_sgt:
	kfree(sgt);
err_unpin:
	if (pinned > 0)
		unpin_user_pages(pages, pinned);
	kvfree(pages);
	return ERR_PTR(ret);
}

int m2m1shot_dma_addr_map(struct device *dev,
			struct m2m1shot_buffer_dma *buf,
			int plane_idx, enum dma_data_direction dir)
{
	struct m2m1shot_buffer_plane_dma *plane = &buf->plane[plane_idx];

	if (!plane->dmabuf) {
		plane->sgt = m2m1shot_map_userptr(dev,
				buf->buffer->plane[plane_idx].userptr,
				plane->bytes_used, dir);
		if (IS_ERR(plane->sgt))
			return PTR_ERR(plane->sgt);
	}

	/* the device has no scatter-gather: one address range per plane */
	if (m2m1shot_contiguous_size(plane->sgt) < plane->bytes_used) {
		dev_err(dev, "%s: plane %d is not contiguous for the device\n",
			__func__, plane_idx);
		if (!plane->dmabuf) {
			dma_unmap_sgtable(dev, plane->sgt, dir, 0);
			m2m1shot_unpin_userptr(plane->sgt, dir);
		}
		return -EINVAL;
	}

	plane->dma_addr = sg_dma_address(plane->sgt->sgl);

	return 0;
}
EXPORT_SYMBOL_GPL(m2m1shot_dma_addr_map);

void m2m1shot_dma_addr_unmap(struct device *dev,
			struct m2m1shot_buffer_dma *buf, int plane_idx,
			enum dma_data_direction dir)
{
	struct m2m1shot_buffer_plane_dma *plane = &buf->plane[plane_idx];

	if (!plane->dmabuf) {
		dma_unmap_sgtable(dev, plane->sgt, dir, 0);
		m2m1shot_unpin_userptr(plane->sgt, dir);
	}

	plane->dma_addr = 0;
}
EXPORT_SYMBOL_GPL(m2m1shot_dma_addr_unmap);

MODULE_IMPORT_NS("DMA_BUF");
MODULE_AUTHOR("Cho KyongHo <pullip.cho@samsung.com>");
MODULE_DESCRIPTION("DMA mapping helpers of the m2m1shot API");
MODULE_LICENSE("GPL");
