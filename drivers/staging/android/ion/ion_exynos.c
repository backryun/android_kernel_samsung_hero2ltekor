// SPDX-License-Identifier: GPL-2.0
/*
 * ION on Exynos 8890 (SM-G935K): the contiguous heaps of the device tree
 * and the helpers Samsung's drivers expect from ION.
 *
 * Device tree: one node, one child per heap.
 *
 *	ion {
 *		compatible = "hero2,exynos8890-ion";
 *
 *		vstream {
 *			memory-region = <&ion_vstream>;
 *			ion-heap-id = <3>;
 *			ion-heap-name = "vstream_heap";
 *		};
 *	};
 *
 * memory-region points to a "shared-dma-pool" node with "reusable" under
 * /reserved-memory, i.e. a CMA area.  ion-heap-id is the bit of the heap
 * mask (1 to 8; 0 is the system heap), ion-heap-name what ION_IOC_HEAP_QUERY
 * reports.  Ids are the ones of Samsung's 3.18 device tree, names the ones
 * libion_exynos looks for.
 */

#include <linux/cma.h>
#include <linux/dma-buf.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/exynos_ion.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/smp.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

static struct cma *exynos_ion_cma[ION_NUM_MAX_HEAPS];

int ion_exynos_contig_heap_info(int heap_id, phys_addr_t *phys, size_t *size)
{
	struct cma *cma;

	if (heap_id < 0 || heap_id >= ION_NUM_MAX_HEAPS)
		return -EINVAL;

	cma = READ_ONCE(exynos_ion_cma[heap_id]);
	if (!cma)
		return -ENODEV;

	if (phys)
		*phys = cma_get_base(cma);
	if (size)
		*size = cma_get_size(cma);

	return 0;
}
EXPORT_SYMBOL_GPL(ion_exynos_contig_heap_info);

int ion_cached_needsync_dmabuf(struct dma_buf *dmabuf)
{
	struct ion_buffer *buffer = ion_buffer_from_dmabuf(dmabuf);

	if (!buffer)
		return -EINVAL;

	return !!(buffer->flags & ION_FLAG_CACHED);
}
EXPORT_SYMBOL_GPL(ion_cached_needsync_dmabuf);

int exynos_ion_dmabuf_phys(struct dma_buf *dmabuf, phys_addr_t *phys,
			   size_t *len)
{
	struct ion_buffer *buffer = ion_buffer_from_dmabuf(dmabuf);

	if (!buffer || buffer->sg_table->orig_nents != 1)
		return -EINVAL;

	if (phys)
		*phys = sg_phys(buffer->sg_table->sgl);
	if (len)
		*len = buffer->size;

	return 0;
}
EXPORT_SYMBOL_GPL(exynos_ion_dmabuf_phys);

static void exynos_ion_sync_phys(phys_addr_t phys, size_t len,
				 enum dma_data_direction dir, bool for_device)
{
	if (for_device)
		arch_sync_dma_for_device(phys, len, dir);
	else
		arch_sync_dma_for_cpu(phys, len, dir);
}

static void exynos_ion_sync_sgt(struct sg_table *sgt, size_t size,
				enum dma_data_direction dir, bool for_device)
{
	struct scatterlist *sg;
	int i;

	for_each_sgtable_sg(sgt, sg, i) {
		size_t len = min_t(size_t, size, sg->length);

		if (!len)
			break;
		exynos_ion_sync_phys(sg_phys(sg), len, dir, for_device);
		size -= len;
	}
}

static void exynos_ion_sync_dmabuf(struct dma_buf *dmabuf, size_t size,
				   enum dma_data_direction dir,
				   bool for_device)
{
	struct ion_buffer *buffer = ion_buffer_from_dmabuf(dmabuf);

	if (!buffer || !(buffer->flags & ION_FLAG_CACHED))
		return;

	mutex_lock(&buffer->lock);
	exynos_ion_sync_sgt(buffer->sg_table, min(size, buffer->size), dir,
			    for_device);
	mutex_unlock(&buffer->lock);
}

static void exynos_ion_sync_vaddr(void *vaddr, size_t size,
				  enum dma_data_direction dir, bool for_device)
{
	if (!is_vmalloc_addr(vaddr)) {
		exynos_ion_sync_phys(virt_to_phys(vaddr), size, dir,
				     for_device);
		return;
	}

	while (size) {
		size_t len = min_t(size_t, size,
				   PAGE_SIZE - offset_in_page(vaddr));
		struct page *page = vmalloc_to_page(vaddr);

		if (!page)
			return;
		exynos_ion_sync_phys(page_to_phys(page) + offset_in_page(vaddr),
				     len, dir, for_device);
		vaddr += len;
		size -= len;
	}
}

void exynos_ion_sync_dmabuf_for_device(struct device *dev,
				       struct dma_buf *dmabuf, size_t size,
				       enum dma_data_direction dir)
{
	exynos_ion_sync_dmabuf(dmabuf, size, dir, true);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_dmabuf_for_device);

void exynos_ion_sync_dmabuf_for_cpu(struct device *dev,
				    struct dma_buf *dmabuf, size_t size,
				    enum dma_data_direction dir)
{
	exynos_ion_sync_dmabuf(dmabuf, size, dir, false);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_dmabuf_for_cpu);

void exynos_ion_sync_sg_for_device(struct device *dev, size_t size,
				   struct sg_table *sgt,
				   enum dma_data_direction dir)
{
	exynos_ion_sync_sgt(sgt, size, dir, true);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_sg_for_device);

void exynos_ion_sync_sg_for_cpu(struct device *dev, size_t size,
				struct sg_table *sgt,
				enum dma_data_direction dir)
{
	exynos_ion_sync_sgt(sgt, size, dir, false);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_sg_for_cpu);

void exynos_ion_sync_vaddr_for_device(struct device *dev, void *vaddr,
				      size_t size, off_t offset,
				      enum dma_data_direction dir)
{
	exynos_ion_sync_vaddr(vaddr + offset, size, dir, true);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_vaddr_for_device);

void exynos_ion_sync_vaddr_for_cpu(struct device *dev, void *vaddr,
				   size_t size, off_t offset,
				   enum dma_data_direction dir)
{
	exynos_ion_sync_vaddr(vaddr + offset, size, dir, false);
}
EXPORT_SYMBOL_GPL(exynos_ion_sync_vaddr_for_cpu);

static int exynos_ion_add_heap(struct device *dev, struct device_node *np)
{
	struct device_node *mem;
	struct reserved_mem *rmem;
	struct cma *cma;
	const char *name;
	phys_addr_t base;
	u32 id;
	int ret;

	if (of_property_read_u32(np, "ion-heap-id", &id) ||
	    of_property_read_string(np, "ion-heap-name", &name)) {
		dev_err(dev, "%pOFn: ion-heap-id or ion-heap-name missing\n", np);
		return -EINVAL;
	}

	if (!id || id >= ION_NUM_MAX_HEAPS || strlen(name) >= MAX_HEAP_NAME) {
		dev_err(dev, "%pOFn: bad heap id %u or name\n", np, id);
		return -EINVAL;
	}

	mem = of_parse_phandle(np, "memory-region", 0);
	if (!mem) {
		dev_err(dev, "%pOFn: no memory-region\n", np);
		return -EINVAL;
	}

	/* Only then is the private pointer of the region its CMA area. */
	if (!of_device_is_compatible(mem, "shared-dma-pool") ||
	    !of_property_read_bool(mem, "reusable")) {
		dev_err(dev, "%pOFn: %pOF is not a reusable shared-dma-pool\n",
			np, mem);
		of_node_put(mem);
		return -EINVAL;
	}

	rmem = of_reserved_mem_lookup(mem);
	of_node_put(mem);
	if (!rmem || !rmem->priv) {
		dev_err(dev, "%pOFn: the memory region was not set up as CMA\n",
			np);
		return -ENODEV;
	}
	cma = rmem->priv;

	ret = ion_cma_heap_add(cma, name, id);
	if (ret) {
		dev_err(dev, "%pOFn: adding heap %s (id %u) failed: %d\n", np,
			name, id, ret);
		return ret;
	}

	WRITE_ONCE(exynos_ion_cma[id], cma);

	base = cma_get_base(cma);
	dev_info(dev, "heap %s: id %u, CMA at %pa, %lu MiB\n", name, id, &base,
		 cma_get_size(cma) / SZ_1M);

	return 0;
}

#ifdef CONFIG_ION_EXYNOS_SELFTEST
struct exynos_ion_selftest_write {
	u8 *p;
	u8 value;
	size_t size;
};

static void exynos_ion_selftest_dirty_fn(void *arg)
{
	const struct exynos_ion_selftest_write *w = arg;
	size_t i;

	for (i = 0; i < w->size; i += SMP_CACHE_BYTES)
		WRITE_ONCE(w->p[i], w->value);
}

/*
 * Leave dirty lines in the caches of @cpu: one byte per line.  Whole lines in
 * a row, as memset() writes them, may go to memory past the caches.
 */
static void exynos_ion_selftest_dirty(unsigned int cpu, u8 *p, u8 value,
				      size_t size)
{
	struct exynos_ion_selftest_write w = {
		.p = p, .value = value, .size = size,
	};

	smp_call_function_single(cpu, exynos_ion_selftest_dirty_fn, &w, 1);
}

static size_t exynos_ion_selftest_lost(const u8 *p, u8 value, size_t size)
{
	size_t i, lost = 0;

	for (i = 0; i < size; i += SMP_CACHE_BYTES)
		lost += READ_ONCE(p[i]) != value;

	return lost;
}

struct exynos_ion_selftest {
	struct device *dev;
	unsigned int id;
	unsigned int flags;
	unsigned int writer;	/* the CPU that fills the buffer again */
};

/*
 * What a driver does with an ION buffer, once per heap at boot: allocate
 * from kernel context, map it into the kernel, attach and map it for a
 * device, hand it back and forth, release.
 */
static long exynos_ion_selftest_heap(void *arg)
{
	const struct exynos_ion_selftest *t = arg;
	const size_t size = SZ_1M + PAGE_SIZE;
	const unsigned int id = t->id, flags = t->flags;
	struct device *dev = t->dev;
	struct dma_buf_attachment *attach;
	struct iosys_map map;
	struct scatterlist *sg;
	struct sg_table *sgt;
	struct dma_buf *dmabuf;
	phys_addr_t phys = 0;
	size_t mapped = 0, len = 0, lost;
	int i;
	long ret;

	dmabuf = ion_alloc(size, BIT(id), flags);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	ret = -EINVAL;
	if (dmabuf->size != size || !ion_buffer_from_dmabuf(dmabuf) ||
	    ion_cached_needsync_dmabuf(dmabuf) != !!(flags & ION_FLAG_CACHED))
		goto put;

	ret = dma_buf_vmap_unlocked(dmabuf, &map);
	if (ret)
		goto put;

	ret = -EIO;
	if (memchr_inv(map.vaddr, 0, size))
		goto vunmap;
	memset(map.vaddr, 0x5a, size);

	attach = dma_buf_attach(dmabuf, dev);
	if (IS_ERR(attach)) {
		ret = PTR_ERR(attach);
		goto vunmap;
	}

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}

	for_each_sgtable_dma_sg(sgt, sg, i)
		mapped += sg_dma_len(sg);

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	if (!ret) {
		memset(map.vaddr, 0xa5, size);
		ret = dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	}

	exynos_ion_sync_dmabuf_for_device(dev, dmabuf, size, DMA_TO_DEVICE);
	exynos_ion_sync_dmabuf_for_cpu(dev, dmabuf, size, DMA_FROM_DEVICE);
	exynos_ion_sync_vaddr_for_device(dev, map.vaddr, PAGE_SIZE, PAGE_SIZE,
					 DMA_TO_DEVICE);

	if (!ret && (mapped != size || memchr_inv(map.vaddr, 0xa5, size)))
		ret = -EIO;

	/* a CMA heap must hand out one piece inside its region */
	if (!ret && id) {
		phys_addr_t base;
		size_t region;

		ret = exynos_ion_dmabuf_phys(dmabuf, &phys, &len);
		if (!ret)
			ret = ion_exynos_contig_heap_info(id, &base, &region);
		if (!ret && (len != size || phys < base ||
			     phys + len > base + region))
			ret = -ERANGE;
	}

	/*
	 * videobuf2 undoes a mapping long after the device is done, when the
	 * CPU may have written into the buffer again.  That must survive.
	 */
	exynos_ion_selftest_dirty(t->writer, map.vaddr, 0xc3, size);
	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
	lost = exynos_ion_selftest_lost(map.vaddr, 0xc3, size);
	if (!ret && lost) {
		dev_err(dev, "selftest: %zu of %zu lines lost by the unmapping\n",
			lost, size / SMP_CACHE_BYTES);
		ret = -ENODATA;
	}

	/*
	 * That the check can fail: the same with a bare invalidation.  If this
	 * loses nothing, the check has proved nothing.
	 */
	if (flags & ION_FLAG_CACHED) {
		exynos_ion_selftest_dirty(t->writer, map.vaddr, 0x3c, size);
		exynos_ion_sync_dmabuf_for_cpu(dev, dmabuf, size,
					       DMA_FROM_DEVICE);
		dev_info(dev, "selftest: a bare invalidation on CPU%u loses %zu of %zu lines of CPU%u\n",
			 raw_smp_processor_id(),
			 exynos_ion_selftest_lost(map.vaddr, 0x3c, size),
			 size / SMP_CACHE_BYTES, t->writer);
	}
detach:
	dma_buf_detach(dmabuf, attach);
vunmap:
	dma_buf_vunmap_unlocked(dmabuf, &map);
put:
	dma_buf_put(dmabuf);

	return ret;
}

static void exynos_ion_selftest(struct device *dev)
{
	struct ion_heap_data heaps[ION_NUM_MAX_HEAPS];
	const unsigned int last = num_online_cpus() - 1;
	size_t i, n;

	/* the mapping below is for a test, any address will do */
	if (dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64)))
		return;

	n = ion_query_heaps_kernel(heaps, ARRAY_SIZE(heaps));
	for (i = 0; i < n; i++) {
		unsigned int id = heaps[i].heap_id;
		struct exynos_ion_selftest t = { .dev = dev, .id = id };
		long uncached, little, big;

		uncached = exynos_ion_selftest_heap(&t);
		/*
		 * One kind of core writes, the other one undoes the mapping.
		 * DC IVAC of a Cortex-A53 throws away the dirty lines of a
		 * Mongoose core, no other pair loses anything.
		 */
		t.flags = ION_FLAG_CACHED;
		t.writer = last;
		little = work_on_cpu(0, exynos_ion_selftest_heap, &t);
		t.writer = 0;
		big = work_on_cpu(last, exynos_ion_selftest_heap, &t);

		if (uncached || little || big)
			dev_err(dev, "selftest: heap %s (id %u) FAIL: uncached %ld, cached %ld and %ld\n",
				heaps[i].name, id, uncached, little, big);
		else
			dev_info(dev, "selftest: heap %s (id %u) PASS\n",
				 heaps[i].name, id);
	}
}

static struct device *exynos_ion_selftest_dev;

/* late: the system heap registers after this driver has probed */
static int exynos_ion_selftest_init(void)
{
	if (exynos_ion_selftest_dev)
		exynos_ion_selftest(exynos_ion_selftest_dev);

	return 0;
}
late_initcall(exynos_ion_selftest_init);
#endif

static int exynos_ion_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int heaps = 0;

	/* A heap that cannot be set up does not take the others with it. */
	for_each_available_child_of_node_scoped(dev->of_node, np)
		if (!exynos_ion_add_heap(dev, np))
			heaps++;

	dev_info(dev, "%d contiguous heaps\n", heaps);

#ifdef CONFIG_ION_EXYNOS_SELFTEST
	exynos_ion_selftest_dev = dev;
#endif

	return 0;
}

static const struct of_device_id exynos_ion_of_match[] = {
	{ .compatible = "hero2,exynos8890-ion" },
	{ }
};

static struct platform_driver exynos_ion_driver = {
	.probe = exynos_ion_probe,
	.driver = {
		.name = "exynos-ion",
		.of_match_table = exynos_ion_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(exynos_ion_driver);
