/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Core file for Samsung EXYNOS DECON driver
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * 6.18 port for the Galaxy S7 edge (hero2ltekor), DECON_F only.
 *
 * What is kept from Samsung's decon_core.c: the probe sequence including
 * the take-over of a display the boot loader left running
 * (decon_reg_init() returning -EBUSY), enable/disable, the window
 * configuration ioctl with its worker thread and the order of register
 * accesses in it.
 *
 * What is different:
 *  - no media controller: DSIM and the VPP channels are called directly;
 *  - buffers are plain dma-bufs, attached to and mapped for the DECON
 *    device with the DMA API.  Behind the sysmmus of DISP0 (see "IOMMU"
 *    below) the address handed to the channel is the I/O virtual address
 *    of the mapping and a buffer may be in any number of pieces; without
 *    them it is the physical address and the buffer has to be contiguous;
 *  - fences are dma_fences in sync_files (the sw_sync timeline of 3.18
 *    does not exist any more), with the timeline arithmetic of the stock
 *    driver;
 *  - fb0 has real memory (two pages high, from a contiguous ION heap, so
 *    that it also works without the sysmmus) and,
 *    as long as nobody uses S3CFB_WIN_CONFIG, is refreshed on every TE
 *    pulse, so the frame buffer console and plain fbdev clients work.
 *
 * The always-on display (stock: doze/ALPM) is in decon_aod.c.
 *
 * Not ported (see also decon.h): LPD/hibernation, window (partial) update,
 * DSU, TUI, content protection, write-back, BTS, ESD detection and recovery,
 * the event log.
*/

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/clk.h>
#include <linux/fb.h>
#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/debugfs.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/sync_file.h>
#include <linux/file.h>
#include <linux/iosys-map.h>
#include <linux/exynos_ion.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>
#include <linux/iommu.h>
#include <linux/pm_runtime.h>
#include <linux/ratelimit.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/compat.h>
#include <linux/pm_wakeup.h>
#include <linux/aperture.h>

#include "decon.h"
#include "dsim.h"
#include "decon_helper.h"
#include "./vpp/vpp.h"

int decon_log_level = 6;
module_param(decon_log_level, int, 0644);

struct decon_device *decon_f_drvdata;

/* ---------- DUMP ----------- */

static void decon_vpp_dump(struct decon_device *decon)
{
	int i;

	for (i = 0; i < MAX_VPP_SUBDEV; i++)
		if (decon->vpp_used[i] && decon->vpp[i])
			vpp_dump(decon->vpp[i]);
}

void decon_dump(struct decon_device *decon)
{
	static int dumps;

	/* a broken setup would repeat this on every frame */
	if (dumps >= 3)
		return;
	dumps++;

	decon_info("\n=== DECON%d SFR DUMP ===\n", decon->id);
	print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
			decon->regs, 0x2AC, false);

	if (decon->lcd_info->mic_enabled) {
		decon_info("\n=== DECON%d MIC SFR DUMP ===\n", decon->id);
		print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
				decon->regs + 0x1000, 0x20, false);
	} else if (decon->lcd_info->dsc_enabled) {
		decon_info("\n=== DECON%d DSC0 SFR DUMP ===\n", decon->id);
		print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
				decon->regs + 0x2000, 0xA0, false);
		decon_info("\n=== DECON%d DSC1 SFR DUMP ===\n", decon->id);
		print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
				decon->regs + 0x3000, 0xA0, false);
	}

	decon_info("\n=== DECON%d SHADOW SFR DUMP ===\n", decon->id);
	print_hex_dump(KERN_ERR, "", DUMP_PREFIX_ADDRESS, 32, 4,
			decon->regs + SHADOW_OFFSET, 0x2AC, false);

	dsim_dump(decon->dsim);
	decon_vpp_dump(decon);
}

/* ---------- CHECK FUNCTIONS ----------- */
static void decon_win_conig_to_regs_param
	(int transp_length, struct decon_win_config *win_config,
	 struct decon_window_regs *win_regs, enum decon_idma_type idma_type)
{
	u8 alpha0, alpha1;

	if ((win_config->plane_alpha > 0) && (win_config->plane_alpha < 0xFF)) {
		alpha0 = win_config->plane_alpha;
		alpha1 = 0;
		if (!transp_length && (win_config->blending == DECON_BLENDING_PREMULT))
			win_config->blending = DECON_BLENDING_COVERAGE;
	} else {
		alpha0 = 0xFF;
		alpha1 = 0xff;
	}

	win_regs->wincon = wincon(transp_length, alpha0, alpha1,
			win_config->plane_alpha, win_config->blending);
	win_regs->start_pos = win_start_pos(win_config->dst.x, win_config->dst.y);
	win_regs->end_pos = win_end_pos(win_config->dst.x, win_config->dst.y,
			win_config->dst.w, win_config->dst.h);
	win_regs->pixel_count = (win_config->dst.w * win_config->dst.h);
	win_regs->whole_w = win_config->dst.f_w;
	win_regs->whole_h = win_config->dst.f_h;
	win_regs->offset_x = win_config->dst.x;
	win_regs->offset_y = win_config->dst.y;
	win_regs->type = idma_type;
	decon_dbg("DMATYPE_%d@ SRC:(%d,%d) %dx%d  DST:(%d,%d) %dx%d\n",
			idma_type,
			win_config->src.x, win_config->src.y,
			win_config->src.f_w, win_config->src.f_h,
			win_config->dst.x, win_config->dst.y,
			win_config->dst.w, win_config->dst.h);
}

u32 wincon(u32 transp_len, u32 a0, u32 a1,
	int plane_alpha, enum decon_blending blending)
{
	u32 data = 0;
	int is_plane_alpha = (plane_alpha < 255 && plane_alpha > 0) ? 1 : 0;

	if (transp_len == 1 && blending == DECON_BLENDING_PREMULT)
		blending = DECON_BLENDING_COVERAGE;

	if (is_plane_alpha) {
		if (transp_len) {
			if (blending != DECON_BLENDING_NONE)
				data |= WIN_CONTROL_ALPHA_MUL_F;
		} else {
			if (blending == DECON_BLENDING_PREMULT)
				blending = DECON_BLENDING_COVERAGE;
		}
	}

	if (transp_len > 1)
		data |= WIN_CONTROL_ALPHA_SEL_F(W_ALPHA_SEL_F_BYAEN);

	switch (blending) {
	case DECON_BLENDING_NONE:
		data |= WIN_CONTROL_FUNC_F(PD_FUNC_COPY);
		break;

	case DECON_BLENDING_PREMULT:
		if (!is_plane_alpha) {
			data |= WIN_CONTROL_FUNC_F(PD_FUNC_SOURCE_OVER);
		} else {
			/* need to check the eq: it is SPEC-OUT */
			data |= WIN_CONTROL_FUNC_F(PD_FUNC_LEGACY2);
		}
		break;

	case DECON_BLENDING_COVERAGE:
	default:
		data |= WIN_CONTROL_FUNC_F(PD_FUNC_LEGACY);
		break;
	}

	data |= WIN_CONTROL_ALPHA0_F(a0) | WIN_CONTROL_ALPHA1_F(a1);

	return data;
}

static u32 decon_transp_length(int format)
{
	switch (format) {
	case DECON_PIXEL_FORMAT_RGBA_8888:
	case DECON_PIXEL_FORMAT_BGRA_8888:
		return 8;

	case DECON_PIXEL_FORMAT_RGBA_5551:
		return 1;

	case DECON_PIXEL_FORMAT_RGBX_8888:
	case DECON_PIXEL_FORMAT_RGB_565:
	case DECON_PIXEL_FORMAT_BGRX_8888:
		return 0;

	default:
		return 0;
	}
}

bool decon_validate_x_alignment(struct decon_device *decon, int x, u32 w,
		u32 bits_per_pixel)
{
	uint8_t pixel_alignment = 32 / bits_per_pixel;

	if (x % pixel_alignment) {
		decon_err("left X coordinate not properly aligned to %u-pixel boundary (bpp = %u, x = %u)\n",
				pixel_alignment, bits_per_pixel, x);
		return 0;
	}
	if ((x + w) % pixel_alignment) {
		decon_err("right X coordinate not properly aligned to %u-pixel boundary (bpp = %u, x = %u, w = %u)\n",
				pixel_alignment, bits_per_pixel, x, w);
		return 0;
	}

	return 1;
}

/* ---------- RELEASE FENCES ----------- */

/*
 * The stock driver hands out sw_sync points: every S3CFB_WIN_CONFIG gets a
 * point at ++timeline_max, the timeline advances by one each time the
 * worker has finished a configuration.  So the fence returned for frame N
 * signals when frame N+1 is on the glass, i.e. when the buffers of frame N
 * are free again.  Same arithmetic here, with dma_fences.
 */
struct decon_fence {
	struct dma_fence	base;
	struct list_head	list;
	unsigned int		value;
};

static const char *decon_fence_get_driver_name(struct dma_fence *fence)
{
	return "decon";
}

static const char *decon_fence_get_timeline_name(struct dma_fence *fence)
{
	return "decon0";
}

static const struct dma_fence_ops decon_fence_ops = {
	.get_driver_name	= decon_fence_get_driver_name,
	.get_timeline_name	= decon_fence_get_timeline_name,
};

/* the returned reference belongs to the pending list */
static struct dma_fence *decon_create_release_fence(struct decon_device *decon)
{
	struct decon_fence *f;
	unsigned long flags;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f) {
		/* the timeline moves on all the same */
		spin_lock_irqsave(&decon->fence_lock, flags);
		decon->timeline_max++;
		spin_unlock_irqrestore(&decon->fence_lock, flags);
		return NULL;
	}

	spin_lock_irqsave(&decon->fence_lock, flags);
	f->value = ++decon->timeline_max;
	dma_fence_init(&f->base, &decon_fence_ops, &decon->fence_lock,
		       decon->fence_context, f->value);
	list_add_tail(&f->list, &decon->fence_list);
	spin_unlock_irqrestore(&decon->fence_lock, flags);

	return &f->base;
}

static void decon_timeline_inc(struct decon_device *decon)
{
	struct decon_fence *f, *next;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&decon->fence_lock, flags);
	decon->timeline_value++;
	list_for_each_entry_safe(f, next, &decon->fence_list, list) {
		if ((int)(decon->timeline_value - f->value) < 0)
			continue;
		dma_fence_signal_locked(&f->base);
		list_move_tail(&f->list, &done);
	}
	spin_unlock_irqrestore(&decon->fence_lock, flags);

	list_for_each_entry_safe(f, next, &done, list) {
		list_del(&f->list);
		dma_fence_put(&f->base);
	}
}

/*
 * The composer's buffers are all off the screen (fb0 took over): every
 * fence handed out so far signals.  The maximum moves by one, as if one
 * more configuration had been applied, to keep "value == max - 1 when
 * idle" for the frames that follow.
 */
static void decon_timeline_flush(struct decon_device *decon)
{
	struct decon_fence *f, *next;
	unsigned long flags;
	LIST_HEAD(done);

	spin_lock_irqsave(&decon->fence_lock, flags);
	if (!list_empty(&decon->fence_list)) {
		decon->timeline_max++;
		decon->timeline_value = decon->timeline_max - 1;
		list_for_each_entry_safe(f, next, &decon->fence_list, list) {
			dma_fence_signal_locked(&f->base);
			list_move_tail(&f->list, &done);
		}
	}
	spin_unlock_irqrestore(&decon->fence_lock, flags);

	list_for_each_entry_safe(f, next, &done, list) {
		list_del(&f->list);
		dma_fence_put(&f->base);
	}
}

/* fd for user space, or -1 */
static int decon_install_release_fence(struct decon_device *decon, int fd)
{
	struct dma_fence *fence;
	struct sync_file *sync_file;

	fence = decon_create_release_fence(decon);
	if (!fence)
		return -ENOMEM;

	sync_file = sync_file_create(fence);
	if (!sync_file)
		return -ENOMEM;	/* the fence still signals and is freed */

	fd_install(fd, sync_file->file);

	return 0;
}

/* ---------- BUFFERS ----------- */

static void decon_free_dma_buf(struct decon_device *decon,
		struct decon_dma_buf_data *dma)
{
	if (!dma->dma_buf)
		return;

	if (dma->fence)
		dma_fence_put(dma->fence);

	dma_buf_unmap_attachment_unlocked(dma->attachment, dma->sg_table,
			DMA_TO_DEVICE);

	dma_buf_detach(dma->dma_buf, dma->attachment);
	dma_buf_put(dma->dma_buf);
	memset(dma, 0, sizeof(struct decon_dma_buf_data));
}

/*
 * Stock: dma_buf_attach + map + ion_iovmm_map() into the channel's address
 * space, unmapped again when the next frame has been latched
 * (decon_update_regs() -> decon_free_dma_buf()).  Here the same life time
 * with the standard calls only: with the sysmmus in use the DMA API maps
 * the attachment through the IOMMU (iommu-dma puts all pieces of the buffer
 * into one I/O virtual range) and that address goes to the channel.
 * Without them the channel gets the physical address, and then the buffer
 * has to be one piece below 4 GiB.
 *
 * Takes over the caller's reference to @buf on success.
 */
static size_t decon_map_dma_buf(struct decon_device *decon,
		struct device *dev, struct decon_dma_buf_data *dma,
		struct dma_buf *buf)
{
	struct scatterlist *sg;
	phys_addr_t phys = 0;
	dma_addr_t next;
	size_t len = 0;
	int i;

	dma->fence = NULL;
	dma->attachment = dma_buf_attach(buf, dev);
	if (IS_ERR(dma->attachment)) {
		decon_err("dma_buf_attach() failed: %ld\n",
				PTR_ERR(dma->attachment));
		goto err_buf_map_attach;
	}

	dma->sg_table = dma_buf_map_attachment_unlocked(dma->attachment,
			DMA_TO_DEVICE);
	if (IS_ERR(dma->sg_table)) {
		decon_err("dma_buf_map_attachment() failed: %ld\n",
				PTR_ERR(dma->sg_table));
		goto err_buf_map_attachment;
	}

	sg = dma->sg_table->sgl;
	/* the channels' address registers are 32 bits wide */
	if (decon->iommu_on) {
		/*
		 * One I/O virtual range, whatever the number of segments
		 * the DMA API reports it in (their size is limited by the
		 * device's maximum segment size).
		 */
		next = sg_dma_address(sg);
		for_each_sgtable_dma_sg(dma->sg_table, sg, i) {
			if (sg_dma_address(sg) != next)
				break;
			next += sg_dma_len(sg);
			len += sg_dma_len(sg);
		}
		sg = dma->sg_table->sgl;
		if (i != dma->sg_table->nents || len < buf->size ||
		    upper_32_bits(sg_dma_address(sg) + buf->size - 1)) {
			pr_err_ratelimited("decon: the IOMMU mapping of a %zu byte buffer is not one 32 bit range (%u segments, %zu bytes in one piece)\n",
					buf->size, dma->sg_table->nents, len);
			goto err_contig;
		}
		dma->dma_addr = sg_dma_address(sg);
	} else {
		/*
		 * No translation: the buffer has to be one piece, and ION
		 * tells where a contiguous buffer really is (the pages of
		 * an importer's sg_table are not to be looked at; the dma
		 * address is no help if an IOMMU is attached but not used).
		 */
		if (exynos_ion_dmabuf_phys(buf, &phys, &len) ||
		    len < buf->size || upper_32_bits(phys + buf->size - 1) ||
		    (!device_iommu_mapped(dev) &&
		     (dma->sg_table->nents != 1 ||
		      phys != sg_dma_address(sg)))) {
			pr_err_ratelimited("decon: buffer is not contiguous for %s (%u segments) and the sysmmu is not in use\n",
					dev_name(dev), dma->sg_table->nents);
			goto err_contig;
		}
		dma->dma_addr = phys;
	}

	dma->dma_buf = buf;

	return buf->size;

err_contig:
	dma_buf_unmap_attachment_unlocked(dma->attachment, dma->sg_table,
			DMA_TO_DEVICE);
err_buf_map_attachment:
	dma_buf_detach(buf, dma->attachment);
err_buf_map_attach:
	memset(dma, 0, sizeof(*dma));
	return 0;
}

/* ---------- IOMMU ----------- */

/*
 * The channels of DISP0 (G0 and VG0, G1 and VG1) read through one sysmmu
 * per pair.  Both sysmmus belong to the DECON device ("iommus" in the
 * device tree) and share one page table: the default DMA domain the IOMMU
 * core gives the device.  Every buffer is mapped for the DECON device;
 * the channel devices do no DMA mapping.
 *
 * Taking the display over from the boot loader
 *
 * DECON is running when this driver probes: window 0 reads the boot
 * loader's frame buffer, by its physical address, through one of the
 * sysmmus, which do not translate yet.  From the moment translation is on
 * every address a channel uses is looked up in the page table.  So:
 *
 *  1. The boot loader's buffer is a reserved-memory node with
 *     "iommu-addresses" for this device.  The IOMMU core maps it 1:1 into
 *     the domain when it creates the domain, before the device is
 *     attached: I/O virtual address == physical address.
 *  2. Attaching (before this driver probes) only records the page table:
 *     the sysmmus are runtime suspended and the sysmmu driver touches the
 *     hardware in its runtime resume, which follows this device's.
 *  3. decon_iommu_check(), reads only: translation will be used if the
 *     device has a DMA domain and every address a channel may be reading
 *     (channels of enabled windows, busy channels) is mapped 1:1 in it.
 *     Otherwise the sysmmus are never switched on and everything works as
 *     without them: physical addresses, contiguous buffers.
 *  4. fb0's memory is mapped (I/O virtual address); nothing uses it yet.
 *  5. decon_iommu_start(): runtime resume of this device, which resumes
 *     the two sysmmus (block, configuration, page table base, TLB
 *     invalidation, enable).  DECON goes on reading the same addresses,
 *     now through the 1:1 mapping.
 *  6. decon_show_fb() moves window 0 to fb0's I/O virtual address with an
 *     ordinary shadow update, i.e. at a frame boundary.  The 1:1 mapping
 *     of the boot loader's buffer stays for good.
 *
 * Translation stays on from then on, over blank and unblank: the runtime
 * PM reference is never dropped (nothing is powered through it, the DISP0
 * domain is always on).  The sysmmus are switched off and on again by
 * their own system sleep callbacks, after this device has been suspended
 * and before it is resumed; system sleep needs the display off
 * (pm_stay_awake() while it is on).
 */

static int decon_bootfb_resource(struct decon_device *decon, struct resource *res);

/* channel behind a window's CHMAP field, see decon_get_win_channel() */
static int decon_chmap_to_idma(u32 chmap)
{
	static const s8 idma[8] = {
		IDMA_G1, IDMA_G2, IDMA_G3, IDMA_VG0,
		IDMA_VG1, IDMA_VGR0, IDMA_VGR1, IDMA_G0,
	};

	return idma[chmap & 0x7];
}

/* the whole picture a channel may read at @addr: mapped where it is? */
static bool decon_iommu_is_identity(struct decon_device *decon,
		struct iommu_domain *domain, dma_addr_t addr)
{
	size_t size = PAGE_ALIGN(decon->lcd_info->xres * decon->lcd_info->yres * 4);
	size_t off;

	for (off = 0; off < size; off += SZ_64K)
		if (iommu_iova_to_phys(domain, addr + off) != addr + off)
			return false;

	return iommu_iova_to_phys(domain, addr + size - PAGE_SIZE) ==
			addr + size - PAGE_SIZE;
}

/* false: this channel may be reading something that is not mapped 1:1 */
static bool decon_iommu_check_channel(struct decon_device *decon,
		struct iommu_domain *domain, int idma, const char *why)
{
	struct vpp_dev *vpp;
	u32 addr[2];
	int i;

	/* G2, G3, VGR0, VGR1: in DISP1, which is off; other sysmmus anyway */
	if (idma != IDMA_G0 && idma != IDMA_G1 && idma != IDMA_VG0 &&
	    idma != IDMA_VG1)
		return true;

	vpp = decon->vpp[idma];
	if (!vpp) {
		dev_warn(decon->dev, "sysmmu: channel %d (%s) has not probed: its address is not known\n",
			 idma, why);
		return false;
	}

	addr[0] = readl(vpp->regs + VG_BASE_ADDR_Y(0));
	addr[1] = readl(vpp->regs + VG_SHA_BASE_ADDR_Y);
	for (i = 0; i < 2; i++) {
		if (!decon_iommu_is_identity(decon, domain, addr[i])) {
			dev_warn(decon->dev, "sysmmu: channel %d (%s) reads %#x%s, which is not mapped 1:1\n",
				 idma, why, addr[i], i ? " (shadow)" : "");
			return false;
		}
	}
	dev_info(decon->dev, "sysmmu: channel %d (%s) reads %#x, mapped 1:1\n",
		 idma, why, addr[1]);

	return true;
}

/*
 * Step 3 above.  Registers are only read.  Sets decon->iommu_on.
 */
static void decon_iommu_check(struct decon_device *decon)
{
	struct device *dev = decon->dev;
	struct iommu_domain *domain;
	struct resource res;
	int i;

	decon->iommu_on = false;

	if (!device_iommu_mapped(dev)) {
		dev_warn(dev, "sysmmu: none for this device (not probed, not built or not in the device tree): contiguous buffers only\n");
		return;
	}

	domain = iommu_get_domain_for_dev(dev);
	if (!domain || !iommu_is_dma_domain(domain)) {
		dev_warn(dev, "sysmmu: no DMA domain (type %#x): left off, contiguous buffers only\n",
			 domain ? domain->type : 0);
		return;
	}

	/* the boot loader's picture, if the device tree names one */
	if (!decon_bootfb_resource(decon, &res) &&
	    !decon_iommu_is_identity(decon, domain, res.start)) {
		dev_warn(dev, "sysmmu: the boot loader's frame buffer %pR is not mapped 1:1 (\"iommu-addresses\" missing?): left off, contiguous buffers only\n",
			 &res);
		return;
	}

	/* what the hardware is reading, or will with the next frame */
	for (i = 0; i < MAX_DECON_WIN; i++) {
		u32 con = readl(decon->regs + WIN_CONTROL(i));
		u32 sha = readl(decon->regs + WIN_CONTROL(i) + SHADOW_OFFSET);

		/* a window showing its map colour reads no memory */
		if ((con & (WIN_CONTROL_EN_F | WIN_CONTROL_MAPCOLOR_EN_F)) ==
				WIN_CONTROL_EN_F &&
		    !decon_iommu_check_channel(decon, domain,
				decon_chmap_to_idma(con >> 12), "window"))
			goto off;
		if ((sha & (WIN_CONTROL_EN_F | WIN_CONTROL_MAPCOLOR_EN_F)) ==
				WIN_CONTROL_EN_F &&
		    !decon_iommu_check_channel(decon, domain,
				decon_chmap_to_idma(sha >> 12), "window, shadow"))
			goto off;
	}
	for (i = 0; i < MAX_VPP_SUBDEV; i++) {
		if (!decon->vpp[i] || i == ODMA_WB ||
		    !(readl(decon->vpp[i]->regs + VG_ENABLE) & VG_ENABLE_OP_STATUS))
			continue;
		if (!decon_iommu_check_channel(decon, domain, i, "busy"))
			goto off;
	}

	decon->iommu_on = true;
	return;

off:
	dev_warn(dev, "sysmmu: left off, contiguous buffers only\n");
}

/* a channel read something that is not mapped: say what they are reading */
static int decon_iommu_fault(struct iommu_domain *domain, struct device *dev,
		unsigned long iova, int flags, void *token)
{
	static DEFINE_RATELIMIT_STATE(rs, 10 * HZ, 2);
	struct decon_device *decon = token;
	int i;

	decon->iommu_faults++;
	if (!__ratelimit(&rs))
		return 0;

	dev_err(dev, "sysmmu fault at %#lx (%lu so far), fb0 at %pad\n", iova,
		decon->iommu_faults, &decon->fb_dma.dma_addr);
	for (i = 0; i < MAX_VPP_SUBDEV; i++) {
		struct vpp_dev *vpp = decon->vpp[i];

		if (!vpp || i == ODMA_WB)
			continue;
		dev_err(dev, "  channel %d: enable %#x address %#x/%#x shadow %#x/%#x\n",
			i, readl(vpp->regs + VG_ENABLE),
			readl(vpp->regs + VG_BASE_ADDR_Y(0)),
			readl(vpp->regs + VG_BASE_ADDR_CB(0)),
			readl(vpp->regs + VG_SHA_BASE_ADDR_Y),
			readl(vpp->regs + VG_SHA_BASE_ADDR_CB));
	}

	return 0;
}

/*
 * Step 5 above: translation on.  The only hardware access is the sysmmu
 * driver's enable sequence on the two sysmmus.
 */
static int decon_iommu_start(struct decon_device *decon)
{
	struct device *dev = decon->dev;
	int ret;

	if (!decon->iommu_on)
		return 0;

	iommu_set_fault_handler(iommu_get_domain_for_dev(dev),
				decon_iommu_fault, decon);

	pm_runtime_enable(dev);
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		pm_runtime_disable(dev);
		/* fb0 is mapped for translation: no way on from here */
		return dev_err_probe(dev, ret, "sysmmu: runtime resume failed\n");
	}
	decon->iommu_started = true;

	dev_info(dev, "sysmmu: translation on, buffers are mapped through the IOMMU\n");

	return 0;
}

/*
 * Probe failed.  Only called while DECON is off or reads memory that is
 * mapped 1:1: the picture does not change when translation goes off.
 */
static void decon_iommu_stop(struct decon_device *decon)
{
	if (!decon->iommu_started)
		return;

	pm_runtime_put_sync(decon->dev);
	pm_runtime_disable(decon->dev);
	decon->iommu_started = false;
}

/* ---------- VPP ----------- */

/* channels may finish probing after DECON: look again before each use */
static void decon_find_vpps(struct decon_device *decon)
{
	int i;

	for (i = 0; i < MAX_VPP_SUBDEV; i++)
		decon->vpp[i] = vpp_for_decon[i];
}

static void decon_vpp_stop(struct decon_device *decon, bool do_reset)
{
	int i;

	for (i = 0; i < MAX_VPP_SUBDEV; i++) {
		enum vpp_stop_status state = do_reset ? VPP_STOP_LPD : VPP_STOP_NORMAL;

		if (decon->vpp_used[i] && (!(decon->vpp_usage_bitmask & (1 << i)))) {
			if (decon->vpp_err_stat[i])
				state = VPP_STOP_ERR;
			if (decon->vpp[i])
				vpp_stop(decon->vpp[i], state);
			decon->vpp_used[i] = false;
			decon->vpp_err_stat[i] = false;
		}
	}
}

static void decon_wait_for_vstatus(struct decon_device *decon, int target,
		u32 timeout)
{
	int ret;

	ret = wait_event_interruptible_timeout(decon->wait_vstatus,
			(target - decon->frame_start_cnt_cur) <= 0,
			msecs_to_jiffies(timeout));
	if (!ret)
		decon_dbg("%s:timeout\n", __func__);
}

/*
 * Before windows and channels are reprogrammed: pending shadow update
 * taken, trigger masked, no frame on its way.
 *
 * Stock (__decon_update_regs) waits for the update and masks; it never
 * comes here with the trigger unmasked for long.  Here the trigger is
 * unmasked all the time while fb0 is shown, so a transfer may be running:
 * let it finish (one frame time).  With the trigger already masked (state
 * left by the boot loader, or between two composer frames) a requested
 * update cannot be taken, and there is nothing to wait for.
 */
static void decon_quiesce(struct decon_device *decon, struct decon_mode_info *psr)
{
	bool unmasked = !(decon_read(decon->id, HW_SW_TRIG_CONTROL) &
			  HW_SW_TRIG_CONTROL_HW_TRIG_MASK);

	if (psr->trig_mode != DECON_HW_TRIG) {
		decon_reg_wait_for_update_timeout(decon->id, SHADOW_UPDATE_TIMEOUT);
		return;
	}

	if (!unmasked)
		return;

	decon_reg_wait_for_update_timeout(decon->id, SHADOW_UPDATE_TIMEOUT);
	decon_reg_set_trigger(decon->id, psr, DECON_TRIG_DISABLE);
	if (decon_reg_wait_linecnt_is_zero_timeout(decon->id,
			decon->pdata->out_idx, 35 * 1000) < 0)
		decon_warn("%s: transfer still running, line %u\n", __func__,
				decon_reg_get_linecnt(decon->id, decon->pdata->out_idx));
}

/*
 * Stock (decon_update_regs, CONFIG_LCD_DOZE_MODE): after an unblank the
 * panel gets brightness and DISPLAY_ON when the first frame is in its
 * memory.
 */
int decon_panel_display_on(struct decon_device *decon)
{
	struct dsim_device *dsim = decon->dsim;
	int ret;

	if (!decon->req_display_on)
		return 0;

	dsim->req_display_on = true;
	ret = call_panel_ops(dsim, displayon, dsim);
	decon->req_display_on = false;
	if (!ret && decon->state == DECON_STATE_ON)
		decon->aod.failed = false;

	return ret;
}

/* ---------- FB0 (default window, no WIN_CONFIG user) ----------- */

/*
 * Show fb0 in the default window through the default channel, all other
 * windows off, and leave the TE trigger unmasked: a frame goes out on every
 * TE pulse, whatever is drawn into the frame buffer shows up.
 *
 * After the stock decon_pan_display()/decon_set_par(), with the masking and
 * the "wait until idle" of __decon_update_regs()/decon_reg_stop() in front,
 * because here the trigger may be unmasked when this is called and the
 * first call (re)initialises the channel.
 *
 * Call with output_lock held and DECON_STATE_ON.
 */
int decon_show_fb(struct decon_device *decon, struct fb_info *info)
{
	struct fb_var_screeninfo *var = &info->var;
	struct decon_win *win = info->par;
	struct decon_window_regs win_regs;
	struct decon_win_config config;
	struct decon_mode_info psr;
	struct vpp_dev *vpp;
	int i, j, ret = 0;

	if (!decon->fb_dmabuf)
		return -ENODEV;

	decon_find_vpps(decon);
	vpp = decon->vpp[decon->default_idma];

	kthread_flush_worker(&decon->update_regs_worker);

	decon_to_psr_info(decon, &psr);
	decon_quiesce(decon, &psr);

	/* every other window off: the boot loader's, the composer's */
	memset(&win_regs, 0, sizeof(struct decon_window_regs));
	for (i = 0; i < decon->pdata->max_win; i++)
		if (i != win->index)
			decon_reg_set_window_control(decon->id, i, &win_regs, false);

	win_regs.wincon = WIN_CONTROL_EN_F;
	win_regs.wincon |= wincon(0, 0xFF, 0xFF, 0xFF, DECON_BLENDING_NONE);
	win_regs.start_pos = win_start_pos(0, 0);
	win_regs.end_pos = win_end_pos(0, 0, var->xres, var->yres);
	win_regs.pixel_count = (var->xres * var->yres);
	win_regs.whole_w = var->xoffset + var->xres;
	win_regs.whole_h = var->yoffset + var->yres;
	win_regs.offset_x = var->xoffset;
	win_regs.offset_y = var->yoffset;
	win_regs.type = decon->default_idma;
	decon_reg_set_window_control(decon->id, win->index, &win_regs, false);

	decon->vpp_usage_bitmask = (1 << decon->default_idma);
	decon->vpp_used[decon->default_idma] = true;

	memset(&config, 0, sizeof(struct decon_win_config));
	/*
	 * Named as the channel's register field: X,B,G,R from the top bit
	 * down, i.e. R,G,B,X bytes in memory (red.offset 0); X,R,G,B for
	 * the BGR flavour.
	 */
	config.format = var->red.offset == 16 ? DECON_PIXEL_FORMAT_XRGB_8888 :
						DECON_PIXEL_FORMAT_XBGR_8888;
	config.idma_type = decon->default_idma;
	config.vpp_parm.addr[0] = info->fix.smem_start;
	config.src.x = var->xoffset;
	config.src.y = var->yoffset;
	config.src.w = var->xres;
	config.src.h = var->yres;
	config.src.f_w = var->xres_virtual;
	config.src.f_h = var->yres_virtual;
	config.dst.w = config.src.w;
	config.dst.h = config.src.h;
	config.dst.f_w = var->xres;
	config.dst.f_h = var->yres;

	if (vpp_win_config(vpp, &config)) {
		decon_err("%s: Failed to config VPP-%d\n", __func__, decon->default_idma);
		win_regs.wincon &= ~WIN_CONTROL_EN_F;
		decon_write(decon->id, WIN_CONTROL(win->index), win_regs.wincon);
		decon->vpp_usage_bitmask &= ~(1 << decon->default_idma);
		decon->vpp_err_stat[decon->default_idma] = true;
		ret = -EIO;
	}

	decon_reg_all_win_shadow_update_req(decon->id);
	if (decon_reg_start(decon->id, &psr) < 0)
		decon_err("%s: decon did not start\n", __func__);

	decon->fb_refresh = true;

	decon_wait_for_vsync(decon, VSYNC_TIMEOUT_MSEC);
	if (decon_reg_wait_for_update_timeout(decon->id, SHADOW_UPDATE_TIMEOUT) < 0) {
		decon_err("%s: wait_for_update_timeout\n", __func__);
		decon_dump(decon);
		ret = -ETIMEDOUT;
	}
	/* the trigger stays unmasked: continuous refresh */

	/* what the composer showed last is off the screen now */
	for (i = 0; i < decon->pdata->max_win; i++) {
		struct decon_win *w = decon->windows[i];

		for (j = 0; j < w->plane_cnt; j++)
			decon_free_dma_buf(decon, &w->dma_buf_data[j]);
		w->plane_cnt = 0;
		w->vpp_id = 0xF;
	}
	win->vpp_id = decon->default_idma;
	kfree(decon->aod.last);
	decon->aod.last = NULL;
	decon_vpp_stop(decon, false);
	decon_timeline_flush(decon);

	decon_panel_display_on(decon);

	if (!decon->fb_shown) {
		decon->fb_shown = true;
		decon_info("decon: fb0 on window %d through channel %d, buffer %pad, trigger control %#x\n",
			win->index, decon->default_idma, &info->fix.smem_start,
			decon_read(decon->id, HW_SW_TRIG_CONTROL));
	}

	return ret;
}

/* ---------- FB_BLANK INTERFACE ----------- */
static void decon_show_last(struct decon_device *decon);

/* with output_lock held */
int __decon_enable(struct decon_device *decon)
{
	struct decon_mode_info psr;
	struct decon_param p;
	struct fb_info *fbinfo = decon->windows[decon->pdata->default_win]->fbinfo;
	bool from_aod;
	int ret = 0;

	decon_dbg("enable decon-%d\n", decon->id);

	if (decon->state == DECON_STATE_INIT) {
		/* running since the boot loader (or since the cold probe) */
		decon_info("decon%d init state\n", decon->id);
		decon->state = DECON_STATE_ON;
		decon_to_psr_info(decon, &psr);
		decon_reg_set_int(decon->id, &psr, 1);
		if (decon->fb_refresh)
			decon_show_fb(decon, fbinfo);
		return 0;
	}

	kthread_flush_worker(&decon->update_regs_worker);

	if (decon->state == DECON_STATE_ON) {
		decon_warn("decon%d already enabled\n", decon->id);
		return 0;
	}

	/*
	 * Out of the low power mode through power-off, reset and init, the
	 * way every other screen-on is known to end in a good picture.
	 */
	from_aod = decon_in_aod(decon);
	if (from_aod)
		__decon_disable(decon);

	if (decon->pdata->psr_mode != DECON_VIDEO_MODE) {
		if (decon->pinctrl && decon->decon_te_on) {
			if (pinctrl_select_state(decon->pinctrl, decon->decon_te_on)) {
				decon_err("failed to turn on Decon_TE\n");
				return -EIO;
			}
		}
	}

	pm_stay_awake(decon->dev);
	exynos8890_busfreq_display_need(1);

	/* panel power, D-PHY, DSIM, panel reset and init, DISPLAY_ON */
	ret = dsim_enable(decon->dsim);
	if (ret) {
		decon_err("starting stream failed for dsim\n");
		return ret;
	}

	decon->req_display_on = true;

	decon_to_init_param(decon, &p);
	decon_reg_init(decon->id, decon->pdata->out_idx, &p);

	decon_to_psr_info(decon, &psr);

	/* In case of resume: black from the colour map of window 0 */
	{
		struct decon_window_regs win_regs;
		struct decon_lcd *lcd = decon->lcd_info;

		memset(&win_regs, 0, sizeof(struct decon_window_regs));
		win_regs.wincon = wincon(0x8, 0xFF, 0xFF, 0xFF, DECON_BLENDING_NONE);
		win_regs.wincon |= WIN_CONTROL_EN_F;
		win_regs.start_pos = win_start_pos(0, 0);
		win_regs.end_pos = win_end_pos(0, 0, lcd->xres, lcd->yres);
		win_regs.colormap = 0x000000;
		win_regs.pixel_count = lcd->xres * lcd->yres;
		win_regs.whole_w = lcd->xres;
		win_regs.whole_h = lcd->yres;
		win_regs.offset_x = 0;
		win_regs.offset_y = 0;
		decon_reg_set_window_control(decon->id, 0, &win_regs, true);
		decon_reg_update_req_window(decon->id, 0);
		decon_reg_start(decon->id, &psr);
		decon_reg_update_req_and_unmask(decon->id, &psr);
	}

	decon->state = DECON_STATE_ON;

	decon_reg_set_int(decon->id, &psr, 1);

	if (decon->fb_refresh)
		decon_show_fb(decon, fbinfo);
	else if (from_aod)
		decon_show_last(decon);

	return 0;
}

int decon_enable(struct decon_device *decon)
{
	int ret;

	mutex_lock(&decon->output_lock);
	ret = __decon_enable(decon);
	mutex_unlock(&decon->output_lock);

	return ret;
}

/*
 * DECON and the link off; for DECON_STATE_OFF the panel, too, for
 * DECON_STATE_DOZE_SUSPEND it goes on showing its memory.
 * With output_lock held and the frame thread idle.
 */
int decon_stop(struct decon_device *decon, enum decon_state state)
{
	struct decon_mode_info psr;
	int ret = 0;
	unsigned long irq_flags;

	decon_to_psr_info(decon, &psr);
	decon_reg_set_int(decon->id, &psr, 0);

	decon_to_psr_info(decon, &psr);
	decon_reg_stop(decon->id, decon->pdata->out_idx, &psr);
	decon_reg_clear_int_all(decon->id);

	decon->vpp_usage_bitmask = 0;
	decon_vpp_stop(decon, true);

	/* Synchronize the decon->state with irq_handler */
	spin_lock_irqsave(&decon->slock, irq_flags);
	decon->state = state;
	spin_unlock_irqrestore(&decon->slock, irq_flags);

	/* stop output device: DISPLAY_OFF, SLEEP_IN, DSIM, D-PHY, panel power */
	if (state == DECON_STATE_OFF)
		ret = dsim_disable(decon->dsim);
	else
		dsim_link_down(decon->dsim);
	if (ret)
		decon_err("stopping stream failed for dsim\n");

	exynos8890_busfreq_display_now(0);
	pm_relax(decon->dev);

	if (decon->pdata->psr_mode != DECON_VIDEO_MODE) {
		if (decon->pinctrl && decon->decon_te_off) {
			if (pinctrl_select_state(decon->pinctrl, decon->decon_te_off))
				decon_err("failed to turn off Decon_TE\n");
		}
	}

	return ret;
}

/* with output_lock held */
int __decon_disable(struct decon_device *decon)
{
	if (decon->state == DECON_STATE_OFF) {
		decon_info("decon%d already disabled\n", decon->id);
		return 0;
	}

	kthread_flush_worker(&decon->update_regs_worker);
	decon_aod_leave(decon);

	return decon_stop(decon, DECON_STATE_OFF);
}

int decon_disable(struct decon_device *decon)
{
	int ret;

	mutex_lock(&decon->output_lock);
	ret = __decon_disable(decon);
	mutex_unlock(&decon->output_lock);

	return ret;
}

static int decon_blank(int blank_mode, struct fb_info *info)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;
	int ret = 0;

	/*
	 * The console's unblank on an oops comes in atomic context; what
	 * follows sleeps.
	 */
	if (oops_in_progress)
		return -EBUSY;

	decon_info("%s ++ blank_mode : %d\n", __func__, blank_mode);

	switch (blank_mode) {
	case FB_BLANK_POWERDOWN:
	case FB_BLANK_NORMAL:
		ret = decon_disable(decon);
		if (ret)
			decon_err("failed to disable decon\n");
		break;
	case FB_BLANK_UNBLANK:
		ret = decon_enable(decon);
		if (ret)
			decon_err("failed to enable decon\n");
		break;
	case FB_BLANK_VSYNC_SUSPEND:
	case FB_BLANK_HSYNC_SUSPEND:
	default:
		ret = -EINVAL;
	}

	decon_info("%s -- blank_mode : %d\n", __func__, blank_mode);
	return ret;
}

/* ---------- FB_IOCTL INTERFACE ----------- */
void decon_activate_vsync(struct decon_device *decon)
{
	mutex_lock(&decon->vsync_info.irq_lock);
	if (!decon->vsync_info.irq_refcount++) {
		WRITE_ONCE(decon->vsync_info.irq_on, ktime_get());
		enable_irq(decon->irq);
	}
	mutex_unlock(&decon->vsync_info.irq_lock);
}

void decon_deactivate_vsync(struct decon_device *decon)
{
	mutex_lock(&decon->vsync_info.irq_lock);
	if (!WARN_ON(decon->vsync_info.irq_refcount <= 0) &&
	    !--decon->vsync_info.irq_refcount)
		disable_irq(decon->irq);
	mutex_unlock(&decon->vsync_info.irq_lock);
}

int decon_wait_for_vsync(struct decon_device *decon, u32 timeout)
{
	ktime_t timestamp;
	int ret;

	if (decon->ignore_vsync)
		return 0;

	timestamp = decon->vsync_info.timestamp;
	decon_activate_vsync(decon);

	if (timeout) {
		ret = wait_event_interruptible_timeout(decon->vsync_info.wait,
				timestamp != decon->vsync_info.timestamp,
				msecs_to_jiffies(timeout));
	} else {
		ret = wait_event_interruptible(decon->vsync_info.wait,
				timestamp != decon->vsync_info.timestamp);
	}

	decon_deactivate_vsync(decon);

	if (decon->ignore_vsync)
		return 0;

	if (timeout && ret == 0) {
		pr_err_ratelimited("decon%d wait for vsync timeout (TE gpio level %d)\n",
				decon->id, gpiod_get_value(decon->te_gpio));
		return -ETIMEDOUT;
	}

	return 0;
}

static int decon_set_vsync_int(struct fb_info *info, bool active)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;
	bool prev_active = decon->vsync_info.active;

	decon->vsync_info.active = active;
	smp_wmb();

	if (active && !prev_active)
		decon_activate_vsync(decon);
	else if (!active && prev_active)
		decon_deactivate_vsync(decon);

	return 0;
}

/*
 * User space names formats by byte order in memory, the channel's register
 * by position in the 32 bit word.
 */
static u32 get_vpp_src_format(u32 format)
{
	switch (format) {
	case DECON_PIXEL_FORMAT_NV12:
		return DECON_PIXEL_FORMAT_NV21;
	case DECON_PIXEL_FORMAT_NV21:
		return DECON_PIXEL_FORMAT_NV12;
	case DECON_PIXEL_FORMAT_NV12M:
		return DECON_PIXEL_FORMAT_NV21M;
	case DECON_PIXEL_FORMAT_NV21M:
		return DECON_PIXEL_FORMAT_NV12M;
	case DECON_PIXEL_FORMAT_YUV420:
		return DECON_PIXEL_FORMAT_YVU420;
	case DECON_PIXEL_FORMAT_YVU420:
		return DECON_PIXEL_FORMAT_YUV420;
	case DECON_PIXEL_FORMAT_YUV420M:
		return DECON_PIXEL_FORMAT_YVU420M;
	case DECON_PIXEL_FORMAT_YVU420M:
		return DECON_PIXEL_FORMAT_YUV420M;
	case DECON_PIXEL_FORMAT_ARGB_8888:
		return DECON_PIXEL_FORMAT_BGRA_8888;
	case DECON_PIXEL_FORMAT_ABGR_8888:
		return DECON_PIXEL_FORMAT_RGBA_8888;
	case DECON_PIXEL_FORMAT_RGBA_8888:
		return DECON_PIXEL_FORMAT_ABGR_8888;
	case DECON_PIXEL_FORMAT_BGRA_8888:
		return DECON_PIXEL_FORMAT_ARGB_8888;
	case DECON_PIXEL_FORMAT_XRGB_8888:
		return DECON_PIXEL_FORMAT_BGRX_8888;
	case DECON_PIXEL_FORMAT_XBGR_8888:
		return DECON_PIXEL_FORMAT_RGBX_8888;
	case DECON_PIXEL_FORMAT_RGBX_8888:
		return DECON_PIXEL_FORMAT_XBGR_8888;
	case DECON_PIXEL_FORMAT_BGRX_8888:
		return DECON_PIXEL_FORMAT_XRGB_8888;
	default:
		return format;
	}
}

/* bytes plane @i of a @f_w x @f_h picture needs at least */
static u64 decon_plane_size(u32 format, int i, u32 f_w, u32 f_h)
{
	u64 pixels = (u64)f_w * f_h;

	switch (format) {
	case DECON_PIXEL_FORMAT_NV16:
	case DECON_PIXEL_FORMAT_NV61:
		return pixels;			/* Y; CbCr at full height */
	case DECON_PIXEL_FORMAT_YVU422_3P:
		return i ? pixels / 2 : pixels;
	case DECON_PIXEL_FORMAT_NV12:
	case DECON_PIXEL_FORMAT_NV21:
	case DECON_PIXEL_FORMAT_NV12M:
	case DECON_PIXEL_FORMAT_NV21M:
		return i ? pixels / 2 : pixels;
	case DECON_PIXEL_FORMAT_YUV420:
	case DECON_PIXEL_FORMAT_YVU420:
	case DECON_PIXEL_FORMAT_YUV420M:
	case DECON_PIXEL_FORMAT_YVU420M:
		return i ? pixels / 4 : pixels;
	default:
		return pixels * decon_get_bpp(format) / 8;
	}
}

static int decon_set_win_buffer(struct decon_device *decon, struct decon_win *win,
		struct decon_win_config *win_config, struct decon_reg_data *regs)
{
	struct decon_lcd *lcd = decon->lcd_info;
	struct dma_buf *buf;
	struct decon_dma_buf_data dma_buf_data[MAX_BUF_PLANE_CNT];
	unsigned short win_no = win->index;
	int ret, i;
	size_t buf_size = 0;
	int plane_cnt;
	u32 bpp, transp_len;
	int vpp_id;
	struct device *dev;
	u64 need;

	memset(dma_buf_data, 0, sizeof(dma_buf_data));

	if (win_config->format >= DECON_PIXEL_FORMAT_MAX) {
		decon_err("unknown pixel format %u\n", win_config->format);
		return -EINVAL;
	}

	if (win_config->blending >= DECON_BLENDING_MAX) {
		decon_err("unknown blending %u\n", win_config->blending);
		return -EINVAL;
	}

	if (win_no == 0 && win_config->blending != DECON_BLENDING_NONE) {
		decon_err("blending not allowed on window 0\n");
		return -EINVAL;
	}

	if (win_config->dst.w == 0 || win_config->dst.h == 0 ||
			win_config->dst.x < 0 || win_config->dst.y < 0 ||
			win_config->dst.w > lcd->xres || win_config->dst.h > lcd->yres ||
			win_config->dst.x > lcd->xres - win_config->dst.w ||
			win_config->dst.y > lcd->yres - win_config->dst.h) {
		decon_err("win[%d] size is abnormal (w:%d, h:%d, x:%d, y:%d)\n",
				win_no, win_config->dst.w, win_config->dst.h,
				win_config->dst.x, win_config->dst.y);
		return -EINVAL;
	}

	/* Not ported: see the list at the top of this file and in vpp_drv.c */
	if (win_config->protection || win_config->compression ||
	    win_config->format == DECON_PIXEL_FORMAT_NV12N ||
	    win_config->format == DECON_PIXEL_FORMAT_NV12N_10B) {
		pr_err_ratelimited("decon: win[%d]: protected/AFBC/NV12N buffers are not supported\n",
				win_no);
		return -EINVAL;
	}

	vpp_id = win_config->idma_type;
	if (vpp_id < 0 || vpp_id >= MAX_VPP_SUBDEV || vpp_id == ODMA_WB ||
	    !decon->vpp[vpp_id]) {
		/* G2, G3, VGR0, VGR1 live in the DISP1 block, which is off */
		pr_err_ratelimited("decon: win[%d]: channel %d is not available\n",
				win_no, vpp_id);
		return -EINVAL;
	}
	/*
	 * Stock maps into the address space of the channel's device (one
	 * address space for all of them).  The mainline sysmmu driver knows
	 * one master per sysmmu, and the sysmmus here serve two channels
	 * each, so the one device both of them hang on is DECON's.
	 */
	dev = decon->dev;


	/* the blender sees every channel's output as 32 bit */
	bpp = 32;
	transp_len = decon_transp_length(win_config->format);

	if (win_config->dst.w * bpp / 8 < 128) {
		decon_err("window wide < 128bytes, width = %u, bpp = %u)\n",
				win_config->dst.w, bpp);
		return -EINVAL;
	}

	if (!decon_validate_x_alignment(decon, win_config->dst.x,
				win_config->dst.w, bpp))
		return -EINVAL;

	/*
	 * The source rectangle has to lie inside the buffer; stock does not
	 * check (and has the sysmmu to catch a channel that strays).  Bits 15
	 * and up of x/y/w/h carry a fraction for the scaling channels.
	 */
	if (win_config->src.x < 0 || win_config->src.y < 0 ||
	    !win_config->src.f_w || !win_config->src.f_h ||
	    win_config->src.f_w > 8192 || win_config->src.f_h > 8192 ||
	    !(win_config->src.w & 0x7fff) || !(win_config->src.h & 0x7fff) ||
	    (win_config->src.x & 0x7fff) + (win_config->src.w & 0x7fff) >
			win_config->src.f_w ||
	    (win_config->src.y & 0x7fff) + (win_config->src.h & 0x7fff) >
			win_config->src.f_h) {
		decon_err("win[%d] source (x:%d, y:%d, w:%u, h:%u) outside of %ux%u\n",
				win_no, win_config->src.x, win_config->src.y,
				win_config->src.w, win_config->src.h,
				win_config->src.f_w, win_config->src.f_h);
		return -EINVAL;
	}

	plane_cnt = decon_get_plane_cnt(win_config->format);
	for (i = 0; i < plane_cnt; ++i) {
		buf = dma_buf_get(win_config->fd_idma[i]);
		if (IS_ERR(buf)) {
			decon_err("dma_buf_get() failed: %ld\n", PTR_ERR(buf));
			ret = PTR_ERR(buf);
			goto err_map;
		}

		buf_size = decon_map_dma_buf(decon, dev, &dma_buf_data[i], buf);
		if (!buf_size) {
			dma_buf_put(buf);
			ret = -ENOMEM;
			goto err_map;
		}

		/* the channel must not be told to read past the buffer */
		need = decon_plane_size(win_config->format, i,
				win_config->src.f_w, win_config->src.f_h);
		if (buf_size < need) {
			decon_err("win[%d] plane %d: buffer of %zu bytes for %ux%u\n",
				win_no, i, buf_size, win_config->src.f_w,
				win_config->src.f_h);
			ret = -EINVAL;
			goto err_map;
		}

		win_config->vpp_parm.addr[i] = dma_buf_data[i].dma_addr;
	}

	if (win_config->fence_fd >= 0) {
		dma_buf_data[0].fence = sync_file_get_fence(win_config->fence_fd);
		if (!dma_buf_data[0].fence) {
			decon_err("failed to import fence fd\n");
			ret = -EINVAL;
			goto err_map;
		}
	}

	for (i = 0; i < plane_cnt; ++i)
		regs->dma_buf_data[win_no][i] = dma_buf_data[i];

	decon_win_conig_to_regs_param(transp_len, win_config,
				&regs->win_regs[win_no], win_config->idma_type);

	return 0;

err_map:
	for (i = 0; i < plane_cnt; ++i)
		decon_free_dma_buf(decon, &dma_buf_data[i]);
	return ret;
}

static void decon_reg_chmap_validate(struct decon_device *decon, struct decon_reg_data *regs)
{
	unsigned short i, bitmap = 0;

	for (i = 0; i < decon->pdata->max_win; i++) {
		if ((regs->win_regs[i].wincon & WIN_CONTROL_EN_F) &&
			(!regs->win_regs[i].winmap_state)) {
			if (bitmap & (1 << regs->vpp_config[i].idma_type)) {
				decon_warn("Channel-%d is mapped to multiple windows\n",
					regs->vpp_config[i].idma_type);
				regs->win_regs[i].wincon &= (~WIN_CONTROL_EN_F);
			}
			bitmap |= 1 << regs->vpp_config[i].idma_type;
		}
	}
}

static void decon_check_vpp_used(struct decon_device *decon,
		struct decon_reg_data *regs)
{
	int i = 0;

	decon->vpp_usage_bitmask = 0;

	for (i = 0; i < decon->pdata->max_win; i++) {
		struct decon_win *win = decon->windows[i];

		if (!regs->win_regs[i].winmap_state)
			win->vpp_id = regs->vpp_config[i].idma_type;
		else
			win->vpp_id = 0xF;

		if ((regs->win_regs[i].wincon & WIN_CONTROL_EN_F) &&
			(!regs->win_regs[i].winmap_state)) {
			decon->vpp_usage_bitmask |= (1 << win->vpp_id);
			decon->vpp_used[win->vpp_id] = true;
		}
	}
}

static void __decon_update_regs(struct decon_device *decon, struct decon_reg_data *regs)
{
	unsigned short i, j;
	struct decon_mode_info psr;
	int plane_cnt;
	int vpp_ret = 0;

	decon_to_psr_info(decon, &psr);
	decon_quiesce(decon, &psr);

	/* TODO: check and wait until the required IDMA is free */
	decon_reg_chmap_validate(decon, regs);

	for (i = 0; i < decon->pdata->max_win; i++) {
		struct decon_win *win = decon->windows[i];

		/* set decon registers for each window */
		decon_reg_set_window_control(decon->id, i, &regs->win_regs[i],
							regs->win_regs[i].winmap_state);

		/* set plane data */
		plane_cnt = decon_get_plane_cnt(regs->vpp_config[i].format);
		for (j = 0; j < plane_cnt; ++j)
			decon->windows[i]->dma_buf_data[j] = regs->dma_buf_data[i][j];

		decon->windows[i]->plane_cnt = plane_cnt;
		if (win->vpp_id < MAX_VPP_SUBDEV &&
		    (regs->win_regs[i].wincon & WIN_CONTROL_EN_F) &&
		    (decon->vpp_usage_bitmask & (1 << win->vpp_id))) {
			vpp_ret = vpp_win_config(decon->vpp[win->vpp_id],
					&regs->vpp_config[i]);
			if (vpp_ret) {
				decon_err("Failed to config VPP-%d\n", win->vpp_id);
				regs->win_regs[i].wincon &= (~WIN_CONTROL_EN_F);
				decon_write(decon->id, WIN_CONTROL(i), regs->win_regs[i].wincon);
				decon->vpp_usage_bitmask &= ~(1 << win->vpp_id);
				decon->vpp_err_stat[win->vpp_id] = true;
			}
		}
	}

	decon_reg_all_win_shadow_update_req(decon->id);
	decon_to_psr_info(decon, &psr);
	if (decon_reg_start(decon->id, &psr) < 0) {
		/* stock: BUG() */
		decon_err("decon did not reach the run state\n");
		decon_dump(decon);
	}
}

static void __decon_update_clear(struct decon_device *decon, struct decon_reg_data *regs)
{
	unsigned short i, j;
	int plane_cnt;

	for (i = 0; i < decon->pdata->max_win; i++) {
		/* set plane data */
		plane_cnt = decon_get_plane_cnt(regs->vpp_config[i].format);
		for (j = 0; j < plane_cnt; ++j)
			decon->windows[i]->dma_buf_data[j] = regs->dma_buf_data[i][j];

		decon->windows[i]->plane_cnt = plane_cnt;
	}
}

/* one frame of the composer to the panel */
static void decon_send_frame(struct decon_device *decon, struct decon_reg_data *regs)
{
	struct decon_mode_info psr;
	int target, done;

	decon_to_psr_info(decon, &psr);

	exynos8890_busfreq_display_need(regs->num_of_window);
	target = decon->frame_start_cnt_cur + 1;
	done = decon->frame_done_cnt_cur;
	__decon_update_regs(decon, regs);

	decon_wait_for_vsync(decon, VSYNC_TIMEOUT_MSEC);

	decon_wait_for_vstatus(decon, target, 50);
	if (decon_reg_wait_for_update_timeout(decon->id, SHADOW_UPDATE_TIMEOUT) < 0) {
		/* stock: BUG(), or ESD recovery if the panel reports a reset */
		pr_err_ratelimited("decon: shadow update timeout, frame not shown\n");
		decon_dump(decon);
	} else {
		/* DECON reads this frame now, the one before is out */
		exynos8890_busfreq_display_now(regs->num_of_window);
	}

	/* clear I80 Framedone pending interrupt */
	decon_write_mask(decon->id, INTERRUPT_PENDING, ~0,
		INTERRUPT_FRAME_DONE_INT_EN);

	if (decon->pdata->trig_mode == DECON_HW_TRIG)
		decon_reg_set_trigger(decon->id, &psr, DECON_TRIG_DISABLE);

	/* so far the frame has only begun, and the link may go off next */
	if (decon->state == DECON_STATE_DOZE) {
		decon->aod.sent = wait_event_interruptible_timeout(decon->wait_frmdone,
				decon->frame_done_cnt_cur != done,
				msecs_to_jiffies(100)) > 0;
		if (!decon->aod.sent && decon->req_display_on) {
			/* no picture in the panel yet, nothing to light up */
			decon->req_display_on = false;
			decon_aod_fail(decon, -ETIMEDOUT);
		} else if (!decon->aod.sent) {
			decon->aod.errors++;
			decon_err("decon: AOD frame did not end\n");
		}
	}
}

/*
 * After a reset of the panel: the last frame again, for a composer that has
 * nothing new to draw.  Its buffers are free only when the next one is out.
 * With output_lock held and the frame thread idle.
 */
static void decon_show_last(struct decon_device *decon)
{
	if (!decon->aod.last)
		return;

	decon_check_vpp_used(decon, decon->aod.last);
	decon_send_frame(decon, decon->aod.last);
	decon_panel_display_on(decon);
}

static void decon_update_regs(struct decon_device *decon, struct decon_reg_data *regs)
{
	struct decon_dma_buf_data old_dma_bufs[MAX_DECON_WIN][MAX_BUF_PLANE_CNT];
	int old_plane_cnt[MAX_DECON_WIN];
	int i, j, ret;
	long err;

	memset(old_dma_bufs, 0, sizeof(old_dma_bufs));

	for (i = 0; i < decon->pdata->max_win; i++) {
		old_plane_cnt[i] = decon->windows[i]->plane_cnt;
		for (j = 0; j < old_plane_cnt[i]; ++j)
			old_dma_bufs[i][j] = decon->windows[i]->dma_buf_data[j];

		if (regs->dma_buf_data[i][0].fence) {
			err = dma_fence_wait_timeout(regs->dma_buf_data[i][0].fence,
					false, msecs_to_jiffies(900));
			if (err <= 0)
				decon_warn("error waiting on acquire fence of window %d: %ld\n",
						i, err);
		}
	}

	decon_check_vpp_used(decon, regs);

	if (regs->num_of_window) {
		decon_send_frame(decon, regs);
	} else {
		__decon_update_clear(decon, regs);
		decon_wait_for_vsync(decon, VSYNC_TIMEOUT_MSEC);
	}

	for (i = 0; i < decon->pdata->max_win; i++)
		for (j = 0; j < old_plane_cnt[i]; ++j)
			decon_free_dma_buf(decon, &old_dma_bufs[i][j]);

	decon_timeline_inc(decon);
	decon_vpp_stop(decon, false);

	ret = decon_panel_display_on(decon);
	if (ret && decon->state == DECON_STATE_DOZE)
		decon_aod_fail(decon, ret);
}

static void decon_update_regs_handler(struct kthread_work *work)
{
	struct decon_device *decon =
			container_of(work, struct decon_device, update_regs_work);
	struct decon_reg_data *data, *next;
	struct list_head saved_list;

	mutex_lock(&decon->update_regs_list_lock);
	saved_list = decon->update_regs_list;
	list_replace_init(&decon->update_regs_list, &saved_list);
	mutex_unlock(&decon->update_regs_list_lock);

	list_for_each_entry_safe(data, next, &saved_list, list) {
		decon_update_regs(decon, data);
		list_del(&data->list);
		kfree(decon->aod.last);
		decon->aod.last = NULL;
		if (decon_aod_on && data->num_of_window)
			decon->aod.last = data;
		else
			kfree(data);
	}
}

static int decon_clear_set_colormap(struct decon_device *decon,
		struct decon_win_config *win_config)
{
	int i;
	struct decon_win_config *update_config = &win_config[DECON_WIN_UPDATE_IDX];

	for (i = 0; i < decon->pdata->max_win; i++) {
		struct decon_win_config *config = &win_config[i];

		switch (config->state) {
		case DECON_WIN_STATE_DISABLED:
			break;
		default:
			return 0;
		}
	}
	win_config[0].state = DECON_WIN_STATE_COLOR;
	win_config[0].fence_fd = -1;
	win_config[0].color = 0;
	win_config[0].dst.x = 0;
	win_config[0].dst.y = 0;
	win_config[0].dst.w = decon->lcd_info->xres;
	win_config[0].dst.h = decon->lcd_info->yres;
	win_config[0].dst.f_w = decon->lcd_info->xres;
	win_config[0].dst.f_h = decon->lcd_info->yres;
	win_config[0].idma_type = decon->default_idma;
	update_config->state = DECON_WIN_STATE_DISABLED;

	return 0;
}

static int decon_set_win_config(struct decon_device *decon,
		struct decon_win_config_data *win_data)
{
	struct decon_win_config *win_config = win_data->config;
	int ret = 0;
	unsigned short i, j;
	struct decon_reg_data *regs;
	int fd;
	int plane_cnt = 0;
	bool aod_frame;

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0)
		return fd;

	mutex_lock(&decon->output_lock);
	decon_find_vpps(decon);

	/* off after an error, and the frame is dropped like any other then */
	aod_frame = decon_aod_frame_begin(decon);

	if ((decon->state == DECON_STATE_OFF) || (decon->ignore_vsync == true)) {
		ret = decon_install_release_fence(decon, fd);
		if (ret) {
			put_unused_fd(fd);
			fd = -1;
			ret = 0;
		}
		win_data->fence = fd;
		decon_timeline_inc(decon);
		goto err;
	}

	regs = kzalloc(sizeof(struct decon_reg_data), GFP_KERNEL);
	if (!regs) {
		decon_err("could not allocate decon_reg_data\n");
		put_unused_fd(fd);
		ret = -ENOMEM;
		goto err;
	}

	decon_clear_set_colormap(decon, win_config);

	/*
	 * config[DECON_WIN_UPDATE_IDX] (partial update rectangle, DSU
	 * request) is ignored: always a full frame at the native resolution.
	 */

	for (i = 0; i < decon->pdata->max_win && !ret; i++) {
		struct decon_win_config *config = &win_config[i];
		struct decon_win *win = decon->windows[i];
		struct decon_window_regs *win_regs = &regs->win_regs[win->index];
		bool enabled = 0;
		bool color_map = true;
		u32 color = 0;

		switch (config->state) {
		case DECON_WIN_STATE_DISABLED:
			break;
		case DECON_WIN_STATE_COLOR:
			enabled = 1;
			color = config->color;
			if (config->dst.w == 0 || config->dst.h == 0 ||
			    config->dst.x < 0 || config->dst.y < 0 ||
			    config->dst.w > decon->lcd_info->xres ||
			    config->dst.h > decon->lcd_info->yres ||
			    config->dst.x > decon->lcd_info->xres - config->dst.w ||
			    config->dst.y > decon->lcd_info->yres - config->dst.h) {
				ret = -EINVAL;
				break;
			}
			decon_win_conig_to_regs_param(0, config, win_regs, config->idma_type);
			/* a colour window fetches nothing: any channel number */
			if (win_regs->type > IDMA_VGR1)
				win_regs->type = decon->default_idma;
			ret = 0;
			break;
		case DECON_WIN_STATE_BUFFER:
			if ((((config->idma_type == IDMA_G0) &&
							(i != MAX_DECON_WIN - 1)) ||
						((config->idma_type != IDMA_G0) &&
						 (i == MAX_DECON_WIN - 1)))) {
				decon_info("%s: idma_type %d win-id %d\n",
						__func__, config->idma_type, i);
				break;
			}
			ret = decon_set_win_buffer(decon, win, config, regs);
			if (!ret) {
				enabled = 1;
				color_map = false;
			}
			break;
		default:
			decon_warn("unrecognized window state %u",
					config->state);
			ret = -EINVAL;
			break;
		}
		if (enabled) {
			win_regs->wincon |= WIN_CONTROL_EN_F;
			/*
			 * Both of DECON_WIN_STATE_BUFFER and DECON_WIN_STATE_COLOR
			 * should count number of windows.
			 */
			regs->num_of_window++;
		} else {
			win_regs->wincon &= ~WIN_CONTROL_EN_F;
		}

		if (color_map) {
			win_regs->colormap = color;
			win_regs->winmap_state = color_map;
		}
	}

	for (i = 0; i < MAX_DECON_WIN; i++) {
		memcpy(&regs->vpp_config[i], &win_config[i],
				sizeof(struct decon_win_config));
		/* only buffer windows have a (checked) format */
		if (win_config[i].state != DECON_WIN_STATE_BUFFER ||
		    win_config[i].format >= DECON_PIXEL_FORMAT_MAX)
			regs->vpp_config[i].format = DECON_PIXEL_FORMAT_ARGB_8888;
		regs->vpp_config[i].format =
			get_vpp_src_format(regs->vpp_config[i].format);
	}

	if (ret) {
		for (i = 0; i < decon->pdata->max_win; i++) {
			plane_cnt = decon_get_plane_cnt(regs->vpp_config[i].format);
			for (j = 0; j < plane_cnt; ++j)
				decon_free_dma_buf(decon, &regs->dma_buf_data[i][j]);
		}
		put_unused_fd(fd);
		kfree(regs);
		win_data->fence = -1;
	} else {
		if (regs->num_of_window) {
			if (decon_install_release_fence(decon, fd)) {
				put_unused_fd(fd);
				fd = -1;
			}
			win_data->fence = fd;
		} else {
			unsigned long flags;

			/* stock: the timeline maximum still moves */
			spin_lock_irqsave(&decon->fence_lock, flags);
			decon->timeline_max++;
			spin_unlock_irqrestore(&decon->fence_lock, flags);
			win_data->fence = -1;
			put_unused_fd(fd);
		}
		/* the composer has the screen from now on, see decon_release() */
		decon->fb_refresh = false;
		mutex_lock(&decon->update_regs_list_lock);
		list_add_tail(&regs->list, &decon->update_regs_list);
		mutex_unlock(&decon->update_regs_list_lock);
		kthread_queue_work(&decon->update_regs_worker,
				&decon->update_regs_work);
	}
err:
	if (aod_frame)
		decon_aod_frame_end(decon);
	mutex_unlock(&decon->output_lock);
	return ret;
}

static int decon_ioctl(struct fb_info *info, unsigned int cmd,
			unsigned long arg)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;
	union decon_ioctl_data *data;
	int ret = 0;
	u32 crtc;
	u32 pwr_mode;

	switch (cmd) {
	case FBIO_WAITFORVSYNC:
		if (get_user(crtc, (u32 __user *)arg)) {
			ret = -EFAULT;
			break;
		}

		if (crtc == 0)
			ret = decon_wait_for_vsync(decon, VSYNC_TIMEOUT_MSEC);
		else
			ret = -ENODEV;

		break;

	/* window position, plane alpha, chroma key: no-ops in stock, too */
	case S3CFB_WIN_POSITION:
	case S3CFB_WIN_SET_PLANE_ALPHA:
	case S3CFB_WIN_SET_CHROMA:
		break;

	case S3CFB_SET_VSYNC_INT:
		if (get_user(crtc, (int __user *)arg)) {
			ret = -EFAULT;
			break;
		}

		ret = decon_set_vsync_int(info, crtc);
		break;

	case S3CFB_WIN_CONFIG:
		/* stock keeps this in the device structure, unlocked */
		data = kmalloc(sizeof(*data), GFP_KERNEL);
		if (!data) {
			ret = -ENOMEM;
			break;
		}
		if (copy_from_user(&data->win_data,
				   (struct decon_win_config_data __user *)arg,
				   sizeof(data->win_data))) {
			kfree(data);
			ret = -EFAULT;
			break;
		}

		ret = decon_set_win_config(decon, &data->win_data);
		if (!ret && copy_to_user(&((struct decon_win_config_data __user *)arg)->fence,
				 &data->win_data.fence,
				 sizeof(data->win_data.fence)))
			ret = -EFAULT;
		kfree(data);
		break;

	case S3CFB_POWER_MODE:
		if (get_user(pwr_mode, (int __user *)arg)) {
			ret = -EFAULT;
			break;
		}
		if (decon_aod_on && (pwr_mode == DECON_POWER_MODE_DOZE ||
				     pwr_mode == DECON_POWER_MODE_DOZE_SUSPEND)) {
			decon_aod_power_mode(decon, pwr_mode);
			break;
		}
		/*
		 * The request is accepted and nothing changes; the
		 * composer's following blank/unblank calls decide what the
		 * panel does.
		 */
		pr_info_ratelimited("decon: power mode %u requested, the always-on display is switched off\n",
				pwr_mode);
		break;

	default:
		ret = -ENOTTY;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static int decon_compat_ioctl(struct fb_info *info, unsigned int cmd,
		unsigned long arg)
{
	arg = (unsigned long) compat_ptr(arg);
	return decon_ioctl(info, cmd, arg);
}
#endif

/*
 * User opens are counted to notice the composer going away: when the last
 * one closes after S3CFB_WIN_CONFIG was in use, fb0 is shown again.
 */
static int decon_open(struct fb_info *info, int user)
{
	struct decon_win *win = info->par;

	if (user)
		atomic_inc(&win->decon->user_opens);
	return 0;
}

static int decon_release(struct fb_info *info, int user)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;

	if (!user || !atomic_dec_and_test(&decon->user_opens))
		return 0;

	mutex_lock(&decon->output_lock);
	if (!decon->fb_refresh) {
		decon_info("decon: last user closed fb0, back to the frame buffer\n");
		decon->fb_refresh = true;
		if (decon_is_on(decon))
			decon_show_fb(decon, info);
	}
	mutex_unlock(&decon->output_lock);

	return 0;
}

/* ---------- FREAMBUFFER INTERFACE ----------- */
static const struct fb_ops decon_fb_ops = {
	.owner		= THIS_MODULE,
	__FB_DEFAULT_SYSMEM_OPS_RDWR,
	__FB_DEFAULT_SYSMEM_OPS_DRAW,
	.fb_open	= decon_open,
	.fb_release	= decon_release,
	.fb_check_var	= decon_check_var,
	.fb_set_par	= decon_set_par,
	.fb_blank	= decon_blank,
	.fb_setcolreg	= decon_setcolreg,
#ifdef CONFIG_COMPAT
	.fb_compat_ioctl = decon_compat_ioctl,
#endif
	.fb_ioctl	= decon_ioctl,
	.fb_pan_display	= decon_pan_display,
	.fb_mmap	= decon_mmap,
};

/* --------- DRIVER INITIALIZATION ---------- */

/*
 * fb0 memory.  Stock: xres * yres * 2 pages * 4 bytes from the ION system
 * heap, mapped through the sysmmu.  Without the sysmmu it has to be one
 * piece: a contiguous (CMA) ION heap, by default the video scaler heap
 * (heap id 6, "vscaler_heap", 72 MiB at 0xc8800000 on this board).
 */
static int decon_fb_alloc_memory(struct decon_device *decon, struct decon_win *win)
{
	struct fb_info *fbi = win->fbinfo;
	struct decon_lcd *lcd = decon->lcd_info;
	struct device *dev = decon->dev;
	u32 heap_id = ION_EXYNOS_HEAP_ID_VIDEO_SCALER;
	struct dma_buf *buf;
	size_t size;
	int ret;

	of_property_read_u32(decon->dev->of_node, "samsung,fb-ion-heap-id", &heap_id);
	ret = ion_exynos_contig_heap_info(heap_id, NULL, NULL);
	if (ret == -ENODEV)
		return dev_err_probe(decon->dev, -EPROBE_DEFER,
				     "ION heap %u is not there (yet)\n", heap_id);
	if (ret)
		return ret;

	size = PAGE_ALIGN(lcd->xres * lcd->yres * 2 * 4);

	buf = ion_alloc(size, BIT(heap_id), 0);
	if (IS_ERR(buf))
		return dev_err_probe(decon->dev, PTR_ERR(buf),
				     "no %zu bytes from ION heap %u for fb0\n", size, heap_id);

	ret = dma_buf_vmap_unlocked(buf, &decon->fb_map);
	if (ret)
		goto err_put;

	/* an extra reference: decon_map_dma_buf() consumes one on success */
	get_dma_buf(buf);
	if (!decon_map_dma_buf(decon, dev, &decon->fb_dma, buf)) {
		dma_buf_put(buf);
		ret = -ENOMEM;
		goto err_vunmap;
	}

	decon->fb_dmabuf = buf;
	fbi->screen_buffer = decon->fb_map.vaddr;
	fbi->screen_size = size;
	fbi->fix.smem_start = decon->fb_dma.dma_addr;
	fbi->fix.smem_len = size;

	dev_info(decon->dev, "fb0: %zu bytes from ION heap %u at %pad\n",
		 size, heap_id, &decon->fb_dma.dma_addr);

	return 0;

err_vunmap:
	dma_buf_vunmap_unlocked(buf, &decon->fb_map);
err_put:
	dma_buf_put(buf);
	return ret;
}

static void decon_fb_free_memory(struct decon_device *decon)
{
	if (!decon->fb_dmabuf)
		return;
	decon_free_dma_buf(decon, &decon->fb_dma);
	dma_buf_vunmap_unlocked(decon->fb_dmabuf, &decon->fb_map);
	dma_buf_put(decon->fb_dmabuf);
	decon->fb_dmabuf = NULL;
}

/*
 * Keep the last image: the boot loader's picture ("memory-region", the
 * same reserved memory simple-framebuffer would use, same pixel layout as
 * the default one of fb0) goes into the first page of fb0.
 */
static int decon_bootfb_resource(struct decon_device *decon, struct resource *res)
{
	struct device_node *np;
	int ret;

	np = of_parse_phandle(decon->dev->of_node, "memory-region", 0);
	if (!np)
		return -ENOENT;
	ret = of_address_to_resource(np, 0, res);
	of_node_put(np);

	return ret;
}

static void decon_fb_copy_bootfb(struct decon_device *decon, struct fb_info *fbi)
{
	struct decon_lcd *lcd = decon->lcd_info;
	size_t size = lcd->xres * lcd->yres * 4;
	struct resource res;
	void *src;

	if (decon_bootfb_resource(decon, &res) || resource_size(&res) < size)
		return;

	src = memremap(res.start, size, MEMREMAP_WC);
	if (!src)
		return;
	memcpy(fbi->screen_buffer, src, size);
	memunmap(src);
	decon_info("decon: boot loader picture copied from %pa\n", &res.start);
}

static int decon_acquire_windows(struct decon_device *decon)
{
	struct decon_lcd *lcd = decon->lcd_info;
	struct fb_info *fbinfo;
	struct fb_var_screeninfo *var;
	struct decon_win *win;
	int i, ret;

	for (i = 0; i < decon->pdata->max_win; i++) {
		if (i == decon->pdata->default_win)
			continue;
		win = devm_kzalloc(decon->dev, sizeof(*win), GFP_KERNEL);
		if (!win)
			return -ENOMEM;
		win->decon = decon;
		win->index = i;
		win->vpp_id = 0xF;
		decon->windows[i] = win;
	}

	/* stock allocates an fb_info for every window and registers one */
	fbinfo = framebuffer_alloc(sizeof(struct decon_win), decon->dev);
	if (!fbinfo)
		return -ENOMEM;

	win = fbinfo->par;
	decon->windows[decon->pdata->default_win] = win;
	win->fbinfo = fbinfo;
	win->decon = decon;
	win->index = decon->pdata->default_win;
	win->vpp_id = 0xF;

	var = &fbinfo->var;
	var->xres = lcd->xres;
	var->yres = lcd->yres;
	var->bits_per_pixel = 32;
	var->width = lcd->width;
	var->height = lcd->height;
	var->activate = FB_ACTIVATE_NOW;
	var->vmode = FB_VMODE_NONINTERLACED;
	/* command mode: no porches; 1e12 / (pixels * refresh) */
	var->pixclock = (u32)div_u64(1000000000000ULL,
			(u64)lcd->xres * lcd->yres * (lcd->fps ? : 60));

	strscpy(fbinfo->fix.id, "exynos-decon", sizeof(fbinfo->fix.id));
	fbinfo->fix.type = FB_TYPE_PACKED_PIXELS;
	fbinfo->fix.accel = FB_ACCEL_NONE;
	fbinfo->fbops = &decon_fb_ops;
	fbinfo->flags = FBINFO_VIRTFB;
	fbinfo->pseudo_palette = &win->pseudo_palette;

	ret = decon_check_var(var, fbinfo);
	if (ret < 0) {
		dev_err(decon->dev, "check_var failed on initial video params\n");
		goto err;
	}
	decon_set_par(fbinfo);

	ret = decon_fb_alloc_memory(decon, win);
	if (ret)
		goto err;

	return 0;
err:
	framebuffer_release(fbinfo);
	decon->windows[decon->pdata->default_win] = NULL;
	return ret;
}

static void decon_parse_pdata(struct decon_device *decon, struct device *dev)
{
	decon->id = of_alias_get_id(dev->of_node, "decon");
	of_property_read_u32(dev->of_node, "max_win",
				&decon->pdata->max_win);
	of_property_read_u32(dev->of_node, "default_win",
				&decon->pdata->default_win);
	/* video mode: 0, dp: 1 mipi command mode: 2 */
	of_property_read_u32(dev->of_node, "psr_mode",
				&decon->pdata->psr_mode);
	/* H/W trigger: 0, S/W trigger: 1 */
	of_property_read_u32(dev->of_node, "trig_mode",
				&decon->pdata->trig_mode);
	decon_info("decon-f: max win%d, %s mode, %s trigger\n",
		decon->pdata->max_win,
		decon->pdata->psr_mode ? "command" : "video",
		decon->pdata->trig_mode ? "sw" : "hw");

	/* 0: DSI_MODE_SINGLE, 1: DSI_MODE_DUAL_DSI */
	of_property_read_u32(dev->of_node, "dsi_mode", &decon->pdata->dsi_mode);
	of_property_read_u32(dev->of_node, "out_type", &decon->pdata->out_type);
	of_property_read_u32_index(dev->of_node, "out_idx", 0,
			&decon->pdata->out_idx);
}

/* --------- DEBUGFS: read-only register dump ---------- */

static int decon_debug_regs_show(struct seq_file *s, void *unused)
{
	struct decon_device *decon = s->private;
	struct dsim_device *dsim = decon->dsim;
	int i;

	seq_printf(s, "state %d handover %d fb_refresh %d ignore_vsync %d timeline %u/%u underruns %d frame start %d done %d vsync %lld\n",
		   decon->state, decon->handover, decon->fb_refresh,
		   decon->ignore_vsync, decon->timeline_value,
		   decon->timeline_max, decon->underrun_stat.total_underrun_cnt,
		   decon->frame_start_cnt_cur, decon->frame_done_cnt_cur,
		   ktime_to_ns(decon->vsync_info.timestamp));
	seq_printf(s, "panel id %02x %02x %02x connected %d state %d, dsim state %d handover %d\n",
		   dsim->priv.id[0], dsim->priv.id[1], dsim->priv.id[2],
		   dsim->priv.lcdConnected, dsim->priv.state, dsim->state,
		   dsim->handover);

	seq_printf(s, "sysmmu: in use %d started %d faults %lu, fb0 at %pad\n",
		   decon->iommu_on, decon->iommu_started, decon->iommu_faults,
		   &decon->fb_dma.dma_addr);
	for (i = 0; i < decon->pdata->max_win; i++) {
		struct decon_win *win = decon->windows[i];
		int j;

		for (j = 0; j < win->plane_cnt && j < MAX_BUF_PLANE_CNT; j++)
			if (win->dma_buf_data[j].dma_buf)
				seq_printf(s, "window %d plane %d: %pad, %zu bytes, channel %d\n",
					   i, j, &win->dma_buf_data[j].dma_addr,
					   win->dma_buf_data[j].dma_buf->size,
					   win->vpp_id);
	}

	seq_puts(s, "\nDECON_F 0x13960000\n");

	seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4, decon->regs, 0x2AC, false);
	seq_puts(s, "\nDECON_F shadow\n");
	seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4,
		     decon->regs + SHADOW_OFFSET, 0x2AC, false);
	seq_puts(s, "\nDSC0 (+0x2000)\n");
	seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4, decon->regs + 0x2000, 0xA0, false);
	seq_puts(s, "\nDSC1 (+0x3000)\n");
	seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4, decon->regs + 0x3000, 0xA0, false);
	seq_puts(s, "\nDSIM0 0x13900000\n");
	seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4, dsim->reg_base, 0xC0, false);
	if (decon->ss_regs)
		seq_printf(s, "\nDISP_SS DISP_CFG %#x\n", readl(decon->ss_regs + DISP_CFG));

	for (i = 0; i < MAX_VPP_SUBDEV; i++) {
		if (!decon->vpp[i])
			continue;
		seq_printf(s, "\nVPP%d used %d err %d\n", i, decon->vpp_used[i],
			   decon->vpp_err_stat[i]);
		seq_hex_dump(s, "", DUMP_PREFIX_OFFSET, 32, 4,
			     decon->vpp[i]->regs, 0x90, false);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(decon_debug_regs);

static void decon_log_boot_state(struct decon_device *decon)
{
	int i;

	decon_info("decon: as found: GLOBAL_CONTROL %#x HW_SW_TRIG_CONTROL %#x DATA_PATH %#x RESOURCE_SEL_1 %#x INT_EN %#x\n",
		decon_read(0, GLOBAL_CONTROL), decon_read(0, HW_SW_TRIG_CONTROL),
		decon_read(0, DATA_PATH_CONTROL), decon_read(0, RESOURCE_SEL_1),
		decon_read(0, INTERRUPT_ENABLE));
	for (i = 0; i < MAX_DECON_WIN; i++) {
		u32 con = decon_read(0, WIN_CONTROL(i) + SHADOW_OFFSET);

		if (con & WIN_CONTROL_EN_F)
			decon_info("decon: as found: window %d on: control %#x start %#x end %#x\n",
				i, con,
				decon_read(0, WIN_START_POSITION(i) + SHADOW_OFFSET),
				decon_read(0, WIN_END_POSITION(i) + SHADOW_OFFSET));
	}
}

static int decon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon_device *decon;
	struct fb_info *fbinfo;
	struct dsim_device *dsim;
	struct panel_private *panel;
	struct decon_mode_info psr;
	struct decon_param p;
	struct resource res;
	void *grp;
	int ret = 0;

	/* S3CFB_WIN_CONFIG as the stock kernel and the hardware composer have it */
	BUILD_BUG_ON(IS_ENABLED(CONFIG_64BIT) &&
		     (sizeof(struct decon_win_config) != 176 ||
		      sizeof(struct decon_win_config_data) != 1592));

	dev_info(dev, "%s start\n", __func__);

	/* DSIM (with the panel) and the default channel come first */
	dsim = dsim0_for_decon;
	if (!dsim || !dsim->probed || !vpp_for_decon[IDMA_G1])
		return -EPROBE_DEFER;

	decon = devm_kzalloc(dev, sizeof(struct decon_device), GFP_KERNEL);
	if (!decon)
		return -ENOMEM;

	/* setup pointer to master device */
	decon->dev = dev;
	decon->pdata = devm_kzalloc(dev, sizeof(struct exynos_decon_platdata),
						GFP_KERNEL);
	if (!decon->pdata)
		return -ENOMEM;

	/* parse decon config from the DT */
	decon_parse_pdata(decon, dev);
	if (decon->id != 0 || decon->pdata->out_type != DECON_OUT_DSI ||
	    decon->pdata->dsi_mode != DSI_MODE_SINGLE ||
	    decon->pdata->max_win < 1 || decon->pdata->max_win > MAX_DECON_WIN ||
	    decon->pdata->default_win >= decon->pdata->max_win)
		return dev_err_probe(dev, -EINVAL, "only DECON_F with one DSI panel is supported\n");

	decon->default_idma = IDMA_G1;
	decon->dsim = dsim;
	decon->lcd_info = &dsim->lcd_info;
	decon_find_vpps(decon);

	/*
	 * What is acquired from here on is released by hand on failure,
	 * before the device structure the interrupt handlers use goes away.
	 */
	grp = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!grp)
		return -ENOMEM;

	/* Get memory resource and map SFR region. */
	decon->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(decon->regs))
		return PTR_ERR(decon->regs);

	/* DISP_SS: output routing; shared, not requested */
	if (of_address_to_resource(dev->of_node, 1, &res))
		return dev_err_probe(dev, -EINVAL, "DISP_SS register\n");
	decon->ss_regs = devm_ioremap(dev, res.start, resource_size(&res));
	if (!decon->ss_regs)
		return -ENOMEM;

	spin_lock_init(&decon->slock);
	spin_lock_init(&decon->fence_lock);
	INIT_LIST_HEAD(&decon->fence_list);
	init_waitqueue_head(&decon->vsync_info.wait);
	init_waitqueue_head(&decon->wait_frmdone);
	init_waitqueue_head(&decon->wait_vstatus);
	mutex_init(&decon->vsync_info.irq_lock);
	mutex_init(&decon->output_lock);
	mutex_init(&decon->update_regs_list_lock);
	INIT_LIST_HEAD(&decon->update_regs_list);
	decon->fence_context = dma_fence_context_alloc(1);
	decon->timeline_max = 1;
	decon->fb_refresh = true;

	/*
	 * Buffer addresses through the sysmmus or not: decided (registers
	 * are only read) before fb0's memory is mapped.  One I/O virtual
	 * range comes back as one segment if the segment size allows.
	 */
	dma_set_max_seg_size(dev, UINT_MAX);
	decon_iommu_check(decon);

	/* configure windows, fb0 memory (may defer: nothing touched so far) */
	ret = decon_acquire_windows(decon);
	if (ret)
		return ret;
	fbinfo = decon->windows[decon->pdata->default_win]->fbinfo;

	/* last thing that can defer */
	ret = decon_f_get_clocks(decon);
	if (ret)
		goto fail_fb;
	ret = decon_f_enable_clocks(decon);
	if (ret)
		goto fail_fb;

	decon->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(decon->pinctrl)) {
		decon_warn("failed to get decon-%d pinctrl\n", decon->id);
		decon->pinctrl = NULL;
	} else {
		decon->decon_te_on = pinctrl_lookup_state(decon->pinctrl, "decon_te_on");
		if (IS_ERR(decon->decon_te_on)) {
			decon_err("failed to get decon_te_on pin state\n");
			decon->decon_te_on = NULL;
		}
		decon->decon_te_off = pinctrl_lookup_state(decon->pinctrl, "decon_te_off");
		if (IS_ERR(decon->decon_te_off)) {
			decon_err("failed to get decon_te_off pin state\n");
			decon->decon_te_off = NULL;
		}
	}

	/* from here on the register helpers find the device */
	decon_f_drvdata = decon;

	decon_log_boot_state(decon);
	decon_f_set_clocks(decon);

	/*
	 * Translation on, while the hardware still reads what the boot
	 * loader gave it (mapped 1:1); see "IOMMU" above.
	 */
	ret = decon_iommu_start(decon);
	if (ret)
		goto fail;

	/* Get IRQ resource and register IRQ, create thread */
	ret = decon_f_register_irq(pdev, decon);
	if (ret)
		goto fail;

	ret = decon_f_create_vsync_thread(decon);
	if (ret)
		goto fail;

	ret = decon_f_create_psr_thread(decon);
	if (ret)
		goto fail_vsync_thread;

	ret = decon_config_eint_for_te(pdev, decon);
	if (ret)
		goto fail_psr_thread;

	/* init work thread for update registers */
	kthread_init_worker(&decon->update_regs_worker);
	decon->update_regs_thread = kthread_run(kthread_worker_fn,
			&decon->update_regs_worker, "decon0");
	if (IS_ERR(decon->update_regs_thread)) {
		ret = PTR_ERR(decon->update_regs_thread);
		decon->update_regs_thread = NULL;
		decon_err("failed to run update_regs thread\n");
		goto fail_psr_thread;
	}
	kthread_init_work(&decon->update_regs_work, decon_update_regs_handler);

	decon->debug_root = debugfs_create_dir("decon", NULL);
	debugfs_create_file("regs", 0400, decon->debug_root, decon,
			    &decon_debug_regs_fops);

	if (decon->pinctrl && decon->decon_te_on) {
		if (pinctrl_select_state(decon->pinctrl, decon->decon_te_on)) {
			decon_err("failed to turn on Decon_TE\n");
			ret = -EIO;
			goto fail_update_thread;
		}
	}

	/* DSIM device will use the decon pointer */
	dsim->decon = (void *)decon;
	panel = &dsim->priv;

	decon_fb_copy_bootfb(decon, fbinfo);

	decon_to_init_param(decon, &p);
	if (decon_reg_init(decon->id, decon->pdata->out_idx, &p) < 0) {
		/*
		 * Running since the boot loader: decon_reg_init() has
		 * rewritten the configuration the boot loader used and
		 * masked the trigger; the panel keeps its picture.
		 */
		decon->handover = true;
		goto decon_init_done;
	}

	/*
	 * Cold start (stock: lcd not on by the boot loader): window 0 black
	 * from its colour map, start, panel init commands and DISPLAY_ON.
	 * fb0 follows below.
	 */
	{
		struct decon_window_regs win_regs;

		memset(&win_regs, 0, sizeof(struct decon_window_regs));
		win_regs.wincon = wincon(0x8, 0xFF, 0xFF, 0xFF, DECON_BLENDING_NONE);
		win_regs.wincon |= WIN_CONTROL_EN_F;
		win_regs.start_pos = win_start_pos(0, 0);
		win_regs.end_pos = win_end_pos(0, 0, fbinfo->var.xres, fbinfo->var.yres);
		win_regs.colormap = 0x000000;
		win_regs.pixel_count = fbinfo->var.xres * fbinfo->var.yres;
		win_regs.whole_w = fbinfo->var.xres;
		win_regs.whole_h = fbinfo->var.yres;
		decon_reg_set_window_control(decon->id, 0, &win_regs, true);
		decon_reg_update_req_window(decon->id, 0);

		decon_to_psr_info(decon, &psr);
		decon_reg_set_int(decon->id, &psr, 1);
		decon_reg_start(decon->id, &psr);

		/* the panel was reset in dsim_probe(): init it, then on */
		panel->state = PANEL_STATE_SUSPENED;
		dsim->req_display_on = true;
		call_panel_ops(dsim, displayon, dsim);
		decon_wait_for_vsync(decon, VSYNC_TIMEOUT_MSEC);
		if (decon_reg_wait_update_done_and_mask(decon->id, &psr, SHADOW_UPDATE_TIMEOUT)
				< 0)
			decon_err("%s: wait_for_update_timeout\n", __func__);
	}

decon_init_done:
	decon->ignore_vsync = false;
	if (!panel->lcdConnected) {
		decon->ignore_vsync = true;
		decon_info("decon does not found panel activate vsync ignore\n");
	} else {
		decon_info("panel id : %x : %x : %x\n", panel->id[0], panel->id[1], panel->id[2]);
	}

	decon->state = DECON_STATE_INIT;
	decon_aod_init(decon);

	device_init_wakeup(decon->dev, true);
	pm_stay_awake(decon->dev);

	/*
	 * Stock stops here and waits for the first unblank and window
	 * configuration from user space.  Go on to "on" and show fb0, so
	 * that the console (and the picture just copied) is on the glass.
	 */
	decon_enable(decon);

	/*
	 * If simple-framebuffer is built as well and has the boot loader's
	 * buffer, it goes now: nothing scans that memory out any more.
	 */
	if (!decon_bootfb_resource(decon, &res))
		aperture_remove_conflicting_devices(res.start, resource_size(&res),
						    "exynos-decon");

	/* register framebuffer */
	ret = register_framebuffer(fbinfo);
	if (ret < 0) {
		decon_err("failed to register framebuffer\n");
		/* fb0's memory is on the glass: stop before it is freed */
		decon_disable(decon);
		pm_relax(decon->dev);
		device_init_wakeup(decon->dev, false);
		goto fail_update_thread;
	}

	platform_set_drvdata(pdev, decon);
	devres_close_group(dev, grp);
	decon_aod_register(decon);

	decon_info("decon%d registered successfully (%s), fb%d\n", decon->id,
		   decon->handover ? "taken over from the boot loader" : "cold start",
		   fbinfo->node);

	return 0;

fail_update_thread:
	debugfs_remove_recursive(decon->debug_root);
	if (decon->update_regs_thread)
		kthread_stop(decon->update_regs_thread);

fail_psr_thread:
	decon_f_destroy_psr_thread(decon);

fail_vsync_thread:
	decon_f_destroy_vsync_thread(decon);

fail:
	/*
	 * The hardware is left as it is (a display taken over from the boot
	 * loader keeps running with its trigger masked).  Interrupts first:
	 * their handlers reach the registers through decon_f_drvdata.
	 * Translation off again: DECON is stopped or still has the boot
	 * loader's addresses.
	 */
	decon_iommu_stop(decon);
	devres_release_group(dev, grp);
	if (decon->fifo_irq_wq)
		destroy_workqueue(decon->fifo_irq_wq);
	dsim->decon = NULL;
	decon_f_drvdata = NULL;
	decon_fb_free_memory(decon);
	framebuffer_release(fbinfo);
	decon_err("decon probe fail");
	return ret;

fail_fb:
	decon_fb_free_memory(decon);
	framebuffer_release(fbinfo);
	return ret;
}

static void decon_shutdown(struct platform_device *pdev)
{
	struct decon_device *decon = platform_get_drvdata(pdev);

	if (!decon)
		return;

	dev_info(decon->dev, "%s + state:%d\n", __func__, decon->state);

	decon->ignore_vsync = true;

	/* Unused DECON state is DECON_STATE_INIT */
	if (decon->state == DECON_STATE_ON || decon_in_aod(decon))
		decon_disable(decon);

	dev_info(decon->dev, "%s -\n", __func__);
}

static const struct of_device_id decon_device_table[] = {
	{ .compatible = "samsung,exynos8890-decon-f" },
	{},
};

static DEFINE_SIMPLE_DEV_PM_OPS(decon_pm_ops, decon_aod_pm_suspend, NULL);

static struct platform_driver decon_driver = {
	.probe		= decon_probe,
	.shutdown	= decon_shutdown,
	.driver = {
		.name	= "exynos8890-decon",
		.of_match_table = decon_device_table,
		.pm = pm_sleep_ptr(&decon_pm_ops),
		.suppress_bind_attrs = true,
	}
};
builtin_platform_driver(decon_driver);

MODULE_AUTHOR("Ayoung Sim <a.sim@samsung.com>");
MODULE_DESCRIPTION("Samsung EXYNOS Soc DECON driver");
MODULE_LICENSE("GPL");
