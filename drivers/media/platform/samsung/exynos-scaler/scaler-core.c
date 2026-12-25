// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Core file for Samsung EXYNOS Scaler driver
 *
 * HERO2: ported from Samsung's 3.18 kernel of the Galaxy S7 (Exynos 8890).
 * The V4L2 mem2mem node is kept as libexynosscaler drives it (Samsung's
 * formats, controls and fractional crop, VIDIOC_S_CROP, the acquire and
 * release fences of V4L2_BUF_FLAG_USE_SYNC). Buffers come through
 * videobuf2-dma-contig and the DMA API (exynos-iommu) instead of
 * videobuf2-ion and Samsung's IOVMM. Not ported: the m2m1shot node,
 * content protection (secure world calls), the sysmmu prefetch buffers,
 * the INT bus QoS request and the bus monitor.
 */

#include <linux/clk.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/sync_file.h>

#include <media/m2m1shot.h>
#include <media/m2m1shot-helper.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-exynos.h>

#include "scaler.h"
#include "scaler-regs.h"

/* /dev/video50 + n, as libexynosscaler opens it (SC_DEV_NODE, SC_NODE) */
#define EXYNOS_VIDEONODE_SCALER(x)	(50 + (x))

int sc_log_level;
module_param_named(sc_log_level, sc_log_level, uint, 0644);

int sc_set_blur;
module_param_named(sc_set_blur, sc_set_blur, uint, 0644);

struct vb2_sc_buffer {
	struct v4l2_m2m_buffer mb;
	/* Signalled when the buffer is done; V4L2_BUF_FLAG_USE_SYNC only */
	struct dma_fence *release_fence;
};

static struct vb2_sc_buffer *to_sc_buffer(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	return container_of(vbuf, struct vb2_sc_buffer, mb.vb);
}

static struct sc_ctx *file_to_sc_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct sc_ctx, fh);
}

static const struct sc_fmt sc_formats[] = {
	{
		.name		= "RGB565",
		.pixelformat	= V4L2_PIX_FMT_RGB565,
		.cfg_val	= SCALER_CFG_FMT_RGB565,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.is_rgb		= 1,
	}, {
		.name		= "RGB1555",
		.pixelformat	= V4L2_PIX_FMT_RGB555X,
		.cfg_val	= SCALER_CFG_FMT_ARGB1555,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.is_rgb		= 1,
	}, {
		.name		= "ARGB4444",
		.pixelformat	= V4L2_PIX_FMT_RGB444,
		.cfg_val	= SCALER_CFG_FMT_ARGB4444,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.is_rgb		= 1,
	}, {	/* swaps of ARGB32 in bytes in half word, half words in word */
		.name		= "RGBA8888",
		.pixelformat	= V4L2_PIX_FMT_RGB32,
		.cfg_val	= SCALER_CFG_FMT_RGBA8888 |
					SCALER_CFG_BYTE_HWORD_SWAP,
		.bitperpixel	= { 32 },
		.num_planes	= 1,
		.num_comp	= 1,
		.is_rgb		= 1,
	}, {
		.name		= "BGRA8888",
		.pixelformat	= V4L2_PIX_FMT_BGR32,
		.cfg_val	= SCALER_CFG_FMT_ARGB8888,
		.bitperpixel	= { 32 },
		.num_planes	= 1,
		.num_comp	= 1,
		.is_rgb		= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous 2-planar, Y/CbCr",
		.pixelformat	= V4L2_PIX_FMT_NV12,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_2P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous 2-planar, Y/CrCb",
		.pixelformat	= V4L2_PIX_FMT_NV21,
		.cfg_val	= SCALER_CFG_FMT_YCRCB420_2P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 non-contiguous 2-planar, Y/CbCr",
		.pixelformat	= V4L2_PIX_FMT_NV12M,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_2P,
		.bitperpixel	= { 8, 4 },
		.num_planes	= 2,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 non-contiguous 2-planar, Y/CrCb",
		.pixelformat	= V4L2_PIX_FMT_NV21M,
		.cfg_val	= SCALER_CFG_FMT_YCRCB420_2P,
		.bitperpixel	= { 8, 4 },
		.num_planes	= 2,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 non-contiguous 2-planar, Y/CbCr, tiled",
		.pixelformat	= V4L2_PIX_FMT_NV12MT_16X16,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_2P |
					SCALER_CFG_TILE_EN,
		.bitperpixel	= { 8, 4 },
		.num_planes	= 2,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous 3-planar, Y/Cb/Cr",
		.pixelformat	= V4L2_PIX_FMT_YUV420,	/* I420 */
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_3P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 3,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YVU 4:2:0 contiguous 3-planar, Y/Cr/Cb",
		.pixelformat	= V4L2_PIX_FMT_YVU420,	/* YV12 */
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_3P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 3,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 non-contiguous 3-planar, Y/Cb/Cr",
		.pixelformat	= V4L2_PIX_FMT_YUV420M,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_3P,
		.bitperpixel	= { 8, 2, 2 },
		.num_planes	= 3,
		.num_comp	= 3,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YVU 4:2:0 non-contiguous 3-planar, Y/Cr/Cb",
		.pixelformat	= V4L2_PIX_FMT_YVU420M,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_3P,
		.bitperpixel	= { 8, 2, 2 },
		.num_planes	= 3,
		.num_comp	= 3,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 packed, YCbYCr",
		.pixelformat	= V4L2_PIX_FMT_YUYV,
		.cfg_val	= SCALER_CFG_FMT_YUYV,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 packed, CbYCrY",
		.pixelformat	= V4L2_PIX_FMT_UYVY,
		.cfg_val	= SCALER_CFG_FMT_UYVY,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 packed, YCrYCb",
		.pixelformat	= V4L2_PIX_FMT_YVYU,
		.cfg_val	= SCALER_CFG_FMT_YVYU,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 1,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 contiguous 2-planar, Y/CbCr",
		.pixelformat	= V4L2_PIX_FMT_NV16,
		.cfg_val	= SCALER_CFG_FMT_YCBCR422_2P,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 contiguous 2-planar, Y/CrCb",
		.pixelformat	= V4L2_PIX_FMT_NV61,
		.cfg_val	= SCALER_CFG_FMT_YCRCB422_2P,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:2 contiguous 3-planar, Y/Cb/Cr",
		.pixelformat	= V4L2_PIX_FMT_YUV422P,
		.cfg_val	= SCALER_CFG_FMT_YCBCR422_3P,
		.bitperpixel	= { 16 },
		.num_planes	= 1,
		.num_comp	= 3,
		.h_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous Y/CbCr",
		.pixelformat	= V4L2_PIX_FMT_NV12N,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_2P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous Y/CbCr 10-bit",
		.pixelformat	= V4L2_PIX_FMT_NV12N_10B,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_2P,
		.bitperpixel	= { 15 },
		.num_planes	= 1,
		.num_comp	= 2,
		.h_shift	= 1,
		.v_shift	= 1,
	}, {
		.name		= "YUV 4:2:0 contiguous 3-planar Y/Cb/Cr",
		.pixelformat	= V4L2_PIX_FMT_YUV420N,
		.cfg_val	= SCALER_CFG_FMT_YCBCR420_3P,
		.bitperpixel	= { 12 },
		.num_planes	= 1,
		.num_comp	= 3,
		.h_shift	= 1,
		.v_shift	= 1,
	},
};

#define SCALE_RATIO_CONST(x, y) (u32)((1048576ULL * (x)) / (y))

#define SCALE_RATIO(x, y)						\
({									\
		u32 ratio;						\
		if (__builtin_constant_p(x) && __builtin_constant_p(y))	{\
			ratio = SCALE_RATIO_CONST(x, y);		\
		} else if ((x) < 2048) {				\
			ratio = (u32)((1048576UL * (x)) / (y));		\
		} else {						\
			unsigned long long dividend = 1048576ULL;	\
			dividend *= x;					\
			do_div(dividend, y);				\
			ratio = (u32)dividend;				\
		}							\
		ratio;							\
})

#define SCALE_RATIO_FRACT(x, y, z) (u32)(((x << 20) + SCALER_FRACT_VAL(y)) / z)

/* must specify in revers order of SCALER_VERSION(xyz) */
static const u32 sc_version_table[][2] = {
	{ 0x80060007, SCALER_VERSION(4, 2, 0) }, /* SC_BI */
	{ 0xA0000013, SCALER_VERSION(4, 0, 1) },
	{ 0xA0000012, SCALER_VERSION(4, 0, 1) },
	{ 0x80050007, SCALER_VERSION(4, 0, 0) }, /* SC_POLY */
	{ 0xA000000B, SCALER_VERSION(3, 0, 2) },
	{ 0xA000000A, SCALER_VERSION(3, 0, 2) },
	{ 0x8000006D, SCALER_VERSION(3, 0, 1) },
	{ 0x80000068, SCALER_VERSION(3, 0, 0) },
	{ 0x8004000C, SCALER_VERSION(2, 2, 0) },
	{ 0x80000008, SCALER_VERSION(2, 1, 1) },
	{ 0x80000048, SCALER_VERSION(2, 1, 0) },
	{ 0x80010000, SCALER_VERSION(2, 0, 1) },
	{ 0x80000047, SCALER_VERSION(2, 0, 0) },
};

static const struct sc_variant sc_variant[] = {
	{
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(4, 2, 0),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 1,
		.prescale		= 0,
		.ratio_20bit		= 1,
		.initphase		= 1,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(4, 0, 1),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 0,
		.prescale		= 0,
		.ratio_20bit		= 1,
		.initphase		= 1,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(4, 0, 0),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 0,
		.prescale		= 0,
		.ratio_20bit		= 0,
		.initphase		= 0,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(3, 0, 0),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(16, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 0,
		.prescale		= 1,
		.ratio_20bit		= 1,
		.initphase		= 1,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(2, 2, 0),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 1,
		.prescale		= 0,
		.ratio_20bit		= 0,
		.initphase		= 0,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.version		= SCALER_VERSION(2, 0, 1),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 0,
		.prescale		= 0,
		.ratio_20bit		= 0,
		.initphase		= 0,
	}, {
		.limit_input = {
			.min_w		= 16,
			.min_h		= 16,
			.max_w		= 8192,
			.max_h		= 8192,
		},
		.limit_output = {
			.min_w		= 4,
			.min_h		= 4,
			.max_w		= 4096,
			.max_h		= 4096,
		},
		.version		= SCALER_VERSION(2, 0, 0),
		.sc_up_max		= SCALE_RATIO_CONST(1, 8),
		.sc_down_min		= SCALE_RATIO_CONST(4, 1),
		.sc_down_swmin		= SCALE_RATIO_CONST(16, 1),
		.blending		= 0,
		.prescale		= 0,
		.ratio_20bit		= 0,
		.initphase		= 0,
	},
};

/* Find the matches format */
static const struct sc_fmt *sc_find_format(struct sc_dev *sc,
						u32 pixfmt, bool output_buf)
{
	const struct sc_fmt *sc_fmt;
	unsigned long i;

	for (i = 0; i < ARRAY_SIZE(sc_formats); ++i) {
		sc_fmt = &sc_formats[i];
		if (sc_fmt->pixelformat == pixfmt) {
			if (!!(sc_fmt->cfg_val & SCALER_CFG_TILE_EN)) {
				/* tile mode is not supported from v3.0.0 */
				if (sc->version >= SCALER_VERSION(3, 0, 0))
					return NULL;
				if (!output_buf)
					return NULL;
			}
			/* bytes swap is not supported under v2.1.0 */
			if (!!(sc_fmt->cfg_val & SCALER_CFG_SWAP_MASK) &&
					(sc->version < SCALER_VERSION(2, 1, 0)))
				return NULL;
			return &sc_formats[i];
		}
	}

	return NULL;
}

static int sc_v4l2_querycap(struct file *file, void *fh,
			     struct v4l2_capability *cap)
{
	strscpy(cap->driver, MODULE_NAME, sizeof(cap->driver));
	strscpy(cap->card, MODULE_NAME, sizeof(cap->card));

	return 0;
}

static int sc_v4l2_enum_fmt_mplane(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	const struct sc_fmt *sc_fmt;

	if (f->index >= ARRAY_SIZE(sc_formats))
		return -EINVAL;

	sc_fmt = &sc_formats[f->index];
	strscpy(f->description, sc_fmt->name, sizeof(f->description));
	f->pixelformat = sc_fmt->pixelformat;

	return 0;
}

static int sc_v4l2_g_fmt_mplane(struct file *file, void *fh,
			  struct v4l2_format *f)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	const struct sc_fmt *sc_fmt;
	struct sc_frame *frame;
	struct v4l2_pix_format_mplane *pixm = &f->fmt.pix_mp;
	int i;

	frame = ctx_get_frame(ctx, f->type);
	if (IS_ERR(frame))
		return PTR_ERR(frame);

	sc_fmt = frame->sc_fmt;

	pixm->width		= frame->width;
	pixm->height		= frame->height;
	pixm->pixelformat	= frame->pixelformat;
	pixm->field		= V4L2_FIELD_NONE;
	pixm->num_planes	= frame->sc_fmt->num_planes;
	pixm->colorspace	= 0;

	for (i = 0; i < pixm->num_planes; ++i) {
		pixm->plane_fmt[i].bytesperline = (pixm->width *
				sc_fmt->bitperpixel[i]) >> 3;
		if (sc_fmt_is_ayv12(sc_fmt->pixelformat)) {
			unsigned int y_size, c_span;
			y_size = pixm->width * pixm->height;
			c_span = ALIGN(pixm->width >> 1, 16);
			pixm->plane_fmt[i].sizeimage =
				y_size + (c_span * pixm->height >> 1) * 2;
		} else {
			pixm->plane_fmt[i].sizeimage =
				pixm->plane_fmt[i].bytesperline * pixm->height;
		}

		v4l2_dbg(1, sc_log_level, &ctx->sc_dev->m2m.v4l2_dev,
				"[%d] plane: bytesperline %d, sizeimage %d\n",
				i, pixm->plane_fmt[i].bytesperline,
				pixm->plane_fmt[i].sizeimage);
	}

	return 0;
}

static int sc_v4l2_try_fmt_mplane(struct file *file, void *fh,
			    struct v4l2_format *f)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	const struct sc_fmt *sc_fmt;
	struct v4l2_pix_format_mplane *pixm = &f->fmt.pix_mp;
	const struct sc_size_limit *limit;
	int i;
	int h_align = 0;
	int w_align = 0;

	if (!V4L2_TYPE_IS_MULTIPLANAR(f->type)) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"not supported v4l2 type\n");
		return -EINVAL;
	}

	sc_fmt = sc_find_format(ctx->sc_dev, f->fmt.pix_mp.pixelformat, V4L2_TYPE_IS_OUTPUT(f->type));
	if (!sc_fmt) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"not supported format type\n");
		return -EINVAL;
	}

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		limit = &ctx->sc_dev->variant->limit_input;
	else
		limit = &ctx->sc_dev->variant->limit_output;

	/*
	 * Y_SPAN - should even in interleaved YCbCr422
	 * C_SPAN - should even in YCbCr420 and YCbCr422
	 */
	if (sc_fmt_is_yuv422(sc_fmt->pixelformat) ||
			sc_fmt_is_yuv420(sc_fmt->pixelformat))
		w_align = 1;

	/* Bound an image to have width and height in limit */
	v4l_bound_align_image(&pixm->width, limit->min_w, limit->max_w,
			w_align, &pixm->height, limit->min_h,
			limit->max_h, h_align, 0);

	pixm->num_planes = sc_fmt->num_planes;
	pixm->colorspace = 0;

	for (i = 0; i < pixm->num_planes; ++i) {
		pixm->plane_fmt[i].bytesperline = (pixm->width *
				sc_fmt->bitperpixel[i]) >> 3;
		if (sc_fmt_is_ayv12(sc_fmt->pixelformat)) {
			unsigned int y_size, c_span;
			y_size = pixm->width * pixm->height;
			c_span = ALIGN(pixm->width >> 1, 16);
			pixm->plane_fmt[i].sizeimage =
				y_size + (c_span * pixm->height >> 1) * 2;
		} else {
			pixm->plane_fmt[i].sizeimage =
				pixm->plane_fmt[i].bytesperline * pixm->height;
		}

		v4l2_dbg(1, sc_log_level, &ctx->sc_dev->m2m.v4l2_dev,
				"[%d] plane: bytesperline %d, sizeimage %d\n",
				i, pixm->plane_fmt[i].bytesperline,
				pixm->plane_fmt[i].sizeimage);
	}

	return 0;
}

static int sc_v4l2_s_fmt_mplane(struct file *file, void *fh,
				 struct v4l2_format *f)

{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	struct sc_frame *frame;
	struct v4l2_pix_format_mplane *pixm = &f->fmt.pix_mp;
	const struct sc_size_limit *limitout =
				&ctx->sc_dev->variant->limit_input;
	const struct sc_size_limit *limitcap =
				&ctx->sc_dev->variant->limit_output;
	int i, ret = 0;

	if (vb2_is_streaming(vq)) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev, "device is busy\n");
		return -EBUSY;
	}

	ret = sc_v4l2_try_fmt_mplane(file, fh, f);
	if (ret < 0)
		return ret;

	frame = ctx_get_frame(ctx, f->type);
	if (IS_ERR(frame))
		return PTR_ERR(frame);

	set_bit(CTX_PARAMS, &ctx->flags);

	frame->sc_fmt = sc_find_format(ctx->sc_dev, f->fmt.pix_mp.pixelformat, V4L2_TYPE_IS_OUTPUT(f->type));
	if (!frame->sc_fmt) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"not supported format values\n");
		return -EINVAL;
	}

	for (i = 0; i < frame->sc_fmt->num_planes; i++)
		frame->bytesused[i] = pixm->plane_fmt[i].sizeimage;

	if (V4L2_TYPE_IS_OUTPUT(f->type) &&
		((pixm->width > limitout->max_w) ||
			 (pixm->height > limitout->max_h))) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"%dx%d of source image is not supported: too large\n",
			pixm->width, pixm->height);
		return -EINVAL;
	}

	if (!V4L2_TYPE_IS_OUTPUT(f->type) &&
		((pixm->width > limitcap->max_w) ||
			 (pixm->height > limitcap->max_h))) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"%dx%d of target image is not supported: too large\n",
			pixm->width, pixm->height);
		return -EINVAL;
	}

	if (V4L2_TYPE_IS_OUTPUT(f->type) &&
		((pixm->width < limitout->min_w) ||
			 (pixm->height < limitout->min_h))) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"%dx%d of source image is not supported: too small\n",
			pixm->width, pixm->height);
		return -EINVAL;
	}

	if (!V4L2_TYPE_IS_OUTPUT(f->type) &&
		((pixm->width < limitcap->min_w) ||
			 (pixm->height < limitcap->min_h))) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"%dx%d of target image is not supported: too small\n",
			pixm->width, pixm->height);
		return -EINVAL;
	}

	if (pixm->flags == V4L2_PIX_FMT_FLAG_PREMUL_ALPHA &&
			ctx->sc_dev->version != SCALER_VERSION(4, 0, 0))
		frame->pre_multi = true;
	else
		frame->pre_multi = false;

	frame->width = pixm->width;
	frame->height = pixm->height;
	frame->pixelformat = pixm->pixelformat;

	frame->crop.width = pixm->width;
	frame->crop.height = pixm->height;

	return 0;
}

/*
 * HERO2: the fences of V4L2_BUF_FLAG_USE_SYNC, which Samsung's videobuf2
 * handled. The acquire fence is waited for before the buffer is queued
 * (Samsung's driver waited in a work item, one second and then ten more,
 * and queued the buffer after a timeout as well). The release fence is
 * signalled when the buffer is returned, with an error if the job failed.
 */
static const char *sc_fence_get_driver_name(struct dma_fence *fence)
{
	return MODULE_NAME;
}

static const char *sc_fence_get_timeline_name(struct dma_fence *fence)
{
	return "scaler";
}

static const struct dma_fence_ops sc_fence_ops = {
	.get_driver_name	= sc_fence_get_driver_name,
	.get_timeline_name	= sc_fence_get_timeline_name,
};

static int sc_wait_acquire_fence(struct sc_ctx *ctx, int fd)
{
	struct dma_fence *fence;
	long ret;

	if (fd < 0)
		return 0;

	fence = sync_file_get_fence(fd);
	if (!fence)
		return -EINVAL;

	ret = dma_fence_wait_timeout(fence, true, 11 * HZ);
	dma_fence_put(fence);
	if (ret == 0)
		dev_warn(ctx->sc_dev->dev, "acquire fence timeout\n");

	return ret < 0 ? ret : 0;
}

static void sc_buf_done(struct vb2_v4l2_buffer *vbuf, enum vb2_buffer_state state)
{
	struct vb2_sc_buffer *svb = to_sc_buffer(&vbuf->vb2_buf);
	struct dma_fence *fence = svb->release_fence;

	svb->release_fence = NULL;
	v4l2_m2m_buf_done(vbuf, state);

	if (fence) {
		if (state != VB2_BUF_STATE_DONE)
			dma_fence_set_error(fence, -EIO);
		dma_fence_signal(fence);
		dma_fence_put(fence);
	}
}

static int sc_v4l2_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	bool output = V4L2_TYPE_IS_OUTPUT(buf->type);
	struct vb2_sc_buffer *svb;
	struct sync_file *sync_file;
	struct dma_fence *fence;
	struct vb2_buffer *vb;
	int fd, ret;

	if (!(buf->flags & V4L2_BUF_FLAG_USE_SYNC))
		return v4l2_m2m_qbuf(file, ctx->m2m_ctx, buf);

	buf->flags &= ~V4L2_BUF_FLAG_USE_SYNC;

	vb = vb2_get_buffer(v4l2_m2m_get_vq(ctx->m2m_ctx, buf->type),
			    buf->index);
	if (!vb)
		return -EINVAL;
	svb = to_sc_buffer(vb);
	if (svb->release_fence)
		return -EBUSY;

	ret = sc_wait_acquire_fence(ctx, buf->reserved);
	if (ret)
		return ret;

	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	if (!fence)
		return -ENOMEM;
	dma_fence_init(fence, &sc_fence_ops, &ctx->fence_lock,
		       ctx->fence_context + output, ++ctx->fence_seqno[output]);

	sync_file = sync_file_create(fence);
	if (!sync_file) {
		ret = -ENOMEM;
		goto err_fence;
	}

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		goto err_file;
	}

	svb->release_fence = fence;
	ret = v4l2_m2m_qbuf(file, ctx->m2m_ctx, buf);
	if (ret) {
		svb->release_fence = NULL;
		put_unused_fd(fd);
		goto err_file;
	}

	fd_install(fd, sync_file->file);
	buf->reserved = fd;

	return 0;

err_file:
	fput(sync_file->file);
err_fence:
	dma_fence_put(fence);
	return ret;
}

/*
 * HERO2: libexynosscaler sets the source and the destination rectangle
 * with VIDIOC_S_CROP on the output and on the capture queue. The V4L2
 * core turns that into a selection; with V4L2_FL_QUIRK_INVERTED_CROP it is
 * the crop rectangle on the output queue and the compose rectangle on the
 * capture queue. The integer and fractional parts are packed as in
 * Samsung's driver (SC_CROP_MAKE_FR_VAL).
 */
static struct sc_frame *sc_sel_frame(struct sc_ctx *ctx,
				     struct v4l2_selection *s, bool *bounds)
{
	bool output = V4L2_TYPE_IS_OUTPUT(s->type);

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_COMPOSE:
		*bounds = false;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		*bounds = true;
		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	return output ? &ctx->s_frame : &ctx->d_frame;
}

static int sc_v4l2_g_selection(struct file *file, void *fh,
			       struct v4l2_selection *s)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	struct sc_frame *frame;
	bool bounds;

	frame = sc_sel_frame(ctx, s, &bounds);
	if (IS_ERR(frame))
		return PTR_ERR(frame);

	if (bounds) {
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = frame->width;
		s->r.height = frame->height;
		return 0;
	}

	s->r.left = SC_CROP_MAKE_FR_VAL(frame->crop.left, ctx->init_phase.yh);
	s->r.top = SC_CROP_MAKE_FR_VAL(frame->crop.top, ctx->init_phase.yv);
	s->r.width = SC_CROP_MAKE_FR_VAL(frame->crop.width, ctx->init_phase.w);
	s->r.height = SC_CROP_MAKE_FR_VAL(frame->crop.height, ctx->init_phase.h);

	return 0;
}

static int sc_get_fract_val(struct v4l2_rect *rect, struct sc_ctx *ctx)
{
	ctx->init_phase.yh = SC_CROP_GET_FR_VAL(rect->left);
	if (ctx->init_phase.yh)
		rect->left &= SC_CROP_INT_MASK;

	ctx->init_phase.yv = SC_CROP_GET_FR_VAL(rect->top);
	if (ctx->init_phase.yv)
		rect->top &= SC_CROP_INT_MASK;

	ctx->init_phase.w = SC_CROP_GET_FR_VAL(rect->width);
	if (ctx->init_phase.w) {
		rect->width &= SC_CROP_INT_MASK;
		rect->width += 1;
	}

	ctx->init_phase.h = SC_CROP_GET_FR_VAL(rect->height);
	if (ctx->init_phase.h) {
		rect->height &= SC_CROP_INT_MASK;
		rect->height += 1;
	}

	if (sc_fmt_is_yuv420(ctx->s_frame.sc_fmt->pixelformat)) {
		ctx->init_phase.ch = ctx->init_phase.yh / 2;
		ctx->init_phase.cv = ctx->init_phase.yv / 2;
	} else {
		ctx->init_phase.ch = ctx->init_phase.yh;
		ctx->init_phase.cv = ctx->init_phase.yv;
	}

	if ((ctx->init_phase.yh || ctx->init_phase.yv || ctx->init_phase.w
			|| ctx->init_phase.h) &&
		(!(sc_fmt_is_yuv420(ctx->s_frame.sc_fmt->pixelformat) ||
		sc_fmt_is_rgb888(ctx->s_frame.sc_fmt->pixelformat)))) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"%s format on real number is not supported",
			ctx->s_frame.sc_fmt->name);
		return -EINVAL;
	}

	v4l2_dbg(1, sc_log_level, &ctx->sc_dev->m2m.v4l2_dev,
				"src crop position (x,y,w,h) =	\
				(%d.%d, %d.%d, %d.%d, %d.%d) %d, %d\n",
				rect->left, ctx->init_phase.yh,
				rect->top, ctx->init_phase.yv,
				rect->width, ctx->init_phase.w,
				rect->height, ctx->init_phase.h,
				ctx->init_phase.ch, ctx->init_phase.cv);
	return 0;
}

static int sc_v4l2_s_selection(struct file *file, void *fh,
			       struct v4l2_selection *s)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	struct sc_dev *sc = ctx->sc_dev;
	struct sc_frame *frame;
	struct v4l2_rect rect = s->r;
	const struct sc_size_limit *limit = NULL;
	int x_align = 0, y_align = 0;
	int w_align = 0;
	int h_align = 0;
	bool bounds;
	int ret = 0;

	frame = sc_sel_frame(ctx, s, &bounds);
	if (IS_ERR(frame))
		return PTR_ERR(frame);
	if (bounds)
		return -EINVAL;

	if (!test_bit(CTX_PARAMS, &ctx->flags)) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"color format is not set\n");
		return -EINVAL;
	}

	if (s->r.left < 0 || s->r.top < 0) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"crop position is negative\n");
		return -EINVAL;
	}

	if (V4L2_TYPE_IS_OUTPUT(s->type)) {
		ret = sc_get_fract_val(&rect, ctx);
		if (ret < 0)
			return ret;
		limit = &sc->variant->limit_input;
		set_bit(CTX_SRC_FMT, &ctx->flags);
	} else {
		limit = &sc->variant->limit_output;
		set_bit(CTX_DST_FMT, &ctx->flags);
	}

	if (sc_fmt_is_yuv422(frame->sc_fmt->pixelformat)) {
		w_align = 1;
	} else if (sc_fmt_is_yuv420(frame->sc_fmt->pixelformat)) {
		w_align = 1;
		h_align = 1;
	}

	/* Bound an image to have crop width and height in limit */
	v4l_bound_align_image(&rect.width, limit->min_w, limit->max_w,
			w_align, &rect.height, limit->min_h,
			limit->max_h, h_align, 0);

	if (V4L2_TYPE_IS_OUTPUT(s->type)) {
		if (sc_fmt_is_yuv422(frame->sc_fmt->pixelformat))
			x_align = 1;
	} else {
		if (sc_fmt_is_yuv422(frame->sc_fmt->pixelformat)) {
			x_align = 1;
		} else if (sc_fmt_is_yuv420(frame->sc_fmt->pixelformat)) {
			x_align = 1;
			y_align = 1;
		}
	}

	/* Bound an image to have crop position in limit */
	v4l_bound_align_image(&rect.left, 0, frame->width - rect.width,
			x_align, &rect.top, 0, frame->height - rect.height,
			y_align, 0);

	if ((rect.height > frame->height) || (rect.top > frame->height) ||
		(rect.width > frame->width) || (rect.left > frame->width)) {
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
			"Out of crop range: (%d,%d,%d,%d) from %dx%d\n",
			rect.left, rect.top, rect.width, rect.height,
			frame->width, frame->height);
		return -EINVAL;
	}

	frame->crop.top = rect.top;
	frame->crop.left = rect.left;
	frame->crop.height = rect.height;
	frame->crop.width = rect.width;

	return 0;
}

static const struct v4l2_ioctl_ops sc_v4l2_ioctl_ops = {
	.vidioc_querycap		= sc_v4l2_querycap,

	.vidioc_enum_fmt_vid_cap	= sc_v4l2_enum_fmt_mplane,
	.vidioc_enum_fmt_vid_out	= sc_v4l2_enum_fmt_mplane,

	.vidioc_g_fmt_vid_cap_mplane	= sc_v4l2_g_fmt_mplane,
	.vidioc_g_fmt_vid_out_mplane	= sc_v4l2_g_fmt_mplane,

	.vidioc_try_fmt_vid_cap_mplane	= sc_v4l2_try_fmt_mplane,
	.vidioc_try_fmt_vid_out_mplane	= sc_v4l2_try_fmt_mplane,

	.vidioc_s_fmt_vid_cap_mplane	= sc_v4l2_s_fmt_mplane,
	.vidioc_s_fmt_vid_out_mplane	= sc_v4l2_s_fmt_mplane,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_qbuf			= sc_v4l2_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_g_selection		= sc_v4l2_g_selection,
	.vidioc_s_selection		= sc_v4l2_s_selection,
};

static void sc_calc_intbufsize(struct sc_dev *sc, struct sc_int_frame *int_frame)
{
	struct sc_frame *frame = &int_frame->frame;
	unsigned int pixsize, bytesize;

	pixsize = frame->width * frame->height;
	bytesize = (pixsize * frame->sc_fmt->bitperpixel[0]) >> 3;

	switch (frame->sc_fmt->num_comp) {
	case 1:
		frame->addr.ysize = bytesize;
		break;
	case 2:
		if (frame->sc_fmt->num_planes == 1) {
			frame->addr.ysize = pixsize;
			frame->addr.cbsize = bytesize - pixsize;
		} else if (frame->sc_fmt->num_planes == 2) {
			frame->addr.ysize =
				(pixsize * frame->sc_fmt->bitperpixel[0]) / 8;
			frame->addr.cbsize =
				(pixsize * frame->sc_fmt->bitperpixel[1]) / 8;
		}
		break;
	case 3:
		if (frame->sc_fmt->num_planes == 1) {
			if (sc_fmt_is_ayv12(frame->sc_fmt->pixelformat)) {
				unsigned int c_span;
				c_span = ALIGN(frame->width >> 1, 16);
				frame->addr.ysize = pixsize;
				frame->addr.cbsize = c_span * (frame->height >> 1);
				frame->addr.crsize = frame->addr.cbsize;
			} else {
				frame->addr.ysize = pixsize;
				frame->addr.cbsize = (bytesize - pixsize) / 2;
				frame->addr.crsize = frame->addr.cbsize;
			}
		} else if (frame->sc_fmt->num_planes == 3) {
			frame->addr.ysize =
				(pixsize * frame->sc_fmt->bitperpixel[0]) / 8;
			frame->addr.cbsize =
				(pixsize * frame->sc_fmt->bitperpixel[1]) / 8;
			frame->addr.crsize =
				(pixsize * frame->sc_fmt->bitperpixel[2]) / 8;
		} else {
			dev_err(sc->dev, "Please check the num of comp\n");
		}

		break;
	default:
		break;
	}

	memcpy(&int_frame->src_addr, &frame->addr, sizeof(int_frame->src_addr));
	memcpy(&int_frame->dst_addr, &frame->addr, sizeof(int_frame->dst_addr));
}

static void free_intermediate_frame(struct sc_ctx *ctx)
{
	struct sc_int_frame *i_frame = ctx->i_frame;
	dma_addr_t *addr[3];
	int i;

	if (!i_frame)
		return;

	addr[0] = &i_frame->src_addr.y;
	addr[1] = &i_frame->src_addr.cb;
	addr[2] = &i_frame->src_addr.cr;
	for (i = 0; i < 3; i++) {
		if (i_frame->cpu[i])
			dma_free_attrs(ctx->sc_dev->dev, i_frame->size[i],
				       i_frame->cpu[i], *addr[i],
				       DMA_ATTR_NO_KERNEL_MAPPING);
		i_frame->cpu[i] = NULL;
	}

	memset(&i_frame->src_addr, 0, sizeof(i_frame->src_addr));
	memset(&i_frame->dst_addr, 0, sizeof(i_frame->dst_addr));
}

static void destroy_intermediate_frame(struct sc_ctx *ctx)
{
	if (ctx->i_frame) {
		free_intermediate_frame(ctx);
		kfree(ctx->i_frame);
		ctx->i_frame = NULL;
		clear_bit(CTX_INT_FRAME, &ctx->flags);
	}
}

static bool initialize_initermediate_frame(struct sc_ctx *ctx)
{
	struct sc_int_frame *i_frame = ctx->i_frame;
	struct sc_frame *frame = &i_frame->frame;
	struct sc_dev *sc = ctx->sc_dev;
	unsigned int sizes[3];
	dma_addr_t *addr[3];
	dma_addr_t dma;
	int i;

	frame->crop.top = 0;
	frame->crop.left = 0;
	frame->width = frame->crop.width;
	frame->height = frame->crop.height;

	/*
	 * Check if intermeidate frame is already initialized by a previous
	 * frame. If it is already initialized, intermediate buffer is no longer
	 * needed to be initialized because image setting is never changed
	 * while streaming continues.
	 */
	if (i_frame->cpu[0])
		return true;

	sc_calc_intbufsize(sc, i_frame);

	sizes[0] = frame->addr.ysize;
	sizes[1] = frame->addr.cbsize;
	sizes[2] = frame->addr.crsize;
	addr[0] = &frame->addr.y;
	addr[1] = &frame->addr.cb;
	addr[2] = &frame->addr.cr;

	for (i = 0; i < 3; i++) {
		if (!sizes[i])
			continue;

		i_frame->size[i] = sizes[i];
		i_frame->cpu[i] = dma_alloc_attrs(sc->dev, sizes[i], &dma,
						  GFP_KERNEL,
						  DMA_ATTR_NO_KERNEL_MAPPING);
		if (!i_frame->cpu[i]) {
			dev_err(sc->dev,
				"Failed to allocate intermediate buffer %d\n", i);
			free_intermediate_frame(ctx);
			return false;
		}
		*addr[i] = dma;
	}

	i_frame->src_addr.y = frame->addr.y;
	i_frame->src_addr.cb = frame->addr.cb;
	i_frame->src_addr.cr = frame->addr.cr;
	i_frame->dst_addr = i_frame->src_addr;

	return true;
}

static bool allocate_intermediate_frame(struct sc_ctx *ctx)
{
	if (ctx->i_frame == NULL) {
		ctx->i_frame = kzalloc(sizeof(*ctx->i_frame), GFP_KERNEL);
		if (ctx->i_frame == NULL) {
			dev_err(ctx->sc_dev->dev,
				"Failed to allocate intermediate frame\n");
			return false;
		}
	}

	return true;
}

/* Zoom-out range: (x1/4, x1/16] */
static int sc_prepare_2nd_scaling(struct sc_ctx *ctx,
				  __s32 src_width, __s32 src_height,
				  unsigned int *h_ratio, unsigned int *v_ratio)
{
	struct sc_dev *sc = ctx->sc_dev;
	struct v4l2_rect crop = ctx->d_frame.crop;
	const struct sc_size_limit *limit;
	unsigned int halign = 0, walign = 0;
	__u32 pixfmt;
	const struct sc_fmt *target_fmt = ctx->d_frame.sc_fmt;

	if (!allocate_intermediate_frame(ctx))
		return -ENOMEM;

	limit = &sc->variant->limit_input;
	if (*v_ratio > SCALE_RATIO_CONST(4, 1))
		crop.height = ((src_height + 7) / 8) * 2;

	if (crop.height < limit->min_h)
		crop.height = limit->min_h;

	if (*h_ratio > SCALE_RATIO_CONST(4, 1))
		crop.width = ((src_width + 7) / 8) * 2;

	if (crop.width < limit->min_w)
		crop.width = limit->min_w;

	pixfmt = target_fmt->pixelformat;

	if (sc_fmt_is_yuv422(pixfmt)) {
		walign = 1;
	} else if (sc_fmt_is_yuv420(pixfmt)) {
		walign = 1;
		halign = 1;
	}

	limit = &sc->variant->limit_output;
	v4l_bound_align_image(&crop.width, limit->min_w, limit->max_w,
			walign, &crop.height, limit->min_h,
			limit->max_h, halign, 0);

	*h_ratio = SCALE_RATIO(src_width, crop.width);
	*v_ratio = SCALE_RATIO(src_height, crop.height);

	if ((ctx->i_frame->frame.sc_fmt != ctx->d_frame.sc_fmt) ||
			memcmp(&crop, &ctx->i_frame->frame.crop, sizeof(crop))) {
		memcpy(&ctx->i_frame->frame, &ctx->d_frame,
				sizeof(ctx->d_frame));
		memcpy(&ctx->i_frame->frame.crop, &crop, sizeof(crop));
		free_intermediate_frame(ctx);
		if (!initialize_initermediate_frame(ctx)) {
			free_intermediate_frame(ctx);
			return -ENOMEM;
		}
	}
	return 0;
}

static struct sc_dnoise_filter sc_filter_tab[4] = {
	{SC_FT_240,   426,  240},
	{SC_FT_480,   854,  480},
	{SC_FT_720,  1280,  720},
	{SC_FT_1080, 1920, 1080},
};

static int sc_find_filter_size(struct sc_ctx *ctx)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(sc_filter_tab); i++) {
		if (sc_filter_tab[i].strength == ctx->dnoise_ft.strength) {
			if (ctx->s_frame.width >= ctx->s_frame.height) {
				ctx->dnoise_ft.w = sc_filter_tab[i].w;
				ctx->dnoise_ft.h = sc_filter_tab[i].h;
			} else {
				ctx->dnoise_ft.w = sc_filter_tab[i].h;
				ctx->dnoise_ft.h = sc_filter_tab[i].w;
			}
			break;
		}
	}

	if (i == ARRAY_SIZE(sc_filter_tab)) {
		dev_err(ctx->sc_dev->dev,
			"%s: can't find filter size\n", __func__);
		return -EINVAL;
	}

	if (ctx->s_frame.crop.width < ctx->dnoise_ft.w ||
			ctx->s_frame.crop.height < ctx->dnoise_ft.h) {
		dev_err(ctx->sc_dev->dev,
			"%s: filter is over source size.(%dx%d -> %dx%d)\n",
			__func__, ctx->s_frame.crop.width,
			ctx->s_frame.crop.height, ctx->dnoise_ft.w,
			ctx->dnoise_ft.h);
		return -EINVAL;
	}
	return 0;
}

static int sc_prepare_denoise_filter(struct sc_ctx *ctx)
{
	unsigned int sc_down_min = ctx->sc_dev->variant->sc_down_min;

	if (ctx->dnoise_ft.strength <= SC_FT_BLUR)
		return 0;

	if (sc_find_filter_size(ctx))
		return -EINVAL;

	if (!allocate_intermediate_frame(ctx))
		return -ENOMEM;

	memcpy(&ctx->i_frame->frame, &ctx->d_frame, sizeof(ctx->d_frame));
	ctx->i_frame->frame.crop.width = ctx->dnoise_ft.w;
	ctx->i_frame->frame.crop.height = ctx->dnoise_ft.h;

	free_intermediate_frame(ctx);
	if (!initialize_initermediate_frame(ctx)) {
		free_intermediate_frame(ctx);
		dev_err(ctx->sc_dev->dev,
			"%s: failed to initialize int_frame\n", __func__);
		return -ENOMEM;
	}

	ctx->h_ratio = SCALE_RATIO(ctx->s_frame.crop.width, ctx->dnoise_ft.w);
	ctx->v_ratio = SCALE_RATIO(ctx->s_frame.crop.height, ctx->dnoise_ft.h);

	if ((ctx->h_ratio > sc_down_min) ||
			(ctx->h_ratio < ctx->sc_dev->variant->sc_up_max)) {
		dev_err(ctx->sc_dev->dev,
			"filter can't support width scaling(%d -> %d)\n",
			ctx->s_frame.crop.width, ctx->dnoise_ft.w);
		goto err_ft;
	}

	if ((ctx->v_ratio > sc_down_min) ||
			(ctx->v_ratio < ctx->sc_dev->variant->sc_up_max)) {
		dev_err(ctx->sc_dev->dev,
			"filter can't support height scaling(%d -> %d)\n",
			ctx->s_frame.crop.height, ctx->dnoise_ft.h);
		goto err_ft;
	}

	if (ctx->sc_dev->variant->prescale) {
		BUG_ON(sc_down_min != SCALE_RATIO_CONST(16, 1));

		if (ctx->h_ratio > SCALE_RATIO_CONST(8, 1))
			ctx->pre_h_ratio = 2;
		else if (ctx->h_ratio > SCALE_RATIO_CONST(4, 1))
			ctx->pre_h_ratio = 1;
		else
			ctx->pre_h_ratio = 0;

		if (ctx->v_ratio > SCALE_RATIO_CONST(8, 1))
			ctx->pre_v_ratio = 2;
		else if (ctx->v_ratio > SCALE_RATIO_CONST(4, 1))
			ctx->pre_v_ratio = 1;
		else
			ctx->pre_v_ratio = 0;

		if (ctx->pre_h_ratio || ctx->pre_v_ratio) {
			if (!IS_ALIGNED(ctx->s_frame.crop.width,
					1 << (ctx->pre_h_ratio +
					ctx->s_frame.sc_fmt->h_shift))) {
				dev_err(ctx->sc_dev->dev,
			"filter can't support not-aligned source(%d -> %d)\n",
			ctx->s_frame.crop.width, ctx->dnoise_ft.w);
				goto err_ft;
			} else if (!IS_ALIGNED(ctx->s_frame.crop.height,
					1 << (ctx->pre_v_ratio +
					ctx->s_frame.sc_fmt->v_shift))) {
				dev_err(ctx->sc_dev->dev,
			"filter can't support not-aligned source(%d -> %d)\n",
			ctx->s_frame.crop.height, ctx->dnoise_ft.h);
				goto err_ft;
			} else {
				ctx->h_ratio >>= ctx->pre_h_ratio;
				ctx->v_ratio >>= ctx->pre_v_ratio;
			}
		}
	}

	return 0;

err_ft:
	free_intermediate_frame(ctx);
	return -EINVAL;
}

static int sc_find_scaling_ratio(struct sc_ctx *ctx)
{
	__s32 src_width, src_height;
	unsigned int h_ratio, v_ratio;
	struct sc_dev *sc = ctx->sc_dev;
	unsigned int sc_down_min = sc->variant->sc_down_min;

	if ((ctx->s_frame.crop.width == 0) ||
			(ctx->d_frame.crop.width == 0))
		return 0; /* s_fmt is not complete */

	src_width = ctx->s_frame.crop.width;
	src_height = ctx->s_frame.crop.height;
	if (!!(ctx->flip_rot_cfg & SCALER_ROT_90))
		swap(src_width, src_height);

	h_ratio = SCALE_RATIO(src_width, ctx->d_frame.crop.width);
	v_ratio = SCALE_RATIO(src_height, ctx->d_frame.crop.height);

	/*
	 * If the source crop width or height is fractional value
	 * calculate scaling ratio including it and calculate with original
	 * crop.width and crop.height value because they were rounded up.
	 */
	if (ctx->init_phase.w)
		h_ratio = SCALE_RATIO_FRACT((src_width - 1), ctx->init_phase.w,
				ctx->d_frame.crop.width);
	if (ctx->init_phase.h)
		v_ratio = SCALE_RATIO_FRACT((src_height - 1), ctx->init_phase.h,
				ctx->d_frame.crop.height);
	sc_dbg("Scaling ratio h_ratio %d, v_ratio %d\n", h_ratio, v_ratio);

	if ((h_ratio > sc->variant->sc_down_swmin) ||
			(h_ratio < sc->variant->sc_up_max)) {
		dev_err(sc->dev, "Width scaling is out of range(%d -> %d)\n",
			src_width, ctx->d_frame.crop.width);
		return -EINVAL;
	}

	if ((v_ratio > sc->variant->sc_down_swmin) ||
			(v_ratio < sc->variant->sc_up_max)) {
		dev_err(sc->dev, "Height scaling is out of range(%d -> %d)\n",
			src_height, ctx->d_frame.crop.height);
		return -EINVAL;
	}

	if (sc->variant->prescale) {
		BUG_ON(sc_down_min != SCALE_RATIO_CONST(16, 1));

		if (h_ratio > SCALE_RATIO_CONST(8, 1)) {
			ctx->pre_h_ratio = 2;
		} else if (h_ratio > SCALE_RATIO_CONST(4, 1)) {
			ctx->pre_h_ratio = 1;
		} else {
			ctx->pre_h_ratio = 0;
		}

		if (v_ratio > SCALE_RATIO_CONST(8, 1)) {
			ctx->pre_v_ratio = 2;
		} else if (v_ratio > SCALE_RATIO_CONST(4, 1)) {
			ctx->pre_v_ratio = 1;
		} else {
			ctx->pre_v_ratio = 0;
		}

		/*
		 * If the source image resolution violates the constraints of
		 * pre-scaler, then performs poly-phase scaling twice
		 */
		if (ctx->pre_h_ratio || ctx->pre_v_ratio) {
			if (!IS_ALIGNED(src_width, 1 << (ctx->pre_h_ratio +
					ctx->s_frame.sc_fmt->h_shift)) ||
				!IS_ALIGNED(src_height, 1 << (ctx->pre_v_ratio +
					ctx->s_frame.sc_fmt->v_shift))) {
				sc_down_min = SCALE_RATIO_CONST(4, 1);
				ctx->pre_h_ratio = 0;
				ctx->pre_v_ratio = 0;
			} else {
				h_ratio >>= ctx->pre_h_ratio;
				v_ratio >>= ctx->pre_v_ratio;
			}
		}

		if (sc_down_min == SCALE_RATIO_CONST(4, 1)) {
			dev_info(sc->dev,
			"%s: Prepared 2nd polyphase scaler (%dx%d->%dx%d)\n",
			__func__,
			ctx->s_frame.crop.width, ctx->s_frame.crop.height,
			ctx->d_frame.crop.width, ctx->d_frame.crop.height);
		}
	}

	if ((ctx->cp_enabled) && (h_ratio > sc_down_min)) {
		dev_err(sc->dev, "Out of width range on protect(%d->%d)\n",
				src_width, ctx->d_frame.crop.width);
		return -EINVAL;
	}
	if ((ctx->cp_enabled) && (v_ratio > sc_down_min)) {
		dev_err(sc->dev, "Out of height range on protect(%d->%d)\n",
				src_height, ctx->d_frame.crop.height);
		return -EINVAL;
	}

	if ((h_ratio > sc_down_min) || (v_ratio > sc_down_min)) {
		int ret;

		ret = sc_prepare_2nd_scaling(ctx, src_width, src_height,
						&h_ratio, &v_ratio);
		if (ret)
			return ret;
	} else {
		destroy_intermediate_frame(ctx);
	}

	ctx->h_ratio = h_ratio;
	ctx->v_ratio = v_ratio;

	return 0;
}

static int sc_vb2_queue_setup(struct vb2_queue *vq,
		unsigned int *num_buffers, unsigned int *num_planes,
		unsigned int sizes[], struct device *alloc_devs[])
{
	struct sc_ctx *ctx = vb2_get_drv_priv(vq);
	struct sc_frame *frame;
	int ret;
	int i;

	frame = ctx_get_frame(ctx, vq->type);
	if (IS_ERR(frame))
		return PTR_ERR(frame);

	if (*num_planes) {
		if (*num_planes != frame->sc_fmt->num_planes)
			return -EINVAL;
		for (i = 0; i < frame->sc_fmt->num_planes; i++)
			if (sizes[i] < frame->bytesused[i])
				return -EINVAL;
	} else {
		/* Get number of planes from format_list in driver */
		*num_planes = frame->sc_fmt->num_planes;
		for (i = 0; i < frame->sc_fmt->num_planes; i++)
			sizes[i] = frame->bytesused[i];
	}

	ret = sc_find_scaling_ratio(ctx);
	if (ret)
		return ret;

	return sc_prepare_denoise_filter(ctx);
}

static int sc_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct sc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct sc_frame *frame;
	int i;

	frame = ctx_get_frame(ctx, vb->vb2_queue->type);
	if (IS_ERR(frame))
		return PTR_ERR(frame);

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		for (i = 0; i < frame->sc_fmt->num_planes; i++)
			vb2_set_plane_payload(vb, i, frame->bytesused[i]);
	}

	vb2_exynos_sync_for_device(vb);

	return 0;
}

static void sc_vb2_buf_finish(struct vb2_buffer *vb)
{
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_exynos_sync_for_cpu(vb);
}

static void sc_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct sc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int sc_vb2_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct sc_ctx *ctx = vb2_get_drv_priv(vq);
	set_bit(CTX_STREAMING, &ctx->flags);

	return 0;
}

/* No job of the context runs here: v4l2-mem2mem has cancelled it */
static void sc_vb2_stop_streaming(struct vb2_queue *vq)
{
	struct sc_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		if (!vbuf)
			break;
		sc_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	clear_bit(CTX_STREAMING, &ctx->flags);
}

static const struct vb2_ops sc_vb2_ops = {
	.queue_setup		= sc_vb2_queue_setup,
	.buf_prepare		= sc_vb2_buf_prepare,
	.buf_finish		= sc_vb2_buf_finish,
	.buf_queue		= sc_vb2_buf_queue,
	.start_streaming	= sc_vb2_start_streaming,
	.stop_streaming		= sc_vb2_stop_streaming,
};

/*
 * HERO2: both queues are mapped for reading and writing. The direction
 * becomes the permission of the IOMMU mapping (exynos-iommu gives a v5+
 * sysmmu read-only or write-only pages), and the scaler reads the
 * destination when it blends (as exynos-mfc does, s5p_mfc_mem.c).
 */
static int queue_init(void *priv, struct vb2_queue *src_vq,
		      struct vb2_queue *dst_vq)
{
	struct sc_ctx *ctx = priv;
	int ret;

	memset(src_vq, 0, sizeof(*src_vq));
	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	src_vq->ops = &sc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct vb2_sc_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->bidirectional = 1;
	src_vq->lock = &ctx->sc_dev->lock;
	src_vq->dev = ctx->sc_dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	memset(dst_vq, 0, sizeof(*dst_vq));
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	dst_vq->ops = &sc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct vb2_sc_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->bidirectional = 1;
	dst_vq->lock = &ctx->sc_dev->lock;
	dst_vq->dev = ctx->sc_dev->dev;

	return vb2_queue_init(dst_vq);
}

static bool sc_configure_rotation_degree(struct sc_ctx *ctx, int degree)
{
	ctx->flip_rot_cfg &= ~SCALER_ROT_MASK;

	/*
	 * we expect that the direction of rotation is clockwise
	 * but the Scaler does in counter clockwise.
	 * Since the GScaler doest that in clockwise,
	 * the following makes the direction of rotation by the Scaler
	 * clockwise.
	 */
	if (degree == 270) {
		ctx->flip_rot_cfg |= SCALER_ROT_90;
	} else if (degree == 180) {
		ctx->flip_rot_cfg |= SCALER_ROT_180;
	} else if (degree == 90) {
		ctx->flip_rot_cfg |= SCALER_ROT_270;
	} else if (degree != 0) {
		dev_err(ctx->sc_dev->dev,
			"%s: Rotation of %d is not supported\n",
			__func__, degree);
		return false;
	}

	return true;
}

static int sc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc_ctx *ctx;
	int ret = 0;

	sc_dbg("ctrl ID:%d, value:%d\n", ctrl->id, ctrl->val);
	ctx = container_of(ctrl->handler, struct sc_ctx, ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_VFLIP:
		if (ctrl->val)
			ctx->flip_rot_cfg |= SCALER_FLIP_X_EN;
		else
			ctx->flip_rot_cfg &= ~SCALER_FLIP_X_EN;
		break;
	case V4L2_CID_HFLIP:
		if (ctrl->val)
			ctx->flip_rot_cfg |= SCALER_FLIP_Y_EN;
		else
			ctx->flip_rot_cfg &= ~SCALER_FLIP_Y_EN;
		break;
	case V4L2_CID_ROTATE:
		if (!sc_configure_rotation_degree(ctx, ctrl->val))
			return -EINVAL;
		break;
	case V4L2_CID_GLOBAL_ALPHA:
		ctx->g_alpha = ctrl->val;
		break;
	case V4L2_CID_2D_BLEND_OP:
		if (!ctx->sc_dev->variant->blending && (ctrl->val > 0)) {
			dev_err(ctx->sc_dev->dev,
				"%s: blending is not supported from v2.2.0\n",
				__func__);
			return -EINVAL;
		}
		ctx->bl_op = ctrl->val;
		break;
	case V4L2_CID_2D_FMT_PREMULTI:
		ctx->pre_multi = ctrl->val;
		break;
	case V4L2_CID_2D_DITH:
		ctx->dith = ctrl->val;
		break;
	case V4L2_CID_CSC_EQ:
		ctx->csc.csc_eq = ctrl->val;
		break;
	case V4L2_CID_CSC_RANGE:
		ctx->csc.csc_range = ctrl->val;
		break;
	case V4L2_CID_CONTENT_PROTECTION:
		/* HERO2: the secure world calls are not ported */
		if (ctrl->val) {
			dev_err(ctx->sc_dev->dev,
				"content protection is not supported\n");
			return -EINVAL;
		}
		ctx->cp_enabled = false;
		break;
	case SC_CID_DNOISE_FT:
		ctx->dnoise_ft.strength = ctrl->val;
		break;
	}

	return ret;
}

static const struct v4l2_ctrl_ops sc_ctrl_ops = {
	.s_ctrl = sc_s_ctrl,
};

static const struct v4l2_ctrl_config sc_custom_ctrl[] = {
	{
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_GLOBAL_ALPHA,
		.name = "Set constant src alpha",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = 0,
		.max = 255,
		.def = 255,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_2D_BLEND_OP,
		.name = "set blend op",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = 0,
		.max = BL_OP_ADD,
		.def = 0,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_2D_DITH,
		.name = "set dithering",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = false,
		.max = true,
		.def = false,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_2D_FMT_PREMULTI,
		.name = "set pre-multiplied format",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = false,
		.max = true,
		.def = false,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_CSC_EQ,
		.name = "Set CSC equation",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min =  V4L2_COLORSPACE_DEFAULT,
		.max = V4L2_COLORSPACE_DCI_P3,
		.def = V4L2_COLORSPACE_DEFAULT,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_CSC_RANGE,
		.name = "Set CSC range",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = SC_CSC_NARROW,
		.max = SC_CSC_WIDE,
		.def = SC_CSC_NARROW,
	}, {
		.ops = &sc_ctrl_ops,
		.id = V4L2_CID_CONTENT_PROTECTION,
		.name = "Enable contents protection",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.flags = V4L2_CTRL_FLAG_SLIDER,
		.step = 1,
		.min = 0,
		.max = 1,
		.def = 0,
	}, {
		.ops = &sc_ctrl_ops,
		.id = SC_CID_DNOISE_FT,
		.name = "Enable denoising filter",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.step = 1,
		.min = 0,
		.max = SC_FT_MAX,
		.def = 0,
	}
};

static int sc_add_ctrls(struct sc_ctx *ctx)
{
	unsigned long i;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, SC_MAX_CTRL_NUM);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sc_ctrl_ops,
			V4L2_CID_VFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sc_ctrl_ops,
			V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sc_ctrl_ops,
			V4L2_CID_ROTATE, 0, 270, 90, 0);

	for (i = 0; i < ARRAY_SIZE(sc_custom_ctrl); i++)
		v4l2_ctrl_new_custom(&ctx->ctrl_handler,
				&sc_custom_ctrl[i], NULL);
	if (ctx->ctrl_handler.error) {
		int err = ctx->ctrl_handler.error;
		v4l2_err(&ctx->sc_dev->m2m.v4l2_dev,
				"v4l2_ctrl_handler_init failed %d\n", err);
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return err;
	}

	v4l2_ctrl_handler_setup(&ctx->ctrl_handler);

	return 0;
}

/*
 * HERO2: the device is resumed (with its sysmmu, a runtime PM supplier)
 * while it is open, and the clocks are prepared; a job only enables and
 * disables them, as in Samsung's driver.
 */
static int sc_clk_enable(struct sc_dev *sc)
{
	int ret;

	ret = clk_enable(sc->pclk);
	if (ret) {
		dev_err(sc->dev, "%s: Failed to enable PCLK (err %d)\n",
			__func__, ret);
		return ret;
	}

	ret = clk_enable(sc->aclk);
	if (ret) {
		dev_err(sc->dev, "%s: Failed to enable ACLK (err %d)\n",
			__func__, ret);
		clk_disable(sc->pclk);
	}

	return ret;
}

static void sc_clk_disable(struct sc_dev *sc)
{
	sc_clear_aux_power_cfg(sc);

	clk_disable(sc->aclk);
	clk_disable(sc->pclk);
}

static int sc_open(struct file *file)
{
	struct sc_dev *sc = video_drvdata(file);
	struct sc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->context_type = SC_CTX_V4L2_TYPE;
	INIT_LIST_HEAD(&ctx->node);
	ctx->sc_dev = sc;
	spin_lock_init(&ctx->fence_lock);
	ctx->fence_context = dma_fence_context_alloc(2);

	v4l2_fh_init(&ctx->fh, sc->m2m.vfd);
	ret = sc_add_ctrls(ctx);
	if (ret)
		goto err_fh;

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;

	/* Default color format */
	ctx->s_frame.sc_fmt = &sc_formats[0];
	ctx->d_frame.sc_fmt = &sc_formats[0];

	ret = pm_runtime_resume_and_get(sc->dev);
	if (ret < 0)
		goto err_ctrls;

	ret = clk_prepare(sc->pclk);
	if (ret)
		goto err_pm;

	ret = clk_prepare(sc->aclk);
	if (ret)
		goto err_pclk;

	/* Setup the device context for mem2mem mode. */
	ctx->m2m_ctx = v4l2_m2m_ctx_init(sc->m2m.m2m_dev, ctx, queue_init);
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		goto err_aclk;
	}
	ctx->fh.m2m_ctx = ctx->m2m_ctx;

	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_aclk:
	clk_unprepare(sc->aclk);
err_pclk:
	clk_unprepare(sc->pclk);
err_pm:
	pm_runtime_put(sc->dev);
err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return ret;
}

static int sc_release(struct file *file)
{
	struct sc_ctx *ctx = file_to_sc_ctx(file);
	struct sc_dev *sc = ctx->sc_dev;

	mutex_lock(&sc->lock);
	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	mutex_unlock(&sc->lock);

	destroy_intermediate_frame(ctx);

	clk_unprepare(sc->aclk);
	clk_unprepare(sc->pclk);
	pm_runtime_put(sc->dev);

	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations sc_v4l2_fops = {
	.owner		= THIS_MODULE,
	.open		= sc_open,
	.release	= sc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* Returns the buffers of a job (sc->slock held) */
static void sc_end_job(struct sc_dev *sc, struct sc_ctx *ctx,
		       enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src_vb, *dst_vb;

	clear_bit(CTX_RUN, &ctx->flags);

	/* the buffers of a m2m1shot task are released by its ioctl */
	if (ctx->context_type != SC_CTX_V4L2_TYPE)
		return;

	src_vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
	if (src_vb)
		sc_buf_done(src_vb, state);
	if (dst_vb)
		sc_buf_done(dst_vb, state);
}

/* Takes the running job off the hardware (sc->slock held) */
static struct sc_ctx *sc_take_job(struct sc_dev *sc)
{
	struct sc_ctx *ctx = sc->current_ctx;

	if (ctx) {
		sc->current_ctx = NULL;
		sc_clk_disable(sc);
		clear_bit(DEV_RUN, &sc->state);
		wake_up(&sc->wait);
	}

	return ctx;
}

/* Tells the node of @ctx that its job is over (sc->slock not held) */
static void sc_job_finish(struct sc_dev *sc, struct sc_ctx *ctx, bool success)
{
	if (ctx->context_type == SC_CTX_V4L2_TYPE)
		v4l2_m2m_job_finish(sc->m2m.m2m_dev, ctx->m2m_ctx);
	else
		m2m1shot_task_finish(sc->m21dev,
				     m2m1shot_get_current_task(sc->m21dev),
				     success);
}

static int sc_run_job(struct sc_dev *sc, struct sc_ctx *ctx);

/*
 * Starts the first waiting job if the hardware is idle (sc->slock held).
 * Returns the context whose job could not start, with its job ended, or
 * NULL.
 */
static struct sc_ctx *sc_run_next_job(struct sc_dev *sc)
{
	struct sc_ctx *ctx;
	int ret;

	if (sc->current_ctx || list_empty(&sc->context_list))
		return NULL;

	ctx = list_first_entry(&sc->context_list, struct sc_ctx, node);
	list_del_init(&ctx->node);

	if (test_bit(DEV_SUSPEND, &sc->state))
		ret = -EAGAIN;
	else
		ret = sc_run_job(sc, ctx);
	if (!ret)
		return NULL;

	dev_err(sc->dev, "job not started (%d)\n", ret);
	sc_end_job(sc, ctx, VB2_BUF_STATE_ERROR);

	return ctx;
}

/*
 * The V4L2 node and the m2m1shot node share the hardware, as in Samsung's
 * driver: a job waits in sc->context_list, and the jobs run one at a time
 * in the order they came. Queues the job of @ctx (unless NULL) and starts
 * jobs until one runs or none waits (sc->slock not held).
 */
static void sc_add_context_and_run(struct sc_dev *sc, struct sc_ctx *ctx)
{
	struct sc_ctx *failed;
	unsigned long flags;

	do {
		spin_lock_irqsave(&sc->slock, flags);
		if (ctx)
			list_add_tail(&ctx->node, &sc->context_list);
		ctx = NULL;
		failed = sc_run_next_job(sc);
		spin_unlock_irqrestore(&sc->slock, flags);

		if (failed)
			sc_job_finish(sc, failed, false);
	} while (failed);
}

static void sc_watchdog(struct work_struct *work)
{
	struct sc_dev *sc = container_of(to_delayed_work(work), struct sc_dev,
					 wdt_work);
	struct sc_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&sc->slock, flags);
	if (sc->current_ctx) {
		dev_err(sc->dev, "job timeout, resetting the scaler\n");
		sc_hwregs_dump(sc);
		sc_hwset_soft_reset(sc);
	}
	ctx = sc_take_job(sc);
	if (ctx)
		sc_end_job(sc, ctx, VB2_BUF_STATE_ERROR);
	spin_unlock_irqrestore(&sc->slock, flags);

	if (ctx) {
		sc_job_finish(sc, ctx, false);
		sc_add_context_and_run(sc, NULL);
	}
}

static void sc_set_csc_coef(struct sc_ctx *ctx)
{
	struct sc_frame *s_frame, *d_frame;
	struct sc_dev *sc;
	enum sc_csc_idx idx;

	sc = ctx->sc_dev;
	s_frame = &ctx->s_frame;
	d_frame = &ctx->d_frame;

	if (s_frame->sc_fmt->is_rgb == d_frame->sc_fmt->is_rgb)
		idx = NO_CSC;
	else if (s_frame->sc_fmt->is_rgb)
		idx = CSC_R2Y;
	else
		idx = CSC_Y2R;

	sc_hwset_csc_coef(sc, idx, &ctx->csc);
}

static bool sc_process_2nd_stage(struct sc_dev *sc, struct sc_ctx *ctx)
{
	struct sc_frame *s_frame, *d_frame;
	const struct sc_size_limit *limit;
	unsigned int halign = 0, walign = 0;
	unsigned int pre_h_ratio = 0;
	unsigned int pre_v_ratio = 0;
	unsigned int h_ratio = SCALE_RATIO(1, 1);
	unsigned int v_ratio = SCALE_RATIO(1, 1);

	if (!test_bit(CTX_INT_FRAME, &ctx->flags))
		return false;

	s_frame = &ctx->i_frame->frame;
	d_frame = &ctx->d_frame;

	s_frame->addr.y = ctx->i_frame->src_addr.y;
	s_frame->addr.cb = ctx->i_frame->src_addr.cb;
	s_frame->addr.cr = ctx->i_frame->src_addr.cr;

	if (sc_fmt_is_yuv422(d_frame->sc_fmt->pixelformat)) {
		walign = 1;
	} else if (sc_fmt_is_yuv420(d_frame->sc_fmt->pixelformat)) {
		walign = 1;
		halign = 1;
	}

	limit = &sc->variant->limit_input;
	v4l_bound_align_image(&s_frame->crop.width, limit->min_w, limit->max_w,
			walign, &s_frame->crop.height, limit->min_h,
			limit->max_h, halign, 0);

	sc_hwset_src_image_format(sc, s_frame->sc_fmt);
	sc_hwset_dst_image_format(sc, d_frame->sc_fmt);
	sc_hwset_src_imgsize(sc, s_frame);
	sc_hwset_dst_imgsize(sc, d_frame);

	if ((ctx->flip_rot_cfg & SCALER_ROT_90) &&
		(ctx->dnoise_ft.strength > SC_FT_BLUR)) {
		h_ratio = SCALE_RATIO(s_frame->crop.height, d_frame->crop.width);
		v_ratio = SCALE_RATIO(s_frame->crop.width, d_frame->crop.height);
	} else {
		h_ratio = SCALE_RATIO(s_frame->crop.width, d_frame->crop.width);
		v_ratio = SCALE_RATIO(s_frame->crop.height, d_frame->crop.height);
	}

	pre_h_ratio = 0;
	pre_v_ratio = 0;

	if (!sc->variant->ratio_20bit) {
		/* No prescaler, 1/4 precision */
		BUG_ON(h_ratio > SCALE_RATIO(4, 1));
		BUG_ON(v_ratio > SCALE_RATIO(4, 1));

		h_ratio >>= 4;
		v_ratio >>= 4;
	}

	/* no rotation */

	sc_hwset_hratio(sc, h_ratio, pre_h_ratio);
	sc_hwset_vratio(sc, v_ratio, pre_v_ratio);

	sc_hwset_polyphase_hcoef(sc, h_ratio, h_ratio, 0);
	sc_hwset_polyphase_vcoef(sc, v_ratio, v_ratio, 0);

	sc_hwset_src_pos(sc, s_frame->crop.left, s_frame->crop.top,
			s_frame->sc_fmt->h_shift, s_frame->sc_fmt->v_shift);
	sc_hwset_src_wh(sc, s_frame->crop.width, s_frame->crop.height,
			pre_h_ratio, pre_v_ratio,
			s_frame->sc_fmt->h_shift, s_frame->sc_fmt->v_shift);

	sc_hwset_dst_pos(sc, d_frame->crop.left, d_frame->crop.top);
	sc_hwset_dst_wh(sc, d_frame->crop.width, d_frame->crop.height);

	sc_hwset_src_addr(sc, &s_frame->addr);
	sc_hwset_dst_addr(sc, &d_frame->addr);

	if ((ctx->flip_rot_cfg & SCALER_ROT_MASK) &&
		(ctx->dnoise_ft.strength > SC_FT_BLUR))
		sc_hwset_flip_rotation(sc, ctx->flip_rot_cfg);
	else
		sc_hwset_flip_rotation(sc, 0);

	sc_hwset_start(sc);

	clear_bit(CTX_INT_FRAME, &ctx->flags);

	return true;
}

static void sc_set_dithering(struct sc_ctx *ctx)
{
	struct sc_dev *sc = ctx->sc_dev;
	unsigned int val = 0;

	if (ctx->dith)
		val = sc_dith_val(1, 1, 1);

	sc_dbg("dither value is 0x%x\n", val);
	sc_hwset_dith(sc, val);
}

static void sc_set_initial_phase(struct sc_ctx *ctx)
{
	struct sc_dev *sc = ctx->sc_dev;

	/* TODO: need to check scaling, csc, rot according to H/W Goude  */
	sc_hwset_src_init_phase(sc, &ctx->init_phase);
}

/* sc->slock held; the buffer addresses of the job are in the frames */
static int sc_run_job(struct sc_dev *sc, struct sc_ctx *ctx)
{
	struct sc_frame *d_frame, *s_frame;
	unsigned int pre_h_ratio = 0;
	unsigned int pre_v_ratio = 0;
	unsigned int h_ratio = SCALE_RATIO(1, 1);
	unsigned int v_ratio = SCALE_RATIO(1, 1);
	unsigned int ch_ratio = SCALE_RATIO(1, 1);
	unsigned int cv_ratio = SCALE_RATIO(1, 1);
	unsigned int h_shift, v_shift;
	int ret;

	s_frame = &ctx->s_frame;
	d_frame = &ctx->d_frame;

	ret = sc_clk_enable(sc);
	if (ret)
		return ret;

	sc->current_ctx = ctx;

	sc_hwset_init(sc);

	if (ctx->i_frame) {
		set_bit(CTX_INT_FRAME, &ctx->flags);
		d_frame = &ctx->i_frame->frame;
	}

	sc_set_csc_coef(ctx);

	sc_hwset_src_image_format(sc, s_frame->sc_fmt);
	sc_hwset_dst_image_format(sc, d_frame->sc_fmt);

	sc_hwset_pre_multi_format(sc, s_frame->pre_multi, d_frame->pre_multi);

	sc_hwset_src_imgsize(sc, s_frame);
	sc_hwset_dst_imgsize(sc, d_frame);

	h_ratio = ctx->h_ratio;
	v_ratio = ctx->v_ratio;
	pre_h_ratio = ctx->pre_h_ratio;
	pre_v_ratio = ctx->pre_v_ratio;

	if (!sc->variant->ratio_20bit) {

		/* No prescaler, 1/4 precision */
		BUG_ON(h_ratio > SCALE_RATIO(4, 1));
		BUG_ON(v_ratio > SCALE_RATIO(4, 1));

		h_ratio >>= 4;
		v_ratio >>= 4;
	}

	h_shift = s_frame->sc_fmt->h_shift;
	v_shift = s_frame->sc_fmt->v_shift;

	if (!!(ctx->flip_rot_cfg & SCALER_ROT_90)) {
		swap(pre_h_ratio, pre_v_ratio);
		swap(h_shift, v_shift);
	}

	if (h_shift < d_frame->sc_fmt->h_shift)
		ch_ratio = h_ratio * 2; /* chroma scaling down */
	else if (h_shift > d_frame->sc_fmt->h_shift)
		ch_ratio = h_ratio / 2; /* chroma scaling up */
	else
		ch_ratio = h_ratio;

	if (v_shift < d_frame->sc_fmt->v_shift)
		cv_ratio = v_ratio * 2; /* chroma scaling down */
	else if (v_shift > d_frame->sc_fmt->v_shift)
		cv_ratio = v_ratio / 2; /* chroma scaling up */
	else
		cv_ratio = v_ratio;

	sc_hwset_hratio(sc, h_ratio, pre_h_ratio);
	sc_hwset_vratio(sc, v_ratio, pre_v_ratio);

	sc_hwset_polyphase_hcoef(sc, h_ratio, ch_ratio,
			ctx->dnoise_ft.strength);
	sc_hwset_polyphase_vcoef(sc, v_ratio, cv_ratio,
			ctx->dnoise_ft.strength);

	sc_hwset_src_pos(sc, s_frame->crop.left, s_frame->crop.top,
			s_frame->sc_fmt->h_shift, s_frame->sc_fmt->v_shift);
	sc_hwset_src_wh(sc, s_frame->crop.width, s_frame->crop.height,
			pre_h_ratio, pre_v_ratio,
			s_frame->sc_fmt->h_shift, s_frame->sc_fmt->v_shift);

	sc_hwset_dst_pos(sc, d_frame->crop.left, d_frame->crop.top);
	sc_hwset_dst_wh(sc, d_frame->crop.width, d_frame->crop.height);

	if (sc->variant->initphase)
		sc_set_initial_phase(ctx);

	sc_hwset_src_addr(sc, &s_frame->addr);
	sc_hwset_dst_addr(sc, &d_frame->addr);

	sc_set_dithering(ctx);

	if (ctx->bl_op)
		sc_hwset_blend(sc, ctx->bl_op, ctx->pre_multi, ctx->g_alpha);

	if (ctx->dnoise_ft.strength > SC_FT_BLUR)
		sc_hwset_flip_rotation(sc, 0);
	else
		sc_hwset_flip_rotation(sc, ctx->flip_rot_cfg);

	sc_hwset_int_en(sc);

	set_bit(DEV_RUN, &sc->state);
	set_bit(CTX_RUN, &ctx->flags);

	sc_hwset_start(sc);
	schedule_delayed_work(&sc->wdt_work, SC_TIMEOUT);

	return 0;
}

static irqreturn_t sc_irq_handler(int irq, void *priv)
{
	struct sc_dev *sc = priv;
	struct sc_ctx *ctx;
	u32 irq_status;
	bool success;

	spin_lock(&sc->slock);

	ctx = sc->current_ctx;
	if (!ctx) {
		/* After the watchdog: the clocks are off */
		if (!sc_clk_enable(sc)) {
			sc_hwget_and_clear_irq_status(sc);
			sc_clk_disable(sc);
		}
		spin_unlock(&sc->slock);
		return IRQ_HANDLED;
	}

	irq_status = sc_hwget_and_clear_irq_status(sc);

	if (SCALER_INT_OK(irq_status) && sc_process_2nd_stage(sc, ctx)) {
		spin_unlock(&sc->slock);
		return IRQ_HANDLED;
	}

	cancel_delayed_work(&sc->wdt_work);

	success = SCALER_INT_OK(irq_status);
	sc_take_job(sc);
	sc_end_job(sc, ctx, success ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);

	spin_unlock(&sc->slock);

	sc_job_finish(sc, ctx, success);
	sc_add_context_and_run(sc, NULL);

	return IRQ_HANDLED;
}

/* The addresses of the colour components from the addresses of the planes */
static int sc_get_bufaddr(struct sc_dev *sc, struct sc_frame *frame,
			  const dma_addr_t *plane_addr, unsigned int num_planes)
{
	unsigned int pixsize, bytesize;

	if (num_planes < frame->sc_fmt->num_planes)
		return -EINVAL;

	pixsize = frame->width * frame->height;
	bytesize = (pixsize * frame->sc_fmt->bitperpixel[0]) >> 3;

	frame->addr.y = plane_addr[0];

	frame->addr.cb = 0;
	frame->addr.cr = 0;
	frame->addr.cbsize = 0;
	frame->addr.crsize = 0;

	switch (frame->sc_fmt->num_comp) {
	case 1: /* rgb, yuyv */
		frame->addr.ysize = bytesize;
		break;
	case 2:
		if (frame->sc_fmt->num_planes == 1) {
			if (frame->sc_fmt->pixelformat == V4L2_PIX_FMT_NV12N) {
				unsigned int w = frame->width;
				unsigned int h = frame->height;
				frame->addr.cb =
					NV12N_CBCR_BASE(frame->addr.y, w, h);
				frame->addr.ysize = NV12N_Y_SIZE(w, h);
				frame->addr.cbsize = NV12N_CBCR_SIZE(w, h);
			} else if (frame->sc_fmt->pixelformat == V4L2_PIX_FMT_NV12N_10B) {
				unsigned int w = frame->width;
				unsigned int h = frame->height;
				frame->addr.cb =
					NV12N_10B_CBCR_BASE(frame->addr.y, w, h);
				frame->addr.ysize = NV12N_Y_SIZE(w, h);
				frame->addr.cbsize = NV12N_CBCR_SIZE(w, h);
			} else {
				frame->addr.cb = frame->addr.y + pixsize;
				frame->addr.ysize = pixsize;
				frame->addr.cbsize = bytesize - pixsize;
			}
		} else if (frame->sc_fmt->num_planes == 2) {
			frame->addr.cb = plane_addr[1];
			frame->addr.ysize =
				pixsize * frame->sc_fmt->bitperpixel[0] >> 3;
			frame->addr.cbsize =
				pixsize * frame->sc_fmt->bitperpixel[1] >> 3;
		}
		break;
	case 3:
		if (frame->sc_fmt->num_planes == 1) {
			if (sc_fmt_is_ayv12(frame->sc_fmt->pixelformat)) {
				unsigned int c_span;
				c_span = ALIGN(frame->width >> 1, 16);
				frame->addr.ysize = pixsize;
				frame->addr.cbsize = c_span * (frame->height >> 1);
				frame->addr.crsize = frame->addr.cbsize;
				frame->addr.cb = frame->addr.y + pixsize;
				frame->addr.cr = frame->addr.cb + frame->addr.cbsize;
			} else if (frame->sc_fmt->pixelformat ==
					V4L2_PIX_FMT_YUV420N) {
				unsigned int w = frame->width;
				unsigned int h = frame->height;
				frame->addr.ysize = YUV420N_Y_SIZE(w, h);
				frame->addr.cbsize = YUV420N_CB_SIZE(w, h);
				frame->addr.crsize = YUV420N_CR_SIZE(w, h);
				frame->addr.cb =
					YUV420N_CB_BASE(frame->addr.y, w, h);
				frame->addr.cr =
					YUV420N_CR_BASE(frame->addr.y, w, h);
			} else {
				frame->addr.ysize = pixsize;
				frame->addr.cbsize = (bytesize - pixsize) / 2;
				frame->addr.crsize = frame->addr.cbsize;
				frame->addr.cb = frame->addr.y + pixsize;
				frame->addr.cr = frame->addr.cb + frame->addr.cbsize;
			}
		} else if (frame->sc_fmt->num_planes == 3) {
			frame->addr.cb = plane_addr[1];
			frame->addr.cr = plane_addr[2];
			frame->addr.ysize =
				pixsize * frame->sc_fmt->bitperpixel[0] >> 3;
			frame->addr.cbsize =
				pixsize * frame->sc_fmt->bitperpixel[1] >> 3;
			frame->addr.crsize =
				pixsize * frame->sc_fmt->bitperpixel[2] >> 3;
		} else {
			dev_err(sc->dev, "Please check the num of comp\n");
		}
		break;
	default:
		break;
	}

	if (frame->sc_fmt->pixelformat == V4L2_PIX_FMT_YVU420 ||
			frame->sc_fmt->pixelformat == V4L2_PIX_FMT_YVU420M) {
		dma_addr_t t_cb = frame->addr.cb;
		frame->addr.cb = frame->addr.cr;
		frame->addr.cr = t_cb;
	}

	sc_dbg("y addr %pa y size %#x\n", &frame->addr.y, frame->addr.ysize);
	sc_dbg("cb addr %pa cb size %#x\n", &frame->addr.cb, frame->addr.cbsize);
	sc_dbg("cr addr %pa cr size %#x\n", &frame->addr.cr, frame->addr.crsize);

	return 0;
}

static int sc_get_vb2_bufaddr(struct sc_dev *sc, struct vb2_v4l2_buffer *vbuf,
			      struct sc_frame *frame)
{
	dma_addr_t addr[SC_MAX_PLANES];
	unsigned int i, n = min_t(unsigned int, vbuf->vb2_buf.num_planes,
				  SC_MAX_PLANES);

	for (i = 0; i < n; i++)
		addr[i] = vb2_dma_contig_plane_dma_addr(&vbuf->vb2_buf, i);

	return sc_get_bufaddr(sc, frame, addr, n);
}

static void sc_m2m_device_run(void *priv)
{
	struct sc_ctx *ctx = priv;
	struct sc_dev *sc = ctx->sc_dev;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	unsigned long flags;
	int ret = -EAGAIN;

	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	dst_vb = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);

	if (!test_bit(DEV_SUSPEND, &sc->state)) {
		ret = sc_get_vb2_bufaddr(sc, src_vb, &ctx->s_frame);
		if (!ret)
			ret = sc_get_vb2_bufaddr(sc, dst_vb, &ctx->d_frame);
	}

	v4l2_m2m_buf_copy_metadata(src_vb, dst_vb, true);

	if (!ret) {
		sc_add_context_and_run(sc, ctx);
		return;
	}

	dev_err(sc->dev, "job not started (%d)\n", ret);
	spin_lock_irqsave(&sc->slock, flags);
	sc_end_job(sc, ctx, VB2_BUF_STATE_ERROR);
	spin_unlock_irqrestore(&sc->slock, flags);

	v4l2_m2m_job_finish(sc->m2m.m2m_dev, ctx->m2m_ctx);
}

static const struct v4l2_m2m_ops sc_m2m_ops = {
	.device_run	= sc_m2m_device_run,
};

static void sc_unregister_m2m_device(struct sc_dev *sc)
{
	video_unregister_device(sc->m2m.vfd);
	v4l2_m2m_release(sc->m2m.m2m_dev);
	v4l2_device_unregister(&sc->m2m.v4l2_dev);
}

static int sc_register_m2m_device(struct sc_dev *sc, int dev_id)
{
	struct v4l2_device *v4l2_dev;
	struct video_device *vfd;
	int ret = 0;

	v4l2_dev = &sc->m2m.v4l2_dev;

	scnprintf(v4l2_dev->name, sizeof(v4l2_dev->name), "%s.m2m",
			MODULE_NAME);

	ret = v4l2_device_register(sc->dev, v4l2_dev);
	if (ret) {
		dev_err(sc->dev, "failed to register v4l2 device\n");
		return ret;
	}

	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto err_v4l2_dev;
	}

	vfd->fops	= &sc_v4l2_fops;
	vfd->ioctl_ops	= &sc_v4l2_ioctl_ops;
	vfd->release	= video_device_release;
	vfd->lock	= &sc->lock;
	vfd->vfl_dir	= VFL_DIR_M2M;
	vfd->v4l2_dev	= v4l2_dev;
	vfd->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	set_bit(V4L2_FL_QUIRK_INVERTED_CROP, &vfd->flags);
	scnprintf(vfd->name, sizeof(vfd->name), "%s:m2m", MODULE_NAME);

	video_set_drvdata(vfd, sc);

	sc->m2m.vfd = vfd;
	sc->m2m.m2m_dev = v4l2_m2m_init(&sc_m2m_ops);
	if (IS_ERR(sc->m2m.m2m_dev)) {
		dev_err(sc->dev, "failed to initialize v4l2-m2m device\n");
		ret = PTR_ERR(sc->m2m.m2m_dev);
		goto err_dev_alloc;
	}

	ret = video_register_device(vfd, VFL_TYPE_VIDEO,
				EXYNOS_VIDEONODE_SCALER(dev_id));
	if (ret) {
		dev_err(sc->dev, "failed to register video device\n");
		goto err_m2m_dev;
	}

	return 0;

err_m2m_dev:
	v4l2_m2m_release(sc->m2m.m2m_dev);
err_dev_alloc:
	video_device_release(sc->m2m.vfd);
err_v4l2_dev:
	v4l2_device_unregister(v4l2_dev);

	return ret;
}

static int sc_m2m1shot_init_context(struct m2m1shot_context *m21ctx)
{
	struct sc_dev *sc = dev_get_drvdata(m21ctx->m21dev->dev);
	struct sc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	/* HERO2: as sc_open(): the device (and its sysmmu) is up while open */
	ret = pm_runtime_resume_and_get(sc->dev);
	if (ret < 0)
		goto err_pm;

	ret = clk_prepare(sc->pclk);
	if (ret) {
		dev_err(sc->dev, "%s: failed to prepare PCLK(err %d)\n",
				__func__, ret);
		goto err_pclk;
	}

	ret = clk_prepare(sc->aclk);
	if (ret) {
		dev_err(sc->dev, "%s: failed to prepare ACLK(err %d)\n",
				__func__, ret);
		goto err_aclk;
	}

	ctx->context_type = SC_CTX_M2M1SHOT_TYPE;
	INIT_LIST_HEAD(&ctx->node);
	ctx->sc_dev = sc;

	ctx->s_frame.sc_fmt = &sc_formats[0];
	ctx->d_frame.sc_fmt = &sc_formats[0];

	m21ctx->priv = ctx;

	return 0;
err_aclk:
	clk_unprepare(sc->pclk);
err_pclk:
	pm_runtime_put(sc->dev);
err_pm:
	kfree(ctx);
	return ret;
}

static int sc_m2m1shot_free_context(struct m2m1shot_context *m21ctx)
{
	struct sc_ctx *ctx = m21ctx->priv;
	struct sc_dev *sc = ctx->sc_dev;

	clk_unprepare(sc->aclk);
	clk_unprepare(sc->pclk);
	pm_runtime_put(sc->dev);
	WARN_ON(!list_empty(&ctx->node));
	destroy_intermediate_frame(ctx);
	kfree(ctx);
	return 0;
}

static int sc_m2m1shot_prepare_format(struct m2m1shot_context *m21ctx,
			struct m2m1shot_pix_format *fmt,
			enum dma_data_direction dir,
			size_t bytes_used[])
{
	struct sc_ctx *ctx = m21ctx->priv;
	struct sc_frame *frame = (dir == DMA_TO_DEVICE) ?
					&ctx->s_frame : &ctx->d_frame;
	s32 size_min = (dir == DMA_TO_DEVICE) ? 16 : 4;
	bool crop_modified = false;
	int i;

	frame->sc_fmt = sc_find_format(ctx->sc_dev, fmt->fmt,
						(dir == DMA_TO_DEVICE));
	if (!frame->sc_fmt) {
		dev_err(ctx->sc_dev->dev,
			"%s: Pixel format %#x is not supported for %s\n",
			__func__, fmt->fmt,
			(dir == DMA_TO_DEVICE) ? "output" : "capture");
		return -EINVAL;
	}

	if ((fmt->width & frame->sc_fmt->h_shift) ||
			(fmt->height & frame->sc_fmt->v_shift)) {
		dev_err(ctx->sc_dev->dev,
			"%s: Invalid %s image size %dx%d for %s\n", __func__,
			(dir == DMA_TO_DEVICE) ? "src" : "dst",
			fmt->width, fmt->height, frame->sc_fmt->name);
	}

	/* HERO2: before the sizes go into the 16-bit fields of the frame */
	if ((fmt->width > 8192) || (fmt->height > 8192)) {
		dev_err(ctx->sc_dev->dev,
			"%s: requested image size %dx%d exceed 8192x8192\n",
			__func__, fmt->width, fmt->height);
		return -EINVAL;
	}

	if (!fmt->crop.width)
		fmt->crop.width = fmt->width;
	if (!fmt->crop.height)
		fmt->crop.height = fmt->height;

	frame->width = fmt->width;
	frame->height = fmt->height;
	frame->crop = fmt->crop;

	/* just checking for an informative message */
	if (((fmt->crop.left | fmt->crop.width) & frame->sc_fmt->h_shift) ||
		((fmt->crop.top | fmt->crop.height) & frame->sc_fmt->v_shift)) {
		dev_info(ctx->sc_dev->dev,
			"%s: shrinking %s image of %dx%d@(%d,%d) for %s\n",
			__func__, (dir == DMA_TO_DEVICE) ? "src" : "dst",
			fmt->crop.width, fmt->crop.height, fmt->crop.left,
			fmt->crop.top, frame->sc_fmt->name);
		crop_modified = true;
	}

	if (frame->crop.left & frame->sc_fmt->h_shift) {
		frame->crop.left++;
		frame->crop.width--;
	}

	if (frame->crop.top & frame->sc_fmt->v_shift) {
		frame->crop.top++;
		frame->crop.height--;
	}

	if (frame->crop.width & frame->sc_fmt->h_shift)
		frame->crop.width--;

	if (frame->crop.height & frame->sc_fmt->v_shift)
		frame->crop.height--;

	if (crop_modified)
		dev_info(ctx->sc_dev->dev,
			"%s: into %dx%d@(%d,%d)\n", __func__, frame->crop.width,
			frame->crop.height, frame->crop.left, frame->crop.top);

	if (!frame->width || !frame->height ||
				!frame->crop.width || !frame->crop.height) {
		dev_err(ctx->sc_dev->dev,
			"%s: neither width nor height can be zero\n",
			__func__);
		return -EINVAL;
	}

	if ((frame->crop.width < size_min) || (frame->crop.height < size_min)) {
		dev_err(ctx->sc_dev->dev,
			"%s: image size %dx%d must not less than %dx%d\n",
			__func__, frame->width, frame->height,
			size_min, size_min);
		return -EINVAL;
	}

	if ((frame->crop.left < 0) || (frame->crop.top < 0)) {
		dev_err(ctx->sc_dev->dev,
			"%s: negative crop offset(%d, %d) is not supported\n",
			__func__, frame->crop.left, frame->crop.top);
		return -EINVAL;
	}

	/* HERO2: the size alone first, so that the sums cannot wrap */
	if ((frame->crop.width > frame->width) ||
		(frame->crop.height > frame->height) ||
		(frame->width < (frame->crop.width + frame->crop.left)) ||
		(frame->height < (frame->crop.height + frame->crop.top))) {
		dev_err(ctx->sc_dev->dev,
			"%s: crop region(%d,%d,%d,%d) is larger than image\n",
			__func__, frame->crop.left, frame->crop.top,
			frame->crop.width, frame->crop.height);
		return -EINVAL;
	}

	for (i = 0; i < frame->sc_fmt->num_planes; i++) {
		if (sc_fmt_is_ayv12(fmt->fmt)) {
			unsigned int y_size, c_span;

			y_size = frame->width * frame->height;
			c_span = ALIGN(frame->width / 2, 16);
			bytes_used[i] = y_size;
			bytes_used[i] += (c_span * frame->height / 2) * 2;
		} else {
			bytes_used[i] = frame->width * frame->height;
			bytes_used[i] *= frame->sc_fmt->bitperpixel[i];
			bytes_used[i] /= 8;
		}
	}

	return frame->sc_fmt->num_planes;
}

static int sc_m2m1shot_prepare_operation(struct m2m1shot_context *m21ctx,
						struct m2m1shot_task *task)
{
	struct sc_ctx *ctx = m21ctx->priv;
	struct m2m1shot *shot = &task->task;
	int ret;

	if (!sc_configure_rotation_degree(ctx, shot->op.rotate))
		return -EINVAL;

	ctx->flip_rot_cfg &= ~(SCALER_FLIP_X_EN | SCALER_FLIP_Y_EN);

	if (shot->op.op & M2M1SHOT_OP_FLIP_VIRT)
		ctx->flip_rot_cfg |= SCALER_FLIP_X_EN;

	if (shot->op.op & M2M1SHOT_OP_FLIP_HORI)
		ctx->flip_rot_cfg |= SCALER_FLIP_Y_EN;

	ctx->csc.csc_eq = !(shot->op.op & M2M1SHOT_OP_CSC_709) ?
				V4L2_COLORSPACE_SMPTE170M : V4L2_COLORSPACE_REC709;
	ctx->csc.csc_range = !(shot->op.op & M2M1SHOT_OP_CSC_WIDE) ?
				SC_CSC_NARROW : SC_CSC_WIDE;
	ctx->pre_multi = !!(shot->op.op & M2M1SHOT_OP_PREMULTIPLIED_ALPHA);

	ctx->dnoise_ft.strength = (shot->op.op & SC_M2M1SHOT_OP_FILTER_MASK) >>
					SC_M2M1SHOT_OP_FILTER_SHIFT;

	ret = sc_find_scaling_ratio(ctx);
	if (ret)
		return ret;

	return sc_prepare_denoise_filter(ctx);
}

/*
 * HERO2: mapped for reading and writing whatever the direction, as the
 * V4L2 queues are (see queue_init()): the direction becomes the
 * permission of the sysmmu pages, and Samsung's IOVMM mapped them read and
 * write.
 */
static int sc_m2m1shot_prepare_buffer(struct m2m1shot_context *m21ctx,
			struct m2m1shot_buffer_dma *buf_dma,
			int plane,
			enum dma_data_direction dir)
{
	int ret;

	ret = m2m1shot_map_dma_buf(m21ctx->m21dev->dev,
				&buf_dma->plane[plane], DMA_BIDIRECTIONAL);
	if (ret)
		return ret;

	ret = m2m1shot_dma_addr_map(m21ctx->m21dev->dev, buf_dma, plane,
				    DMA_BIDIRECTIONAL);
	if (ret) {
		m2m1shot_unmap_dma_buf(m21ctx->m21dev->dev,
					&buf_dma->plane[plane],
					DMA_BIDIRECTIONAL);
		return ret;
	}

	return 0;
}

static void sc_m2m1shot_finish_buffer(struct m2m1shot_context *m21ctx,
			struct m2m1shot_buffer_dma *buf_dma,
			int plane,
			enum dma_data_direction dir)
{
	m2m1shot_dma_addr_unmap(m21ctx->m21dev->dev, buf_dma, plane,
				DMA_BIDIRECTIONAL);
	m2m1shot_unmap_dma_buf(m21ctx->m21dev->dev,
				&buf_dma->plane[plane], DMA_BIDIRECTIONAL);
}

static int sc_m2m1shot_get_bufaddr(struct sc_dev *sc,
			struct m2m1shot_buffer_dma *buf, struct sc_frame *frame)
{
	dma_addr_t addr[M2M1SHOT_MAX_PLANES];
	unsigned int i;

	for (i = 0; i < buf->buffer->num_planes; i++)
		addr[i] = buf->plane[i].dma_addr;

	return sc_get_bufaddr(sc, frame, addr, buf->buffer->num_planes);
}

static int sc_m2m1shot_device_run(struct m2m1shot_context *m21ctx,
				struct m2m1shot_task *task)
{
	struct sc_ctx *ctx = m21ctx->priv;
	struct sc_dev *sc = ctx->sc_dev;
	int ret;

	if (test_bit(DEV_SUSPEND, &sc->state)) {
		dev_err(sc->dev, "Scaler is in suspend state\n");
		return -EAGAIN;
	}

	/* no aborted state is required for m2m1shot */

	ret = sc_m2m1shot_get_bufaddr(sc, &task->dma_buf_out, &ctx->s_frame);
	if (!ret)
		ret = sc_m2m1shot_get_bufaddr(sc, &task->dma_buf_cap,
					      &ctx->d_frame);
	if (ret)
		return ret;

	/* a job that cannot start is finished there, so 0 is returned */
	sc_add_context_and_run(sc, ctx);

	return 0;
}

/*
 * No .timeout_task: the device is created without a timeout, and the
 * watchdog of the driver ends a job that does not finish (sc_watchdog()).
 */
static const struct m2m1shot_devops sc_m2m1shot_ops = {
	.init_context = sc_m2m1shot_init_context,
	.free_context = sc_m2m1shot_free_context,
	.prepare_format = sc_m2m1shot_prepare_format,
	.prepare_operation = sc_m2m1shot_prepare_operation,
	.prepare_buffer = sc_m2m1shot_prepare_buffer,
	.finish_buffer = sc_m2m1shot_finish_buffer,
	.device_run = sc_m2m1shot_device_run,
};

/*
 * The clocks of the block, as in Samsung's driver: "gate" (ACLK) and
 * "gate2" (PCLK), and the multiplexer "mux_user" that runtime resume turns
 * to "mux_src". Samsung's power code turned the multiplexer from the
 * oscillator to the clock from CMU_TOP whenever the gate was enabled; no
 * clock rate is set.
 */
static int sc_clk_get(struct sc_dev *sc)
{
	sc->aclk = devm_clk_get(sc->dev, "gate");
	if (IS_ERR(sc->aclk))
		return dev_err_probe(sc->dev, PTR_ERR(sc->aclk),
				     "Failed to get 'gate' clock\n");

	sc->pclk = devm_clk_get(sc->dev, "gate2");
	if (IS_ERR(sc->pclk))
		return dev_err_probe(sc->dev, PTR_ERR(sc->pclk),
				     "Failed to get 'gate2' clock\n");

	sc->clk_chld = devm_clk_get_optional(sc->dev, "mux_user");
	if (IS_ERR(sc->clk_chld))
		return dev_err_probe(sc->dev, PTR_ERR(sc->clk_chld),
				     "Failed to get 'mux_user' clock\n");

	sc->clk_parn = devm_clk_get_optional(sc->dev, "mux_src");
	if (IS_ERR(sc->clk_parn))
		return dev_err_probe(sc->dev, PTR_ERR(sc->clk_parn),
				     "Failed to get 'mux_src' clock\n");

	return 0;
}

static int sc_suspend(struct device *dev)
{
	struct sc_dev *sc = dev_get_drvdata(dev);
	int ret;

	set_bit(DEV_SUSPEND, &sc->state);

	ret = wait_event_timeout(sc->wait,
			!test_bit(DEV_RUN, &sc->state), SC_TIMEOUT);
	if (ret == 0)
		dev_err(sc->dev, "wait timeout\n");

	return 0;
}

static int sc_resume(struct device *dev)
{
	struct sc_dev *sc = dev_get_drvdata(dev);

	clear_bit(DEV_SUSPEND, &sc->state);

	return 0;
}

static int sc_runtime_resume(struct device *dev)
{
	struct sc_dev *sc = dev_get_drvdata(dev);
	int ret;

	if (!sc->clk_chld || !sc->clk_parn)
		return 0;

	ret = clk_set_parent(sc->clk_chld, sc->clk_parn);
	if (ret)
		dev_err(sc->dev, "%s: Failed to setup MUX: %d\n", __func__, ret);

	return ret;
}

static const struct dev_pm_ops sc_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(sc_suspend, sc_resume)
	RUNTIME_PM_OPS(NULL, sc_runtime_resume, NULL)
};

static int sc_probe(struct platform_device *pdev)
{
	struct sc_dev *sc;
	int ret = 0;
	size_t ivar;
	u32 hwver;
	int irq;

	sc = devm_kzalloc(&pdev->dev, sizeof(struct sc_dev), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->dev = &pdev->dev;

	spin_lock_init(&sc->slock);
	INIT_LIST_HEAD(&sc->context_list);
	mutex_init(&sc->lock);
	init_waitqueue_head(&sc->wait);
	INIT_DELAYED_WORK(&sc->wdt_work, sc_watchdog);

	sc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sc->regs))
		return PTR_ERR(sc->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(&pdev->dev, irq, sc_irq_handler, 0,
			       dev_name(&pdev->dev), sc);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "failed to install irq\n");

	ret = sc_clk_get(sc);
	if (ret)
		return ret;

	/* The IOVA window of exynos-iommu on this SoC is 32 bits */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "no usable DMA configuration\n");
	dma_set_max_seg_size(&pdev->dev, UINT_MAX);
	if (!device_iommu_mapped(&pdev->dev))
		dev_warn(&pdev->dev, "no IOMMU: only contiguous buffers work\n");

	sc->dev_id = of_alias_get_id(pdev->dev.of_node, "scaler");
	if (sc->dev_id < 0)
		sc->dev_id = 0;

	platform_set_drvdata(pdev, sc);

	pm_runtime_enable(&pdev->dev);

	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "%s: failed to local power on (err %d)\n",
			__func__, ret);
		goto err_pm;
	}

	ret = clk_prepare_enable(sc->pclk);
	if (ret)
		goto err_ver_pclk;

	ret = clk_prepare_enable(sc->aclk);
	if (ret)
		goto err_ver_aclk;

	hwver = readl(sc->regs + SCALER_VER);

	/* selects the lowest version number if no version is matched */
	for (ivar = 0; ivar < ARRAY_SIZE(sc_version_table); ivar++) {
		sc->version = sc_version_table[ivar][1];
		if (hwver == sc_version_table[ivar][0])
			break;
	}

	for (ivar = 0; ivar < ARRAY_SIZE(sc_variant); ivar++) {
		if (sc->version >= sc_variant[ivar].version) {
			sc->variant = &sc_variant[ivar];
			break;
		}
	}

	clk_disable_unprepare(sc->aclk);
	clk_disable_unprepare(sc->pclk);
	pm_runtime_put(&pdev->dev);

	ret = sc_register_m2m_device(sc, sc->dev_id);
	if (ret) {
		dev_err(&pdev->dev, "failed to register m2m device\n");
		goto err_pm;
	}

	sc->m21dev = m2m1shot_create_device(&pdev->dev, &sc_m2m1shot_ops,
						"scaler", sc->dev_id, -1);
	if (IS_ERR(sc->m21dev)) {
		dev_err(&pdev->dev, "%s: Failed to create m2m1shot_device\n",
			__func__);
		ret = PTR_ERR(sc->m21dev);
		sc_unregister_m2m_device(sc);
		goto err_pm;
	}

	dev_info(&pdev->dev,
		"Driver probed successfully(version: %08x(%x)), /dev/video%d, /dev/%s\n",
		hwver, sc->version, sc->m2m.vfd->num, sc->m21dev->misc.name);

	return 0;

err_ver_aclk:
	clk_disable_unprepare(sc->pclk);
err_ver_pclk:
	pm_runtime_put(&pdev->dev);
err_pm:
	pm_runtime_disable(&pdev->dev);

	return ret;
}

static void sc_remove(struct platform_device *pdev)
{
	struct sc_dev *sc = platform_get_drvdata(pdev);

	m2m1shot_destroy_device(sc->m21dev);
	sc_unregister_m2m_device(sc);
	cancel_delayed_work_sync(&sc->wdt_work);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id exynos_sc_match[] = {
	{
		.compatible = "samsung,exynos5-scaler",
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_sc_match);

static struct platform_driver sc_driver = {
	.probe		= sc_probe,
	.remove		= sc_remove,
	.driver = {
		.name	= MODULE_NAME,
		.pm	= pm_ptr(&sc_pm_ops),
		.of_match_table = exynos_sc_match,
	}
};

module_platform_driver(sc_driver);

MODULE_AUTHOR("Sunyoung, Kang <sy0816.kang@samsung.com>");
MODULE_DESCRIPTION("EXYNOS m2m scaler driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
