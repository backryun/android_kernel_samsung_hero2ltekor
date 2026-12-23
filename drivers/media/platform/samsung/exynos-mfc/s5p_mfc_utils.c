/*
 * drivers/media/platform/exynos/mfc/s5p_mfc_utils.c
 *
 * Copyright (c) 2012 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#include "s5p_mfc_utils.h"
#include "s5p_mfc_mem.h"

#define COL_FRAME_RATE		0
#define COL_FRAME_INTERVAL	1

/*
 * A framerate table determines framerate by the interval(us) of each frame.
 * Framerate is not accurate, just rough value to seperate overload section.
 * Base line of each section are selected from 40fps(25000us), 80fps(12500us),
 * 145fps(6940us) and 205fps(4860us).
 *
 * interval(us) | 0         4860          6940          12500         25000          |
 * framerate    |    240fps   |    180fps   |    120fps   |    60fps    |    30fps   |
 */
static unsigned long framerate_table[][2] = {
	{ 30000, 25000 },
	{ 60000, 12500 },
	{ 120000, 6940 },
	{ 180000, 4860 },
	{ 240000, 0 },
};

int get_framerate_by_interval(int interval)
{
	unsigned long i;

	/* if the interval is too big (2sec), framerate set to 0 */
	if (interval > MFC_MAX_INTERVAL)
		return 0;

	for (i = 0; i < ARRAY_SIZE(framerate_table); i++) {
		if (interval > framerate_table[i][COL_FRAME_INTERVAL])
			return framerate_table[i][COL_FRAME_RATE];
	}

	return 0;
}

int get_framerate(u64 to, u64 from)
{
	unsigned long interval;

	if (to <= from)
		return 0;

	interval = mfc_ts_diff(to, from);

	return get_framerate_by_interval(interval);
}

void s5p_mfc_cleanup_queue(struct list_head *lh)
{
	struct s5p_mfc_buf *b;
	int i;

	while (!list_empty(lh)) {
		b = list_entry(lh->next, struct s5p_mfc_buf, list);
		for (i = 0; i < b->vb.vb2_buf.num_planes; i++)
			vb2_set_plane_payload(&b->vb.vb2_buf, i, 0);
		vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		list_del(&b->list);
	}
}

int check_vb_with_fmt(struct s5p_mfc_fmt *fmt, struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct s5p_mfc_ctx *ctx = vq->drv_priv;
	int i;

	if (!fmt)
		return -EINVAL;

	if (fmt->mem_planes != vb->num_planes) {
		mfc_err("plane number is different (%d != %d)\n",
				fmt->mem_planes, vb->num_planes);
		return -EINVAL;
	}

	for (i = 0; i < vb->num_planes; i++) {
		if (!s5p_mfc_mem_plane_addr(ctx, vb, i)) {
			mfc_err("failed to get plane cookie\n");
			return -ENOMEM;
		}

		mfc_debug(2, "index: %d, plane[%d] cookie: 0x%08llx\n",
				vb->index, i,
				s5p_mfc_mem_plane_addr(ctx, vb, i));
	}

	return 0;
}

/*
 * HERO2: buffer protection of protected (DRM) playback: TrustZone calls
 * of Samsung's kernel.  No protected instance can be opened here
 * (s5p_mfc_open()), so these are never reached with en == true.
 */
int s5p_mfc_stream_buf_prot(struct s5p_mfc_ctx *ctx,
				struct s5p_mfc_buf *buf, bool en)
{
	return 0;
}

int s5p_mfc_raw_buf_prot(struct s5p_mfc_ctx *ctx,
				struct s5p_mfc_buf *buf, bool en)
{
	return 0;
}
