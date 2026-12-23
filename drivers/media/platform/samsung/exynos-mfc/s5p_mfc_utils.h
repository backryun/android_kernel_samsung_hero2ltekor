/*
 * drivers/media/platform/exynos/mfc/s5p_mfc_utils.h
 *
 * Copyright (c) 2010 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com/
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#ifndef __S5P_MFC_UTILS_H
#define __S5P_MFC_UTILS_H __FILE__

#include <linux/time.h>

#include "s5p_mfc_common.h"

/*
 * HERO2: time stamps are the u64 nanoseconds videobuf2 keeps
 * (vb2_buffer.timestamp) instead of struct timeval.  Microseconds from
 * "from" to "to".
 */
static inline unsigned long mfc_ts_diff(u64 to, u64 from)
{
	return div_u64(to - from, NSEC_PER_USEC);
}

/*
 * HERO2: the flag word of a buffer.
 *
 * Samsung's driver and its user space pass each other a flag word in
 * v4l2_buffer.reserved2: with QBUF on the source queue FLAG_LAST_FRAME,
 * FLAG_EMPTY_DATA and FLAG_CSD (bits 31..29), with DQBUF on the decoder's
 * frame queue what the firmware reported about the frame (bits 4..0).
 * videobuf2 does not carry reserved2 any more, and the 32-bit ioctl
 * translation of this kernel drops it in both directions (the codec
 * service of the phone is a 32-bit process).  So:
 *  - the ioctl handlers keep the word in struct s5p_mfc_buf;
 *  - it is also taken from and returned in bits of v4l2_buffer.flags that
 *    V4L2 does not use and that do survive the translation: bits 31..29
 *    on QBUF as they are, bits 28..24 on DQBUF for bits 4..0.
 * User space built for this kernel uses the flags bits; reserved2 goes on
 * working for 64-bit callers.
 */
#define MFC_BUF_FLAGS_IN_MASK	0xE0000000
#define MFC_BUF_FLAGS_OUT_MASK	0x1F
#define MFC_BUF_FLAGS_OUT_SHIFT	24

static inline void s5p_mfc_qbuf_flags(struct vb2_queue *q,
				      struct v4l2_buffer *b)
{
	struct vb2_buffer *vb = vb2_get_buffer(q, b->index);

	if (vb)
		vb_to_mfc_buf(vb)->reserved2 = b->reserved2 |
				(b->flags & MFC_BUF_FLAGS_IN_MASK);
	b->flags &= ~MFC_BUF_FLAGS_IN_MASK;
}

static inline void s5p_mfc_dqbuf_flags(struct vb2_queue *q,
				       struct v4l2_buffer *b)
{
	struct vb2_buffer *vb = vb2_get_buffer(q, b->index);

	if (!vb)
		return;

	b->reserved2 = vb_to_mfc_buf(vb)->reserved2;
	b->flags |= (b->reserved2 & MFC_BUF_FLAGS_OUT_MASK) <<
						MFC_BUF_FLAGS_OUT_SHIFT;
}

int get_framerate_by_interval(int interval);
int get_framerate(u64 to, u64 from);

void s5p_mfc_cleanup_queue(struct list_head *lh);
int check_vb_with_fmt(struct s5p_mfc_fmt *fmt, struct vb2_buffer *vb);

int s5p_mfc_stream_buf_prot(struct s5p_mfc_ctx *ctx,
				struct s5p_mfc_buf *buf, bool en);
int s5p_mfc_raw_buf_prot(struct s5p_mfc_ctx *ctx,
				struct s5p_mfc_buf *buf, bool en);
#endif /* __S5P_MFC_UTILS_H */
