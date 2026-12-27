// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tells the driver of memory and bus how much the codec has to do.
 *
 * The load is counted as in Samsung's driver, blocks of 16 x 16 pixels a second
 * for all streams.  Its table for them is in exynos8890-busfreq.c.
 */
#include <linux/lockdep.h>
#include <linux/math.h>
#include <linux/soc/samsung/exynos8890-busfreq.h>

#include "s5p_mfc_qos.h"

/* 0: not known */
static unsigned int qos_blocks(struct s5p_mfc_ctx *ctx)
{
	unsigned int blocks;

	/* Pictures in 1000 s.  Less than one a second is no measured rate */
	if (ctx->framerate < 1000)
		return 0;
	if (ctx->type != MFCINST_DECODER && ctx->type != MFCINST_ENCODER)
		return 0;

	blocks = DIV_ROUND_UP(ctx->img_width, 16) *
		 DIV_ROUND_UP(ctx->img_height, 16) *
		 DIV_ROUND_UP(ctx->framerate, 1000);
	if (ctx->type == MFCINST_DECODER && ctx->dec_priv->is_10bit)
		blocks = mult_frac(blocks, 133, 100);

	return blocks;
}

static void qos_tell(struct s5p_mfc_dev *dev)
{
	struct s5p_mfc_ctx *ctx;
	unsigned int blocks, all = 0;
	bool encodes = false;

	lockdep_assert_held(&dev->mfc_mutex);
	list_for_each_entry(ctx, &dev->qos_queue, qos_list) {
		blocks = qos_blocks(ctx);
		if (!blocks) {
			all = 0;
			break;
		}
		all += blocks;
		encodes |= ctx->type == MFCINST_ENCODER;
	}
	exynos8890_busfreq_codec(all, encodes);
}

/* Before a stream starts or gets faster.  Returns when the memory is ready */
void s5p_mfc_qos_on(struct s5p_mfc_ctx *ctx)
{
	if (list_empty(&ctx->qos_list))
		list_add_tail(&ctx->qos_list, &ctx->dev->qos_queue);
	qos_tell(ctx->dev);
}

/* After it has stopped */
void s5p_mfc_qos_off(struct s5p_mfc_ctx *ctx)
{
	list_del_init(&ctx->qos_list);
	qos_tell(ctx->dev);
}
