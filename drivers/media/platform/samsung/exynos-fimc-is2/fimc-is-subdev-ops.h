/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Subdevice operations of the FIMC-IS2 driver.
 *
 * Samsung's code talks to its internal subdevices (CSI receiver, FIMC-LITE,
 * sensor modules) through operations which the V4L2 core does not have any
 * more: core.init, core.s_ctrl, core.g_ctrl, video.s_parm, video.s_mbus_fmt.
 * These subdevices are never reached from user space, so the driver keeps
 * the operations in a table of its own. The table embeds the (empty)
 * v4l2_subdev_ops that v4l2_subdev_init() wants, and fimc_is_subdev_call()
 * finds the table from there.
 *
 * Every subdevice that fimc_is_subdev_call() is used on must be initialised
 * with the v4l2 member of a struct fimc_is_sd_ops.
 */
#ifndef FIMC_IS_SUBDEV_OPS_H
#define FIMC_IS_SUBDEV_OPS_H

#include <linux/container_of.h>
#include <linux/errno.h>
#include <linux/videodev2.h>
#include <media/v4l2-subdev.h>

struct fimc_is_sd_core_ops {
	int (*init)(struct v4l2_subdev *sd, u32 val);
	int (*s_power)(struct v4l2_subdev *sd, int on);
	int (*s_ctrl)(struct v4l2_subdev *sd, struct v4l2_control *ctrl);
	int (*g_ctrl)(struct v4l2_subdev *sd, struct v4l2_control *ctrl);
	long (*ioctl)(struct v4l2_subdev *sd, unsigned int cmd, void *arg);
	int (*log_status)(struct v4l2_subdev *sd);
};

struct fimc_is_sd_video_ops {
	int (*s_stream)(struct v4l2_subdev *sd, int enable);
	int (*s_parm)(struct v4l2_subdev *sd, struct v4l2_streamparm *param);
	int (*s_mbus_fmt)(struct v4l2_subdev *sd,
			  struct v4l2_mbus_framefmt *fmt);
	int (*s_rx_buffer)(struct v4l2_subdev *sd, void *buf,
			   unsigned int *size);
};

struct fimc_is_sd_ops {
	struct v4l2_subdev_ops v4l2;
	const struct fimc_is_sd_core_ops *core;
	const struct fimc_is_sd_video_ops *video;
};

/* Same result as v4l2_subdev_call(): -ENODEV, -ENOIOCTLCMD or the op's. */
#define fimc_is_subdev_call(sd, o, f, args...)				\
({									\
	struct v4l2_subdev *__sd = (sd);				\
	const struct fimc_is_sd_ops *__ops;				\
	int __result;							\
									\
	if (!__sd) {							\
		__result = -ENODEV;					\
	} else {							\
		__ops = container_of(__sd->ops, struct fimc_is_sd_ops,	\
				     v4l2);				\
		if (__ops->o && __ops->o->f)				\
			__result = __ops->o->f(__sd, ##args);		\
		else							\
			__result = -ENOIOCTLCMD;			\
	}								\
	__result;							\
})

#endif
