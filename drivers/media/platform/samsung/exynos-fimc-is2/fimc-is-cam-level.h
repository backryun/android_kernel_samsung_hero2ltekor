/* SPDX-License-Identifier: GPL-2.0 */
/*
 * HERO2: the camera clock level of this kernel (not Samsung's code).
 * See fimc-is-cam-level.c.
 */
#ifndef FIMC_IS_CAM_LEVEL_H
#define FIMC_IS_CAM_LEVEL_H

#include <linux/device.h>
#include <linux/seq_file.h>

int fimc_is_cam_level_show(struct device *dev, struct seq_file *s);
int fimc_is_cam_level_lower(struct device *dev);
int fimc_is_cam_level_check(struct device *dev);
int fimc_is_cam_level_request(struct device *dev, u32 khz);

#endif
