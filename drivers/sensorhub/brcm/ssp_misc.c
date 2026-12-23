// SPDX-License-Identifier: GPL-2.0-or-later
/*
 *  Copyright (C) 2014, Samsung Electronics Co. Ltd. All Rights Reserved.
 */
#include "ssp.h"

/*
 * "Shake" events for the camera.  Samsung's camera driver registers a hook
 * here to quieten its autofocus while the phone is shaken; nothing registers
 * in this kernel, so the event is only kept.
 */
void report_shake_cam_data(struct ssp_data *data,
	struct sensor_value *shake_cam_data)
{
	data->buf[SHAKE_CAM].x = shake_cam_data->x;

	ssp_dbg("[SSP]: %s - shake = %d\n", __func__,
		(char)data->buf[SHAKE_CAM].x);
}
