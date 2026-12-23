/*
 *  Copyright (C) 2012, Samsung Electronics Co. Ltd. All Rights Reserved.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 */
#include "ssp.h"
#include <linux/iio/iio.h>
#include <linux/math64.h>
#include <linux/string.h>

#define BATCH_IOCTL_MAGIC		0xFC

struct batch_config {
	int64_t timeout;
	int64_t delay;
	int flag;
};

/*************************************************************************/
/* SSP data delay function                                              */
/*************************************************************************/

int get_msdelay(int64_t dDelayRate)
{
	return div_s64(dDelayRate, 1000000);
}

static s32 SettingVDIS_Support(struct ssp_data *data, int64_t *dNewDelay)
{
	s32 dMsDelay = 0;
	int64_t NewDelay = *dNewDelay;


	if ((NewDelay == CAMERA_GYROSCOPE_SYNC || NewDelay == CAMERA_GYROSCOPE_VDIS_SYNC)
		&& !data->IsVDIS_Enabled) {
		data->IsVDIS_Enabled = true;
		data->ts_stacked_cnt = 0;
		send_vdis_flag(data, data->IsVDIS_Enabled);
	} else if (!(NewDelay == CAMERA_GYROSCOPE_SYNC || NewDelay == CAMERA_GYROSCOPE_VDIS_SYNC)
		&& data->IsVDIS_Enabled) {
		data->IsVDIS_Enabled = false;
		data->ts_stacked_cnt = 0;
		send_vdis_flag(data, data->IsVDIS_Enabled);
	}
	if (NewDelay == CAMERA_GYROSCOPE_SYNC) {
		*dNewDelay = CAMERA_GYROSCOPE_SYNC_DELAY;
		data->cameraGyroSyncMode = true;
	} else if (NewDelay == CAMERA_GYROSCOPE_VDIS_SYNC) {
		*dNewDelay = CAMERA_GYROSCOPE_VDIS_SYNC_DELAY;
		data->cameraGyroSyncMode = true;
	} else {
		data->cameraGyroSyncMode = false;
		if ((data->adDelayBuf[GYROSCOPE_SENSOR] == NewDelay)
			&& (data->aiCheckStatus[GYROSCOPE_SENSOR] == RUNNING_SENSOR_STATE)) {
			pr_err("[SSP] same delay ignored!\n");
			return 0;
		}
	}

	if ((data->cameraGyroSyncMode == true) && (data->aiCheckStatus[GYROSCOPE_SENSOR] == RUNNING_SENSOR_STATE)) {
		if (data->adDelayBuf[GYROSCOPE_SENSOR] == NewDelay)
			return 0;
	}

	dMsDelay = get_msdelay(*dNewDelay);
	return dMsDelay;
}

static void enable_sensor(struct ssp_data *data,
	int iSensorType, int64_t dNewDelay)
{
	u8 uBuf[9];
	u64 uNewEnable = 0;
	s32 maxBatchReportLatency = 0;
	s8 batchOptions = 0;
	int64_t dTempDelay = data->adDelayBuf[iSensorType];
	s32 dMsDelay = get_msdelay(dNewDelay);
	int ret = 0;

	// SUPPORT CAMERA SYNC ++++++
	if (iSensorType == GYROSCOPE_SENSOR) {
		dMsDelay = SettingVDIS_Support(data, &dNewDelay);
		if (dMsDelay == 0)
			return;
	}
	// SUPPORT CAMERA SYNC -----

	data->adDelayBuf[iSensorType] = dNewDelay;
	maxBatchReportLatency = data->batchLatencyBuf[iSensorType];
	batchOptions = data->batchOptBuf[iSensorType];

	switch (data->aiCheckStatus[iSensorType]) {
	case ADD_SENSOR_STATE:
		ssp_dbg("[SSP]: %s - add %llu, New = %lldns\n",
			 __func__, 1ULL << iSensorType, dNewDelay);

		if (iSensorType == PROXIMITY_SENSOR) {
			get_proximity_threshold(data);
			proximity_open_calibration(data);
			set_proximity_threshold(data);
			data->sensor_dump_flag_proximity = true;
		}

		if (iSensorType == PROXIMITY_ALERT_SENSOR) {
			set_proximity_alert_threshold(data);
		}

		if(iSensorType == LIGHT_SENSOR || iSensorType == LIGHT_IR_SENSOR) {
			data->light_log_cnt = 0;
			data->light_ir_log_cnt = 0;

		}
		if(iSensorType == LIGHT_SENSOR)
		{
			data->sensor_dump_cnt_light = 0;
			data->sensor_dump_flag_light = true;
		}


		memcpy(&uBuf[0], &dMsDelay, 4);
		memcpy(&uBuf[4], &maxBatchReportLatency, 4);
		uBuf[8] = batchOptions;

		if (iSensorType == TEMPERATURE_HUMIDITY_SENSOR &&
			dMsDelay == 10000)
			pr_info("[SSP] Skip Add Temphumidity Sensor\n");
		else
			ret = send_instruction(data, ADD_SENSOR,
				iSensorType, uBuf, 9);
		pr_info("[SSP], delay %d, timeout %d, flag=%d, ret%d \n",
			dMsDelay, maxBatchReportLatency, uBuf[8], ret);
		if (ret <= 0) {
			uNewEnable =
				(u64)atomic64_read(&data->aSensorEnable)
				& (~(u64)(1ULL << iSensorType));
			atomic64_set(&data->aSensorEnable, uNewEnable);

			data->aiCheckStatus[iSensorType] = NO_SENSOR_STATE;
			break;
		}

		data->aiCheckStatus[iSensorType] = RUNNING_SENSOR_STATE;

		break;
	case RUNNING_SENSOR_STATE:
		if (get_msdelay(dTempDelay)
			== get_msdelay(data->adDelayBuf[iSensorType]))
			break;

		ssp_dbg("[SSP]: %s - Change %llu, New = %lldns\n",
			__func__, 1ULL << iSensorType, dNewDelay);

		memcpy(&uBuf[0], &dMsDelay, 4);
		memcpy(&uBuf[4], &maxBatchReportLatency, 4);
		uBuf[8] = batchOptions;
		send_instruction(data, CHANGE_DELAY, iSensorType, uBuf, 9);

		break;
	default:
		data->aiCheckStatus[iSensorType] = ADD_SENSOR_STATE;
	}
}

static void change_sensor_delay(struct ssp_data *data,
	int iSensorType, int64_t dNewDelay)
{
	u8 uBuf[9];
	s32 maxBatchReportLatency = 0;
	s8 batchOptions = 0;
	int64_t dTempDelay = data->adDelayBuf[iSensorType];
	s32 dMsDelay = get_msdelay(dNewDelay);

	// SUPPORT CAMERA SYNC ++++++
	if (iSensorType == GYROSCOPE_SENSOR) {
		dMsDelay = SettingVDIS_Support(data, &dNewDelay);
		if (dMsDelay == 0)
			return;
	}
	// SUPPORT CAMERA SYNC -----

	data->adDelayBuf[iSensorType] = dNewDelay;
	data->batchLatencyBuf[iSensorType] = maxBatchReportLatency;
	data->batchOptBuf[iSensorType] = batchOptions;

	switch (data->aiCheckStatus[iSensorType]) {
	case RUNNING_SENSOR_STATE:
		if (get_msdelay(dTempDelay)
			== get_msdelay(data->adDelayBuf[iSensorType]))
			break;

		ssp_dbg("[SSP]: %s - Change %llu, New = %lldns\n",
			__func__, 1ULL << iSensorType, dNewDelay);

		memcpy(&uBuf[0], &dMsDelay, 4);
		memcpy(&uBuf[4], &maxBatchReportLatency, 4);
		uBuf[8] = batchOptions;
		send_instruction(data, CHANGE_DELAY, iSensorType, uBuf, 9);

		break;
	default:
		break;
	}
}

/*************************************************************************/
/* SSP data enable function                                              */
/*************************************************************************/

static int ssp_remove_sensor(struct ssp_data *data,
	unsigned int uChangedSensor, u64 uNewEnable)
{
	u8 uBuf[4];
	int64_t dSensorDelay = data->adDelayBuf[uChangedSensor];

	ssp_dbg("[SSP]: %s - remove sensor = %lld, current state = %lld\n",
		__func__, (u64)(1ULL << uChangedSensor), uNewEnable);

	data->adDelayBuf[uChangedSensor] = DEFUALT_POLLING_DELAY;
	data->batchLatencyBuf[uChangedSensor] = 0;
	data->batchOptBuf[uChangedSensor] = 0;

	if (uChangedSensor == ORIENTATION_SENSOR) {
		if (!(atomic64_read(&data->aSensorEnable)
			& (1 << ACCELEROMETER_SENSOR))) {
			uChangedSensor = ACCELEROMETER_SENSOR;
		} else {
			change_sensor_delay(data, ACCELEROMETER_SENSOR,
				data->adDelayBuf[ACCELEROMETER_SENSOR]);
			return 0;
		}
	} else if (uChangedSensor == ACCELEROMETER_SENSOR) {
		if (atomic64_read(&data->aSensorEnable)
			& (1 << ORIENTATION_SENSOR)) {
			change_sensor_delay(data, ORIENTATION_SENSOR,
				data->adDelayBuf[ORIENTATION_SENSOR]);
			return 0;
		}
	} else if (uChangedSensor == GYROSCOPE_SENSOR) {
		data->cameraGyroSyncMode = false;
		if (data->IsVDIS_Enabled) {
			data->IsVDIS_Enabled = false;
			send_vdis_flag(data, data->IsVDIS_Enabled);
		}
	} else if(uChangedSensor == PROXIMITY_SENSOR)	{
		data->sensor_dump_flag_proximity = false;
	} else if(uChangedSensor == LIGHT_SENSOR)	{
		data->sensor_dump_flag_light = false;
	}

	if (!data->bSspShutdown)
		if (atomic64_read(&data->aSensorEnable) & (1ULL << uChangedSensor)) {
			s32 dMsDelay = get_msdelay(dSensorDelay);
			memcpy(&uBuf[0], &dMsDelay, 4);

			send_instruction(data, REMOVE_SENSOR,
				uChangedSensor, uBuf, 4);
		}
	data->aiCheckStatus[uChangedSensor] = NO_SENSOR_STATE;

	return 0;
}

/*************************************************************************/
/* ssp Sysfs                                                             */
/*************************************************************************/

static ssize_t show_enable_irq(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	ssp_dbg("[SSP]: %s - %d\n", __func__, !data->bSspShutdown);

	return sprintf(buf, "%d\n", !data->bSspShutdown);
}

static ssize_t set_enable_irq(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	u8 dTemp;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtou8(buf, 10, &dTemp) < 0)
		return -1;

	pr_info("[SSP] %s - %d start\n", __func__, dTemp);
	mutex_lock(&data->ssp_enable_mutex);
	if (dTemp) {
		reset_mcu(data);
		enable_debug_timer(data);
	} else if (!dTemp) {
		disable_debug_timer(data);
		ssp_enable(data, 0);
	} else
		pr_err("[SSP] %s - invalid value\n", __func__);
	mutex_unlock(&data->ssp_enable_mutex);
	pr_info("[SSP] %s - %d end\n", __func__, dTemp);
	return size;
}

static ssize_t show_sensors_enable(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	ssp_dbg("[SSP]: %s - cur_enable = %llu\n", __func__,
		 (u64)(atomic64_read(&data->aSensorEnable)));

	return sprintf(buf, "%llu\n", (u64)(atomic64_read(&data->aSensorEnable)));
}

static ssize_t set_sensors_enable(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dTemp;
	int iRet;
	u64 uNewEnable = 0;
	unsigned int uChangedSensor = 0;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dTemp) < 0)
		return -EINVAL;

	uNewEnable = (u64)dTemp;
	ssp_dbg("[SSP]: %s - new_enable = %llu, old_enable = %llu\n", __func__,
		 uNewEnable, (u64)atomic64_read(&data->aSensorEnable));

	if ((uNewEnable != atomic64_read(&data->aSensorEnable)) &&
		!(data->uSensorState & (uNewEnable - atomic64_read(&data->aSensorEnable)))) {
		pr_info("[SSP] %s - %llu is not connected(sensortate: 0x%llx)\n",
			__func__, uNewEnable - atomic64_read(&data->aSensorEnable), data->uSensorState);
		return -EINVAL;
	}

	if (uNewEnable == atomic64_read(&data->aSensorEnable))
		return size;

	mutex_lock(&data->enable_mutex);
	for (uChangedSensor = 0; uChangedSensor < SENSOR_MAX; uChangedSensor++) {
		if ((atomic64_read(&data->aSensorEnable) & (1ULL << uChangedSensor))
			!= (uNewEnable & (1ULL << uChangedSensor))) {

			if (!(uNewEnable & (1ULL << uChangedSensor))) {
				data->reportedData[uChangedSensor] = false;
				ssp_remove_sensor(data, uChangedSensor,
					uNewEnable); /* disable */
			} else { /* Change to ADD_SENSOR_STATE from KitKat */
				if (data->aiCheckStatus[uChangedSensor] == INITIALIZATION_STATE) {
					if (uChangedSensor == ACCELEROMETER_SENSOR) {
						accel_open_calibration(data);
						iRet = set_accel_cal(data);
						if (iRet < 0)
							pr_err("[SSP]: %s - set_accel_cal failed %d\n", __func__, iRet);
					}
					else if (uChangedSensor == PRESSURE_SENSOR)
						pressure_open_calibration(data);
					else if (uChangedSensor == PROXIMITY_SENSOR) {
						get_proximity_threshold(data);
						proximity_open_calibration(data);
						set_proximity_threshold(data);
					}
					else if(uChangedSensor == PROXIMITY_ALERT_SENSOR)
					{
						set_proximity_alert_threshold(data);
					}
				}
				data->aiCheckStatus[uChangedSensor] = ADD_SENSOR_STATE;
				enable_sensor(data, uChangedSensor, data->adDelayBuf[uChangedSensor]);
			}
			break;
		}
	}
	atomic64_set(&data->aSensorEnable, uNewEnable);
	mutex_unlock(&data->enable_mutex);

	return size;
}

static ssize_t set_flush(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dTemp;
	u8 sensor_type = 0;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dTemp) < 0)
		return -EINVAL;

	sensor_type = (u8)dTemp;
	if (!(atomic64_read(&data->aSensorEnable) & (1ULL << sensor_type)))
		return -EINVAL;

	if (flush(data, sensor_type) < 0) {
		pr_err("[SSP] ssp returns error for flush(%x)\n", sensor_type);
		return -EINVAL;
	}

	return size;
}

static ssize_t show_shake_cam(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);
	int enabled = 0;

	if ((atomic64_read(&data->aSensorEnable) & (1 << SHAKE_CAM)))
		enabled = 1;

	return sprintf(buf, "%d\n", enabled);
}

static ssize_t set_shake_cam(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	struct ssp_data *data = dev_get_drvdata(dev);
	unsigned long enable = 0;
	unsigned char buffer[4];
	u64 uNewEnable;
	s32 dMsDelay = 20;

	if (kstrtoul(buf, 10, &enable))
		return -EINVAL;

	memcpy(&buffer[0], &dMsDelay, 4);

	if (enable) {
		send_instruction(data, ADD_SENSOR, SHAKE_CAM,
				buffer, sizeof(buffer));
		uNewEnable =
			(u64)atomic64_read(&data->aSensorEnable)
			| ((u64)(1 << SHAKE_CAM));
	} else {
		send_instruction(data, REMOVE_SENSOR, SHAKE_CAM,
				buffer, sizeof(buffer));
		uNewEnable =
			(u64)atomic64_read(&data->aSensorEnable)
			& (~(u64)(1 << SHAKE_CAM));
	}

	atomic64_set(&data->aSensorEnable, uNewEnable);
	return size;
}

static int get_index_by_name(struct iio_dev *indio_dev, struct ssp_data *data)
{
	int i = 0, index = -1;

	for (i = 0; i < SENSOR_MAX; i++) {
		if (data->indio_dev[i] != NULL && strcmp(data->indio_dev[i]->name, indio_dev->name) == 0) {
			index = i;
			break;
		}
	}

	return index;
}

static ssize_t show_sensor_delay(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ssp_data *data = dev_get_drvdata(dev);
	int index = get_index_by_name(indio_dev, data);

	if (index < 0)
		return -ENODEV;

	return sysfs_emit(buf, "%lld\n", data->adDelayBuf[index]);
}

static ssize_t set_sensor_delay(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t size)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct ssp_data *data = dev_get_drvdata(dev);
	int index = get_index_by_name(indio_dev, data);
	int64_t delay = 0;

	if (kstrtoll(buf, 10, &delay) < 0)
		return -EINVAL;

	if (index < 0)
		return -ENODEV;

	change_sensor_delay(data, index, delay);

	pr_info("[SSP]: %s, dev_name = %s index = %d\n", __func__, indio_dev->name, index);
	return size;
}

static ssize_t show_acc_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[ACCELEROMETER_SENSOR]);
}

static ssize_t set_acc_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	if ((atomic64_read(&data->aSensorEnable) & (1 << ORIENTATION_SENSOR)) &&
		(data->adDelayBuf[ORIENTATION_SENSOR] < dNewDelay))
		data->adDelayBuf[ACCELEROMETER_SENSOR] = dNewDelay;
	else
		change_sensor_delay(data, ACCELEROMETER_SENSOR, dNewDelay);

	return size;
}

static ssize_t show_gyro_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[GYROSCOPE_SENSOR]);
}

static ssize_t set_gyro_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, GYROSCOPE_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_interrupt_gyro_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[INTERRUPT_GYRO_SENSOR]);
}

static ssize_t set_interrupt_gyro_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, INTERRUPT_GYRO_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_mag_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[GEOMAGNETIC_SENSOR]);
}

static ssize_t set_mag_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, GEOMAGNETIC_SENSOR, dNewDelay);

	return size;
}

static ssize_t show_uncal_mag_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
			data->adDelayBuf[GEOMAGNETIC_UNCALIB_SENSOR]);
}

static ssize_t set_uncal_mag_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, GEOMAGNETIC_UNCALIB_SENSOR, dNewDelay);

	return size;
}

static ssize_t show_rot_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[ROTATION_VECTOR]);
}

static ssize_t set_rot_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, ROTATION_VECTOR, dNewDelay);

	return size;
}

static ssize_t show_game_rot_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[GAME_ROTATION_VECTOR]);
}

static ssize_t set_game_rot_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, GAME_ROTATION_VECTOR, dNewDelay);

	return size;
}

static ssize_t show_step_det_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[STEP_DETECTOR]);
}

static ssize_t set_step_det_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, STEP_DETECTOR, dNewDelay);
	return size;
}

static ssize_t show_sig_motion_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[SIG_MOTION_SENSOR]);
}

static ssize_t set_sig_motion_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, SIG_MOTION_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_step_cnt_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[STEP_COUNTER]);
}

static ssize_t set_step_cnt_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, STEP_COUNTER, dNewDelay);
	return size;
}

static ssize_t show_prox_alert_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[PROXIMITY_ALERT_SENSOR]);
}

static ssize_t set_prox_alert_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, PROXIMITY_ALERT_SENSOR, dNewDelay);
	return size;
}


static ssize_t show_uncalib_gyro_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[GYRO_UNCALIB_SENSOR]);
}

static ssize_t set_uncalib_gyro_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, GYRO_UNCALIB_SENSOR, dNewDelay);

	return size;
}

static ssize_t show_pressure_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[PRESSURE_SENSOR]);
}

static ssize_t set_pressure_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, PRESSURE_SENSOR, dNewDelay);
	return size;
}


static ssize_t show_light_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[LIGHT_SENSOR]);
}

static ssize_t set_light_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, LIGHT_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_light_flicker_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[LIGHT_FLICKER_SENSOR]);
}

static ssize_t set_light_flicker_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, LIGHT_FLICKER_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_light_ir_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[LIGHT_IR_SENSOR]);
}

static ssize_t set_light_ir_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, LIGHT_IR_SENSOR, dNewDelay);
	return size;
}

static ssize_t show_prox_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n", data->adDelayBuf[PROXIMITY_SENSOR]);
}

static ssize_t set_prox_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -EINVAL;

	change_sensor_delay(data, PROXIMITY_SENSOR, dNewDelay);
	return size;
}


static ssize_t show_tilt_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[TILT_DETECTOR]);
}

static ssize_t set_tilt_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, TILT_DETECTOR, dNewDelay);
	return size;
}

static ssize_t show_pickup_delay(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);

	return sprintf(buf, "%lld\n",
		data->adDelayBuf[PICKUP_GESTURE]);
}

static ssize_t set_pickup_delay(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	int64_t dNewDelay;
	struct ssp_data *data  = dev_get_drvdata(dev);

	if (kstrtoll(buf, 10, &dNewDelay) < 0)
		return -1;

	change_sensor_delay(data, PICKUP_GESTURE, dNewDelay);
	return size;
}

static ssize_t ssp_sensorhub_voicel_pcmdump_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data = dev_get_drvdata(dev);
	int status = ssp_sensorhub_pcm_dump(data->hub_data);

	return sprintf(buf, "%s\n", (status ? "OK" : "NG"));
}



static DEVICE_ATTR(voice_pcmdump, S_IRUGO,
	ssp_sensorhub_voicel_pcmdump_show, NULL);

static struct device_attribute *voice_attrs[] = {
	&dev_attr_voice_pcmdump,
	NULL,
};

static void initialize_voice_sysfs(struct ssp_data *data)
{
	sensors_register(&data->voice_device, data, voice_attrs, "ssp_voice");
}

static void remove_voice_sysfs(struct ssp_data *data)
{
	sensors_unregister(data->voice_device, voice_attrs);
}
// for data injection
static ssize_t show_data_injection_enable(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);
	return sprintf(buf, "%d\n", data->data_injection_enable);
}

static ssize_t set_data_injection_enable(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	struct ssp_data *data = dev_get_drvdata(dev);
	struct ssp_msg *msg;
	unsigned int iRet;
	int64_t buffer;

	if (kstrtoll(buf, 10, &buffer) < 0)
		return -EINVAL;

	if (buffer != 1 && buffer != 0)
		return -EINVAL;

	data->data_injection_enable = buffer;

	msg = kzalloc(sizeof(*msg), GFP_KERNEL);
	if (msg == NULL) {
		pr_err("[SSP]: %s - failed to allocate memory\n", __func__);
		return FAIL;
	}
	msg->cmd = MSG2SSP_AP_DATA_INJECTION_MODE_ON_OFF;
	msg->length = 1;
	msg->options = AP2HUB_WRITE;
	msg->buffer = (char *) kzalloc(1, GFP_KERNEL);
	if ((msg->buffer) == NULL) {
		pr_err("[SSP]: %s - failed to allocate memory\n", __func__);
		kfree(msg);
		return FAIL;
	}
	msg->free_buffer = 1;

	msg->buffer[0] = data->data_injection_enable;

	iRet = ssp_spi_async(data, msg);

	if (iRet != SUCCESS) {
		pr_err("[SSP]: %s - Data Injection Mode fail %d\n", __func__, iRet);
		return iRet;
	}

	pr_info("[SSP] %s Data Injection Mode Success %d data_injection_enable %d\n",
		__func__, iRet, data->data_injection_enable);
	return size;
}


static ssize_t show_sensor_state(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);
	return sprintf(buf, "%s\n", data->sensor_state);
}

static ssize_t show_timestamp_factor(struct device *dev,
	struct device_attribute *attr, char *buf){
	struct ssp_data *data = dev_get_drvdata(dev);
	return sprintf(buf, "%lld\n", data->timestamp_factor);
}

static ssize_t set_timestamp_factor(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	struct ssp_data *data = dev_get_drvdata(dev);
	int64_t timestamp_factor = 0;

	if (kstrtoll(buf, 10, &timestamp_factor) < 0)
		return -1;

	data->timestamp_factor = (u64)timestamp_factor;
	return size;
}

/*
 * /sys/class/sec/sensorhub/mcu_power: the location hub daemon's
 * "GpioNPowerPath".  On models with a switched MCU supply or enable pin
 * Samsung's driver switches it here; this phone has neither, so as in the
 * stock kernel reads are empty and writes change nothing.
 */
static ssize_t show_mcu_power(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	return 0;
}

static ssize_t set_mcu_power(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	long long enable = 0;

	if (kstrtoll(buf, 8, &enable) < 0)
		return -EINVAL;

	pr_info("[SSP] %s(%lld): no individual power source for the sensor hub\n",
		__func__, enable);
	return size;
}

static ssize_t set_ssp_control(struct device *dev,
   struct device_attribute *attr, const char *buf, size_t size)
{
   printk("[SSP] SSP_CONTROL : %s \n", buf);

   if (strstr(buf, SSP_DEBUG_TIME_FLAG_ON)) {
	   ssp_debug_time_flag = true;
   } else if(strstr(buf, SSP_DEBUG_TIME_FLAG_OFF)){
	   ssp_debug_time_flag = false;
	}

   return size;
}


static ssize_t sensor_dump_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);
	int types[] = SENSOR_DUMP_SENSOR_LIST;
	char str_no_sensor_dump[] = "there is no sensor dump";
	int i=0, ret;
	char* sensor_dump;
	char temp[sensor_dump_length(DUMPREGISTER_MAX_SIZE)+LENGTH_SENSOR_TYPE_MAX+2]={0,};

	sensor_dump = (char *)kzalloc((sensor_dump_length(DUMPREGISTER_MAX_SIZE)+LENGTH_SENSOR_TYPE_MAX+3)*(ARRAY_SIZE(types)), GFP_KERNEL);

	for (i = 0; i < ARRAY_SIZE(types); i++) {

		if (data->sensor_dump[types[i]] != NULL) {
			snprintf(temp, (int)strlen(data->sensor_dump[types[i]])+LENGTH_SENSOR_TYPE_MAX+3,
				"%3d\n%s\n\n",/* %3d -> 3 : LENGTH_SENSOR_TYPE_MAX */
				types[i], data->sensor_dump[types[i]]);
			strcpy(&sensor_dump[(int)strlen(sensor_dump)], temp);
		}
	}

	if((int)strlen(sensor_dump) == 0)
		ret = snprintf(buf, (int)strlen(str_no_sensor_dump)+1, "%s\n",str_no_sensor_dump);
	else
		ret = snprintf(buf, (int)strlen(sensor_dump)+1, "%s\n", sensor_dump);

	kfree(sensor_dump);

	return ret;
}

static ssize_t sensor_dump_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t size)
{
	struct ssp_data *data  = dev_get_drvdata(dev);
	int sensor_type, ret;
	char name[LENGTH_SENSOR_NAME_MAX+1] ={0,};

	sscanf(buf, "%30s", name);		/* 30 : LENGTH_SENSOR_NAME_MAX */

	if((strcmp(name, "all")) == 0)
	{
		ret = send_all_sensor_dump_command(data);
	}
	else
	{
		if(strcmp(name, "accelerometer") == 0)
			sensor_type = ACCELEROMETER_SENSOR;
		else if(strcmp(name, "gyroscope") == 0)
			sensor_type = GYROSCOPE_SENSOR;
		else if(strcmp(name, "magnetic") == 0)
			sensor_type = GEOMAGNETIC_UNCALIB_SENSOR;
		else if(strcmp(name, "pressure") == 0)
			sensor_type = PRESSURE_SENSOR;
		else if(strcmp(name, "proximity") == 0)
			sensor_type = PROXIMITY_SENSOR;
		else if(strcmp(name, "light") == 0)
			sensor_type = LIGHT_SENSOR;
		else
		{
			pr_err("[SSP] %s - is not supported : %s",__func__,buf);
			sensor_type = -1;
			return -EINVAL;
		}
		ret = send_sensor_dump_command(data,sensor_type);
	}

	return (ret == SUCCESS)? size : ret;
}


static ssize_t reset_info_show(struct device *dev,
	struct device_attribute *attr, char *buf)
{
	struct ssp_data *data  = dev_get_drvdata(dev);
	int ret = 0;
	int totalLen = 0;

	totalLen = (int)strlen(data->resetInfo)
		+ (data->IsGpsWorking ? (int)strlen("GPS ON ") : (int)strlen("GPS OFF "));

	if ((int)strlen(data->resetInfo))
		ret = snprintf(buf, totalLen + 1, "%s%s",
			(data->IsGpsWorking ? "GPS ON " : "GPS OFF "), data->resetInfo);
	else
		ret =  snprintf(buf, totalLen + 1, "%s", (data->IsGpsWorking ? "GPS ON " : "GPS OFF "));

	memset(data->resetInfo, 0, ARRAY_SIZE(data->resetInfo));

	return ret;
}

static DEVICE_ATTR(poll_delay, 0664, show_sensor_delay, set_sensor_delay);

static DEVICE_ATTR(mcu_rev, 0444, mcu_revision_show, NULL);
static DEVICE_ATTR(mcu_name, 0444, mcu_model_name_show, NULL);
static DEVICE_ATTR(mcu_reset, 0444, mcu_reset_show, NULL);
static DEVICE_ATTR(mcu_test, 0664,
	mcu_factorytest_show, mcu_factorytest_store);
static DEVICE_ATTR(mcu_sleep_test, S_IRUGO | S_IWUSR | S_IWGRP,
	mcu_sleep_factorytest_show, mcu_sleep_factorytest_store);
static DEVICE_ATTR(enable, S_IRUGO | S_IWUSR | S_IWGRP,
	show_sensors_enable, set_sensors_enable);
static DEVICE_ATTR(enable_irq, S_IRUGO | S_IWUSR | S_IWGRP,
	show_enable_irq, set_enable_irq);
static DEVICE_ATTR(accel_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_acc_delay, set_acc_delay);
static DEVICE_ATTR(gyro_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_gyro_delay, set_gyro_delay);
static DEVICE_ATTR(uncalib_gyro_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_uncalib_gyro_delay, set_uncalib_gyro_delay);
static DEVICE_ATTR(mag_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_mag_delay, set_mag_delay);
static DEVICE_ATTR(uncal_mag_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_uncal_mag_delay, set_uncal_mag_delay);
static DEVICE_ATTR(rot_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_rot_delay, set_rot_delay);
static DEVICE_ATTR(game_rot_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_game_rot_delay, set_game_rot_delay);
static DEVICE_ATTR(step_det_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_step_det_delay, set_step_det_delay);
static DEVICE_ATTR(pressure_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_pressure_delay, set_pressure_delay);
static DEVICE_ATTR(ssp_flush, S_IWUSR | S_IWGRP,
	NULL, set_flush);
static DEVICE_ATTR(shake_cam, S_IRUGO | S_IWUSR | S_IWGRP,
	show_shake_cam, set_shake_cam);
static DEVICE_ATTR(tilt_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_tilt_delay, set_tilt_delay);
static DEVICE_ATTR(pickup_poll_delay, S_IRUGO | S_IWUSR | S_IWGRP,
	show_pickup_delay, set_pickup_delay);
static struct device_attribute dev_attr_light_poll_delay
	= __ATTR(light_poll_delay, 0664, show_light_delay, set_light_delay);
static struct device_attribute dev_attr_light_ir_poll_delay
	= __ATTR(light_ir_poll_delay, 0664, show_light_ir_delay, set_light_ir_delay);
static struct device_attribute dev_attr_light_flicker_poll_delay
	= __ATTR(light_flicker_poll_delay, 0664, show_light_flicker_delay, set_light_flicker_delay);
static struct device_attribute dev_attr_interrupt_gyro_poll_delay
	= __ATTR(interrupt_gyro_poll_delay, 0664, show_interrupt_gyro_delay, set_interrupt_gyro_delay);
static struct device_attribute dev_attr_prox_poll_delay
	= __ATTR(prox_poll_delay, 0664,	show_prox_delay, set_prox_delay);
static struct device_attribute dev_attr_sig_motion_poll_delay
	= __ATTR(sig_motion_poll_delay, 0664, show_sig_motion_delay, set_sig_motion_delay);
static struct device_attribute dev_attr_step_cnt_poll_delay
	= __ATTR(step_cnt_poll_delay, 0664, show_step_cnt_delay, set_step_cnt_delay);
static struct device_attribute dev_attr_prox_alert_poll_delay
	= __ATTR(prox_alert_poll_delay, 0664, show_prox_alert_delay, set_prox_alert_delay);

// for data injection
static DEVICE_ATTR(data_injection_enable, S_IRUGO | S_IWUSR | S_IWGRP,
	show_data_injection_enable, set_data_injection_enable);

static DEVICE_ATTR(timestamp_factor, S_IRUGO | S_IWUSR | S_IWGRP,
	show_timestamp_factor, set_timestamp_factor);


static DEVICE_ATTR(ssp_control, S_IWUSR | S_IWGRP, NULL, set_ssp_control);
static DEVICE_ATTR(sensor_dump, 0664,
	sensor_dump_show, sensor_dump_store);
static DEVICE_ATTR(reset_info, 0440, reset_info_show, NULL);



static DEVICE_ATTR(sensor_state, S_IRUGO, show_sensor_state, NULL);
static DEVICE_ATTR(mcu_power, 0664, show_mcu_power, set_mcu_power);

static struct device_attribute *mcu_attrs[] = {
	&dev_attr_enable,
	&dev_attr_mcu_rev,
	&dev_attr_mcu_name,
	&dev_attr_mcu_test,
	&dev_attr_mcu_reset,
	&dev_attr_mcu_sleep_test,
	&dev_attr_enable_irq,
	&dev_attr_accel_poll_delay,
	&dev_attr_gyro_poll_delay,
	&dev_attr_uncalib_gyro_poll_delay,
	&dev_attr_mag_poll_delay,
	&dev_attr_uncal_mag_poll_delay,
	&dev_attr_rot_poll_delay,
	&dev_attr_game_rot_poll_delay,
	&dev_attr_step_det_poll_delay,
	&dev_attr_pressure_poll_delay,
	&dev_attr_tilt_poll_delay,
	&dev_attr_pickup_poll_delay,
	&dev_attr_ssp_flush,
	&dev_attr_shake_cam,
	&dev_attr_light_poll_delay,
	&dev_attr_light_ir_poll_delay,
	&dev_attr_light_flicker_poll_delay,
	&dev_attr_interrupt_gyro_poll_delay,
	&dev_attr_prox_poll_delay,
	&dev_attr_sig_motion_poll_delay,
	&dev_attr_step_cnt_poll_delay,
	&dev_attr_prox_alert_poll_delay,
	&dev_attr_data_injection_enable,
	&dev_attr_sensor_state,
	&dev_attr_timestamp_factor,
	&dev_attr_ssp_control,
	&dev_attr_sensor_dump,
	&dev_attr_reset_info,
	NULL,
};

static long ssp_batch_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct ssp_data *data
		= container_of(file->private_data,
			struct ssp_data, batch_io_device);

	struct batch_config batch;

	void __user *argp = (void __user *)arg;
	int retries = 2;
	int ret = 0;
	int sensor_type, ms_delay;
	int64_t dNewDelay = 0;
	int timeout_ms = 0;
	u8 uBuf[9];

	sensor_type = (cmd & 0xFF);

	if(sensor_type >= SENSOR_MAX){
		pr_err("[SSP] Invalid sensor_type %d\n", sensor_type);
		return -EINVAL;
	}

	if ((cmd >> 8 & 0xFF) != BATCH_IOCTL_MAGIC) {
		pr_err("[SSP] Invalid BATCH CMD %x\n", cmd);
		return -EINVAL;
	}

	while (retries--) {
		ret = copy_from_user(&batch, argp, sizeof(batch));
		if (likely(!ret))
			break;
	}
	if (unlikely(ret)) {
		pr_err("[SSP] batch ioctl err(%d)\n", ret);
		return -EINVAL;
	}
	dNewDelay = batch.delay;
	ms_delay = get_msdelay(batch.delay);
	timeout_ms = div_s64(batch.timeout, 1000000);
	memcpy(&uBuf[0], &ms_delay, 4);
	memcpy(&uBuf[4], &timeout_ms, 4);
	uBuf[8] = batch.flag;

	// SUPPORT CAMERA SYNC ++++++
	if (sensor_type == GYROSCOPE_SENSOR) {
		ms_delay = SettingVDIS_Support(data, &dNewDelay);
		if (ms_delay == 0)
			return 0;
		memcpy(&uBuf[0], &ms_delay, 4);
	}
	// SUPPORT CAMERA SYNC -----

	if (batch.timeout){ /* add or dry */

		if(!(batch.flag & SENSORS_BATCH_DRY_RUN)) { /* real batch, NOT DRY, change delay */
			ret = 1;
			/* if sensor is not running state, enable will be called.
			   MCU return fail when receive chage delay inst during NO_SENSOR STATE */
			if (data->aiCheckStatus[sensor_type] == RUNNING_SENSOR_STATE) {
				ret = send_instruction(data, CHANGE_DELAY, sensor_type, uBuf, 9);
			}
			if (ret > 0) { // ret 1 is success
				data->batchOptBuf[sensor_type] = (u8)batch.flag;
				data->batchLatencyBuf[sensor_type] = timeout_ms;
				data->adDelayBuf[sensor_type] = dNewDelay;
			}
		} else { /* real batch, DRY RUN */
			ret = send_instruction(data, CHANGE_DELAY, sensor_type, uBuf, 9);
			if (ret > 0) { // ret 1 is success
				data->batchOptBuf[sensor_type] = (u8)batch.flag;
				data->batchLatencyBuf[sensor_type] = timeout_ms;
				data->adDelayBuf[sensor_type] = dNewDelay;
			}
		}
	} else { /* remove batch or normal change delay, remove or add will be called. */

		if (!(batch.flag & SENSORS_BATCH_DRY_RUN)) { /* no batch, NOT DRY, change delay */
			data->batchOptBuf[sensor_type] = 0;
			data->batchLatencyBuf[sensor_type] = 0;
			data->adDelayBuf[sensor_type] = dNewDelay;
			if (data->aiCheckStatus[sensor_type] == RUNNING_SENSOR_STATE) {
				send_instruction(data, CHANGE_DELAY, sensor_type, uBuf, 9);
			}
		}
	}

	pr_info("[SSP] batch %d: delay %lld, timeout %lld, flag %d, ret %d \n",
		sensor_type, dNewDelay, batch.timeout, batch.flag, ret);
	if (!batch.timeout)
		return 0;
	if (ret <= 0)
		return -EINVAL;
	else
		return 0;
}


static const struct file_operations ssp_batch_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.unlocked_ioctl = ssp_batch_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static ssize_t ssp_data_injection_write(struct file *file, const char __user *buf,
				size_t count, loff_t *pos)
{
	struct ssp_data *data
		= container_of(file->private_data,
			struct ssp_data, ssp_data_injection_device);

	struct ssp_msg *msg;
	int ret = 0;
	char *send_buffer;
	unsigned int sensor_type = 0;
	int x = 0;

	if (unlikely(count < 4)) {
		pr_err("[SSP] %s data length err(%d) \n", __func__, (u32)count);
		return -EINVAL;
	}

	send_buffer = kzalloc(count * sizeof(char), GFP_KERNEL);
	if (unlikely(!send_buffer)) {
		pr_err("[SSP] %s allocate memory for kernel buffer err \n", __func__);
		return -ENOMEM;
	}

	ret = copy_from_user(send_buffer, buf, count);
	if (unlikely(ret)) {
		pr_err("[SSP] %s memcpy for kernel buffer err \n", __func__);
		ret = -EFAULT;
		goto exit;
	}

	pr_info("[SSP] %s count %d endable %d \n", __func__, (u32)count, data->data_injection_enable);

	// sensorhub sensor type is enum, HAL layer sensor type is 1 << sensor_type. So it needs to change to enum format.
	for(sensor_type = 0; sensor_type < SENSOR_MAX; sensor_type++)
	{
		if(send_buffer[0] == (1 << sensor_type))
		{
			send_buffer[0] = sensor_type; // sensor type change to enum format.
			pr_info("[SSP] %s sensor_type = %d %d \n", __func__, sensor_type, (1 << sensor_type));
			break;
		}
		if(sensor_type == SENSOR_MAX - 1)
		{
			pr_info("[SSP] %s there in no sensor_type \n", __func__);
		}
	}

	for(x = 0; x < count; x++)
	{
		pr_info("[SSP] %s Data Injection : %d 0x%x\n", __func__, send_buffer[x], send_buffer[x]);
	}


	// injection data send to sensorhub.
	msg = kzalloc(sizeof(*msg), GFP_KERNEL);
	if (msg == NULL) {
		pr_err("[SSP]: %s - failed to allocate memory\n", __func__);
		kfree(send_buffer);
		return -ENOMEM;
	}
	msg->cmd = MSG2SSP_AP_DATA_INJECTION_SEND;
	msg->length = count;
	msg->options = AP2HUB_WRITE;
	msg->buffer = (char *) kzalloc(count, GFP_KERNEL);
	if ((msg->buffer) == NULL) {
		pr_err("[SSP]: %s - failed to allocate memory\n", __func__);
		kfree(send_buffer);
		kfree(msg);
		return -ENOMEM;
	}
	msg->free_buffer = 1;

	memcpy(msg->buffer, send_buffer, count);

	ret = ssp_spi_async(data, msg);

	if (ret != SUCCESS) {
		pr_err("[SSP]: %s - Data Injection fail %d\n", __func__, ret);
		goto exit;
		//return ret;
	}

	pr_info("[SSP] %s Data Injection Success %d \n", __func__, ret);

exit:
	kfree(send_buffer);
	return ret >= 0 ? 0 : -1;
}

#if 0
static ssize_t ssp_data_injection_read(struct file *file, char __user *buf,
				size_t count, loff_t *pos)
{

	return 0;
}
#endif
static const struct file_operations ssp_data_injection_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.write = ssp_data_injection_write,

};


static void initialize_mcu_factorytest(struct ssp_data *data)
{
	sensors_register(&data->mcu_device, data, mcu_attrs, "ssp_sensor");
}

static void remove_mcu_factorytest(struct ssp_data *data)
{
	sensors_unregister(data->mcu_device, mcu_attrs);
}

int initialize_sysfs(struct ssp_data *data)
{
	int i = 0;

	data->sec_sensorhub_dev = sec_device_create(data, "sensorhub");
	if (IS_ERR(data->sec_sensorhub_dev)) {
		pr_err("[SSP] /sys/class/sec/sensorhub: %ld\n",
		       PTR_ERR(data->sec_sensorhub_dev));
		data->sec_sensorhub_dev = NULL;
	} else {
		if (device_create_file(data->sec_sensorhub_dev, &dev_attr_mcu_power))
			pr_err("[SSP] mcu_power: no file\n");
		if (sysfs_create_group(&data->sec_sensorhub_dev->kobj, &ssp_cal_group))
			pr_err("[SSP] factory_cal: no files\n");
	}

	for (i = 0; i < SENSOR_MAX; i++) {
		if (data->indio_dev[i] != NULL) {
			device_create_file(&data->indio_dev[i]->dev, &dev_attr_poll_delay);
		}
	}
	data->batch_io_device.minor = MISC_DYNAMIC_MINOR;
	data->batch_io_device.name = "batch_io";
	data->batch_io_device.fops = &ssp_batch_fops;
	if (misc_register(&data->batch_io_device))
		goto err_batch_io_dev;

	data->ssp_data_injection_device.minor = MISC_DYNAMIC_MINOR;
	data->ssp_data_injection_device.name = "ssp_data_injection";
	data->ssp_data_injection_device.fops = &ssp_data_injection_fops;
	if ((misc_register(&data->ssp_data_injection_device)) < 0)
		goto err_ssp_data_injection_device;

	initialize_accel_factorytest(data);
	initialize_gyro_factorytest(data);
	initialize_prox_factorytest(data);
	initialize_light_factorytest(data);
	initialize_pressure_factorytest(data);
	initialize_magnetic_factorytest(data);
	initialize_mcu_factorytest(data);

	/*snamy.jeong_0630 voice dump & data*/
	initialize_voice_sysfs(data);

	return SUCCESS;

err_ssp_data_injection_device:
	misc_deregister(&data->batch_io_device);
err_batch_io_dev:
	pr_err("[SSP] error init sysfs\n");
	return ERROR;
}

void remove_sysfs(struct ssp_data *data)
{
	int i;

	for (i = 0; i < SENSOR_MAX; i++)
		if (data->indio_dev[i] != NULL)
			device_remove_file(&data->indio_dev[i]->dev, &dev_attr_poll_delay);
	if (data->sec_sensorhub_dev) {
		sysfs_remove_group(&data->sec_sensorhub_dev->kobj, &ssp_cal_group);
		device_remove_file(data->sec_sensorhub_dev, &dev_attr_mcu_power);
		sec_device_destroy(data->sec_sensorhub_dev);
	}

	misc_deregister(&data->batch_io_device);

	misc_deregister(&data->ssp_data_injection_device);

	remove_accel_factorytest(data);
	remove_gyro_factorytest(data);
	remove_prox_factorytest(data);
	remove_light_factorytest(data);
	remove_pressure_factorytest(data);
	remove_magnetic_factorytest(data);
	remove_mcu_factorytest(data);
	/*snamy.jeong_0630 voice dump & data*/
	remove_voice_sysfs(data);

}
