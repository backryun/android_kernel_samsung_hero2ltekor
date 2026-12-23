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
#include <linux/gpio/consumer.h>
#include <linux/of.h>

#define NORMAL_SENSOR_STATE_K	0x3FEFF

struct mutex shutdown_lock;
bool ssp_debug_time_flag;

/* The one hub of the phone; bbd.c calls in without a device */
static struct ssp_data *ssp_data_g;

void ssp_enable(struct ssp_data *data, bool enable)
{
	if (enable == !data->bSspShutdown)
		return;

	pr_info("[SSP] %s, new enable = %d, old enable = %d\n",
		__func__, enable, !data->bSspShutdown);
	if (enable) {
		enable_irq(data->mcu_host_wake_irq);
		/* pr_info("[SSP_IRQ] enable irq (%d)",
				data->mcu_host_wake_irq);*/
	} else {
		disable_irq(data->mcu_host_wake_irq);
		/* pr_info("[SSP_IRQ] disable irq (%d)",
				data->mcu_host_wake_irq);*/
	}

	if (enable && data->bSspShutdown)
		data->bSspShutdown = false;
	else if (!enable && !data->bSspShutdown)
		data->bSspShutdown = true;
}

u64 get_current_timestamp(void)
{
	return ktime_get_boottime_ns();
}

/*************************************************************************/
/* initialize sensor hub						 */
/*************************************************************************/

static void initialize_variable(struct ssp_data *data)
{
	int iSensorIndex;

	data->cameraGyroSyncMode = false;
	data->ts_stacked_cnt = 0;
	data->ts_stacked_offset = 0;
	data->ts_irq_last = 0ULL;
	for (iSensorIndex = 0; iSensorIndex < SENSOR_MAX; iSensorIndex++) {
		data->adDelayBuf[iSensorIndex] = DEFUALT_POLLING_DELAY;
		data->batchLatencyBuf[iSensorIndex] = 0;
		data->batchOptBuf[iSensorIndex] = 0;
		data->aiCheckStatus[iSensorIndex] = INITIALIZATION_STATE;
		data->lastTimestamp[iSensorIndex] = 0;
        data->LastSensorTimeforReset[iSensorIndex] = 0;
		data->IsBypassMode[iSensorIndex] = 0;
		data->reportedData[iSensorIndex] = false;
		/* variables for conditional timestamp */
		data->first_sensor_data[iSensorIndex] = true;
		data->sensor_dump[iSensorIndex] = NULL;
	}

	atomic64_set(&data->aSensorEnable, 0);
	data->iLibraryLength = 0;
	data->uSensorState = NORMAL_SENSOR_STATE_K;
	data->uFactoryProxAvg[0] = 0;
	data->uMagCntlRegData = 1;

	data->uResetCnt = 0;
	data->uTimeOutCnt = 0;
	data->uComFailCnt = 0;
	data->uIrqCnt = 0;

	data->bFirstRef = true;
	data->bSspShutdown = true;
	data->bProximityRawEnabled = false;
	data->bGeomagneticRawEnabled = false;
	data->bBarcodeEnabled = false;
	data->bAccelAlert = false;
	data->bTimeSyncing = true;
	data->bHandlingIrq = false;
	data->resetting = false;

	data->accelcal.x = 0;
	data->accelcal.y = 0;
	data->accelcal.z = 0;

	data->gyrocal.x = 0;
	data->gyrocal.y = 0;
	data->gyrocal.z = 0;

	data->magoffset.x = 0;
	data->magoffset.y = 0;
	data->magoffset.z = 0;

	data->iPressureCal = 0;

	data->uProxCanc = 0;
	data->uProxHiThresh = data->uProxHiThresh_default;
	data->uProxLoThresh = data->uProxLoThresh_default;
	//for tmd4904
	data->uProxHiThresh_tmd4904 = data->uProxHiThresh_default_tmd4904;
	data->uProxLoThresh_tmd4904 = data->uProxLoThresh_default_tmd4904;

    data->uGyroDps = GYROSCOPE_DPS2000;
	data->uIr_Current = DEFUALT_IR_CURRENT;

	data->mcu_device = NULL;
	data->acc_device = NULL;
	data->gyro_device = NULL;
	data->mag_device = NULL;
	data->prs_device = NULL;
	data->prox_device = NULL;
	data->light_device = NULL;
	data->ges_device = NULL;

	data->voice_device = NULL;
	data->bMcuDumpMode = ssp_check_sec_dump_mode();
	INIT_LIST_HEAD(&data->pending_list);

	data->bbd_on_packet_wq =
		create_singlethread_workqueue("ssp_bbd_on_packet_wq");
	INIT_WORK(&data->work_bbd_on_packet, bbd_on_packet_work_func);

	data->bbd_mcu_ready_wq =
		create_singlethread_workqueue("ssp_bbd_mcu_ready_wq");
	INIT_WORK(&data->work_bbd_mcu_ready, bbd_mcu_ready_work_func);


	data->step_count_total = 0;
	data->sealevelpressure = 0;

	data->gyro_lib_state = GYRO_CALIBRATION_STATE_NOT_YET;
	/* HIFI batching wakeup */
	data->resumeTimestamp = 0;
	data->bIsResumed = false;
	data->bIsReset = false;
	initialize_function_pointer(data);
	data->uNoRespSensorCnt = 0;
	data->errorCount = 0;
	data->mcuCrashedCnt = 0;
    data->pktErrCnt = 0;
	data->mcuAbnormal = false;
    data->IsMcuCrashed = false;
	data->intendedMcuReset = false;

	data->timestamp_factor = 10; // initialize for 0.1%
	ssp_debug_time_flag = false;
    data->dhrAccelScaleRange = 0;
   	data->skipSensorData = 0;
	data->sensor_dump_cnt_light = 0;
	data->sensor_dump_flag_light = false;
	data->sensor_dump_flag_proximity = false;

	data->IsVDIS_Enabled = false;
}

int initialize_mcu(struct ssp_data *data)
{
	int iRet = 0;

	clean_pending_list(data);

	iRet = get_chipid(data);
	pr_info("[SSP] MCU device ID = %d, reading ID = %d\n", DEVICE_ID, iRet);
	if (iRet != DEVICE_ID) {
		if (iRet < 0) {
			pr_err("[SSP]: %s - MCU is not working : 0x%x\n",
				__func__, iRet);
		} else {
			pr_err("[SSP]: %s - MCU identification failed\n",
				__func__);
			iRet = -ENODEV;
		}
		goto out;
	}

	iRet = set_sensor_position(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - set_sensor_position failed\n", __func__);
		goto out;
	}

	iRet = set_glass_type(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - set_glass_type failed\n", __func__);
		goto out;
	}

	/* Hall IC threshold */
	if (data->hall_threshold[0]) {
		iRet = set_hall_threshold(data);
		if (iRet < 0) {
			pr_err("[SSP]: %s - set_hall_threshold failed\n",
				__func__);
			goto out;
		}
	}

	data->uSensorState = get_sensor_scanning_info(data);
	if (data->uSensorState == 0) {
		pr_err("[SSP]: %s - get_sensor_scanning_info failed\n",
			__func__);
		iRet = ERROR;
		goto out;
	}

	if (initialize_magnetic_sensor(data) < 0)
		pr_err("[SSP]: %s - initialize magnetic sensor failed\n",
			__func__);

	data->uCurFirmRev = get_firmware_rev(data);
	pr_info("[SSP] MCU Firm Rev : New = %8u\n",
		data->uCurFirmRev);

    data->dhrAccelScaleRange = get_accel_range(data);
    

/* hoi: il dan mak a */
out:
	return iRet;
}

static bbd_callbacks ssp_bbd_callbacks = {
// on_packet call-back func is used after N OS, drivers devided workqueue merge as one 
	.on_packet       = callback_bbd_on_packet,
	.on_packet_alarm = callback_bbd_on_packet_alarm,
	.on_control      = callback_bbd_on_control,
	.on_mcu_ready    = callback_bbd_on_mcu_ready,
	.on_mcu_reset    = callback_bbd_on_mcu_reset
};

/* HIFI Sensor */
void ssp_reset_batching_resources(struct ssp_data *data)
{
	u64 ts = get_current_timestamp();
	pr_err("[SSP_RST] reset triggered %lld\n",ts);
	data->ts_stacked_cnt = 0;
	data->ts_stacked_offset = 0;
	data->ts_irq_last = 0ULL;
	data->resumeTimestamp = 0;
	data->bIsResumed = false;
	memset(data->ts_index_buffer, 0, sizeof(u64)*SENSOR_MAX);
	memset(data->ts_prev_index, 0, sizeof(unsigned int)*SENSOR_MAX);
	data->ts_last_enable_cmd_time = 0;
	memset(data->ts_avg_buffer, 0,
		sizeof(u64) * SIZE_MOVING_AVG_BUFFER * SENSOR_MAX);
	memset(data->ts_avg_buffer_cnt, 0, sizeof(u8)*SENSOR_MAX);
	memset(data->ts_avg_buffer_idx, 0, sizeof(u8)*SENSOR_MAX);
	memset(data->ts_avg_buffer_sum, 0, sizeof(u64)*SENSOR_MAX);
	data->bIsReset = true;

	ts = get_current_timestamp();
	pr_err("[SSP_RST] reset finished %lld\n",ts);
}

static irqreturn_t ssp_mcu_host_wake_irq_handler(int irq, void *device)
{
	struct ssp_data *data = (struct ssp_data *) device;
	u64 timestamp = get_current_timestamp();
	
	/** HIFI Sensor **/
	/* Use buffer idx from 1 to 999, 0, 1 ... */
	data->ts_stacked_cnt = (data->ts_stacked_cnt + 1) % SIZE_TIMESTAMP_BUFFER;
	data->ts_index_buffer[data->ts_stacked_cnt] = timestamp;

	ssp_debug_time("[SSP_DEBUG_TIME_IRQ] ts_stacked_cnt - %d, timestamp - %lld diff - %lld\n", data->ts_stacked_cnt, timestamp, timestamp - data->ts_irq_last);
	data->ts_irq_last = timestamp;
	return IRQ_HANDLED;
}

static int ssp_parse_dt(struct device *dev, struct ssp_data *data)
{
	struct device_node *np = dev->of_node;
	int errorno = 0;
	u32 len, temp;
	int i;

	if (!np) {
		pr_err("[SSP] NO dt node!!\n");
		return errorno;
	}
	
	/*
	 * Samsung's driver also knows an MCU supply ("ssp-vdd-mcu-1p8") and
	 * an enable pin ("ssp-pwr-en") that user space switches through
	 * mcu_power.  This phone's device tree has neither: the hub is
	 * powered whenever the phone is.
	 */

	/* Second line from the hub: one edge per batch of samples */
	data->mcu_host_wake_int = devm_gpiod_get(dev, "batch-wake", GPIOD_IN);
	if (IS_ERR(data->mcu_host_wake_int))
		return dev_err_probe(dev, PTR_ERR(data->mcu_host_wake_int),
				     "batch-wake\n");

	if (of_property_read_u32(np, "ssp-acc-position", &data->accel_position))
		data->accel_position = 0;
	if (of_property_read_u32(np, "ssp-mag-position", &data->mag_position))
		data->mag_position = 0;

	pr_info("[SSP] acc-posi[%d] mag-posi[%d]\n",
		data->accel_position, data->mag_position);

	/* acc type */
	if (of_property_read_u32(np, "ssp-acc-type", &data->acc_type))
		data->acc_type = 0;
	pr_info("[SSP] acc-type = %d\n", data->acc_type);

	/* mag type */
	if (of_property_read_u32(np, "ssp-mag-type", &data->mag_type))
		data->mag_type = 0;
	pr_info("[SSP] mag-type = %d\n", data->mag_type);

	if (of_property_read_u32(np, "ssp-ap-rev", &data->ap_rev))
		data->ap_rev = 0;

	if (of_property_read_u32(np, "ssp,prox-hi_thresh",
			&data->uProxHiThresh_default))
		data->uProxHiThresh_default = DEFUALT_HIGH_THRESHOLD;


	if (of_property_read_u32(np, "ssp,prox-low_thresh",
			&data->uProxLoThresh_default))
		data->uProxLoThresh_default = DEFUALT_LOW_THRESHOLD;

	pr_info("[SSP] hi-thresh[%u] low-thresh[%u]\n",
		data->uProxHiThresh_default, data->uProxLoThresh_default);

	if (of_property_read_u32(np, "ssp,prox-cal_hi_thresh",
			&data->uProxHiThresh_cal))
		data->uProxHiThresh_cal = DEFUALT_CAL_HIGH_THRESHOLD;


	if (of_property_read_u32(np, "ssp,prox-cal_LOW_thresh",
			&data->uProxLoThresh_cal))
		data->uProxLoThresh_cal = DEFUALT_CAL_LOW_THRESHOLD;

	pr_info("[SSP] cal-hi[%u] cal-low[%u]\n",
		data->uProxHiThresh_cal, data->uProxLoThresh_cal);

	//for tmd4904
	data->uProxHiThresh_default_tmd4904 = DEFUALT_HIGH_THRESHOLD_TMD4904;
	data->uProxLoThresh_default_tmd4904 = DEFUALT_LOW_THRESHOLD_TMD4904;
	data->uProxHiThresh_cal_tmd4904 = DEFUALT_CAL_HIGH_THRESHOLD_TMD4904;
	data->uProxLoThresh_cal_tmd4904 = DEFUALT_CAL_LOW_THRESHOLD_TMD4904;

	pr_info("[SSP] TMD4904 hi-thresh[%u] low-thresh[%u] cal-hi[%u] cal-low[%u]\n",
		data->uProxHiThresh_default_tmd4904, data->uProxLoThresh_default_tmd4904,
		data->uProxHiThresh_cal_tmd4904, data->uProxLoThresh_cal_tmd4904);

	data->uProxAlertHiThresh = DEFUALT_PROX_ALERT_HIGH_THRESHOLD;

	if (of_property_read_u32(np, "ssp-glass-type", &data->glass_type))
		data->glass_type = 0;

	/* magnetic matrix */
	if(data->mag_type == 1)
	{
		if (of_property_read_u8_array(np, "ssp-mag-array",
		data->pdc_matrix, sizeof(data->pdc_matrix)))
		pr_err("no mag-array, set as 0");
	}
	else
	{
		if (!of_get_property(np, "ssp-mag-array", &len)) {
			pr_info("[SSP] No static matrix at DT for YAS532!\n");
			goto dt_exit;
		}
		if (len/4 != 9) {
			pr_err("[SSP] Length/4:%d should be 9 for YAS532!\n", len/4);
			goto dt_exit;
		}
		data->static_matrix = kzalloc(9*sizeof(s16), GFP_KERNEL);
		pr_info("[SSP] static matrix Length:%d, Len/4=%d\n", len, len/4);

		for (i = 0; i < 9; i++) {
			if (of_property_read_u32_index(np, "ssp-mag-array", i, &temp)) {
				pr_err("[SSP] %s cannot get u32 of array[%d]!\n",
					__func__, i);
				goto dt_exit;
			}
			*(data->static_matrix+i) = (int)temp;
		}
	}

	/* Hall IC threshold */
	if (of_property_read_u16_array(np, "ssp-hall-threshold",
		data->hall_threshold, ARRAY_SIZE(data->hall_threshold))) {
		pr_err("[SSP]: %s - no hall-threshold, set as 0\n", __func__);
	} else {
		pr_info("[SSP]: %s - hall thr: %d %d %d %d %d\n", __func__,
		data->hall_threshold[0], data->hall_threshold[1],
		data->hall_threshold[2], data->hall_threshold[3],
		data->hall_threshold[4]);
	}
	
	return errorno;

dt_exit:
	kfree(data->static_matrix);
	data->static_matrix = NULL;
	return errorno;
}




void ssp_timestamp_sync_work_func(struct work_struct *work)
{
	struct ssp_data *data = container_of(to_delayed_work(work),
					struct ssp_data, work_ssp_tiemstamp_sync);
	struct ssp_msg *msg = kzalloc(sizeof(*msg), GFP_KERNEL);

	msg->cmd = MSG2AP_INST_TIMESTAMP_OFFSET;
	msg->length = sizeof(data->timestamp_offset);
	msg->options = AP2HUB_WRITE;
	msg->buffer = (char *) kzalloc(sizeof(data->timestamp_offset), GFP_KERNEL);

	pr_info("handle_timestamp_sync: %lld\n", data->timestamp_offset);
	memcpy(msg->buffer, &(data->timestamp_offset), sizeof(data->timestamp_offset));

	ssp_spi_sync(data, msg, 1000);
	//pr_info("[SSP] %s : Motor state %d, iRet %d\n",__func__, data->motor_state, iRet);
}

void ssp_reset_work_func(struct work_struct *work)
{
	struct ssp_data *data = container_of(to_delayed_work(work),
					struct ssp_data, work_ssp_reset);
	u64 current_timestamp = get_current_timestamp();

	pr_err("[SSP]: resumetimestamp %lld, current_timestamp %lld\n", data->resumeTimestamp, current_timestamp);
	if (data->resetting == false && current_timestamp - data->resumeTimestamp < 3000000000ULL) {
		mutex_lock(&data->ssp_enable_mutex);
		pr_err("[SSP]: reset scenario, flip cover issue.\n");
		reset_mcu(data);
		mutex_unlock(&data->ssp_enable_mutex);
	}
}

int ssp_probe(struct spi_device *spi)
{
	struct ssp_data *data;
	int iRet = 0;

	pr_info("[SSP] %s, is called\n", __func__);

	data = kzalloc(sizeof(*data), GFP_KERNEL);
	if (data == NULL)
		return -ENOMEM;

	iRet = ssp_parse_dt(&spi->dev, data);
	if (iRet) {
		pr_err("[SSP]: %s - Failed to parse DT\n", __func__);
		goto err_setup;
	}

	data->bProbeIsDone = false;
	data->spi = spi;

	mutex_init(&data->comm_mutex);
	mutex_init(&data->pending_mutex);
	mutex_init(&data->enable_mutex);
	mutex_init(&data->ssp_enable_mutex);
	mutex_init(&shutdown_lock);

	initialize_variable(data);
	INIT_DELAYED_WORK(&data->work_ssp_tiemstamp_sync, ssp_timestamp_sync_work_func);
	INIT_DELAYED_WORK(&data->work_ssp_reset, ssp_reset_work_func);

	iRet = -ENOMEM;
	data->ssp_wake_lock = wakeup_source_register(&spi->dev, "ssp_wake_lock");
	data->ssp_comm_wake_lock = wakeup_source_register(&spi->dev,
							  "ssp_comm_wake_lock");
	if (!data->ssp_wake_lock || !data->ssp_comm_wake_lock ||
	    !data->bbd_on_packet_wq || !data->bbd_mcu_ready_wq)
		goto err_input_register_device;

	iRet = initialize_input_dev(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - could not create input device\n", __func__);
		goto err_input_register_device;
	}

	iRet = initialize_debug_timer(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - could not create workqueue\n", __func__);
		goto err_create_workqueue;
	}

	iRet = initialize_sysfs(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - could not create sysfs\n", __func__);
		goto err_sysfs_create;
	}

	iRet = initialize_event_symlink(data);
	if (iRet < 0) {
		pr_err("[SSP]: %s - could not create symlink\n", __func__);
		goto err_symlink_create;
	}

	/* init sensorhub device */
	iRet = ssp_sensorhub_initialize(data);
	if (iRet < 0) {
		pr_err("%s: ssp_sensorhub_initialize err(%d)\n",
			__func__, iRet);
		goto err_symlink_create;
	}

	/* HIFI Sensor + Batch Support */
	mutex_init(&data->batch_events_lock);
	data->batch_wq = create_singlethread_workqueue("ssp_batch_wq");
	if (!data->batch_wq) {
		iRet = -ENOMEM;
		pr_err("[SSP]: %s - could not create batch workqueue\n",
			__func__);
		goto err_create_batch_workqueue;
	}

	/* HIFI Sensor + Normal Indexing; enabled by ssp_enable() */
	data->ts_stacked_cnt = 0;
	data->mcu_host_wake_irq = gpiod_to_irq(data->mcu_host_wake_int);
	if (data->mcu_host_wake_irq < 0) {
		iRet = data->mcu_host_wake_irq;
		goto err_request_irq;
	}
	iRet = request_irq(data->mcu_host_wake_irq,
			ssp_mcu_host_wake_irq_handler,
			IRQF_TRIGGER_FALLING | IRQF_NO_AUTOEN,
			"ssp-batch-wake-irq", data);
	if (iRet < 0) {
		pr_info("[SSP_IRQ]: request_irq(%d) failed (%d)\n",
				data->mcu_host_wake_irq, iRet);
		goto err_request_irq;
	}

	ssp_data_g = data;
	bbd_register(data, &ssp_bbd_callbacks);

	pr_info("[SSP]: %s - probe success!\n", __func__);

	enable_debug_timer(data);

	data->bProbeIsDone = true;
	return 0;

err_request_irq:
	destroy_workqueue(data->batch_wq);
err_create_batch_workqueue:
	mutex_destroy(&data->batch_events_lock);
	ssp_sensorhub_remove(data);
err_symlink_create:
	remove_sysfs(data);
err_sysfs_create:
	destroy_workqueue(data->debug_wq);
err_create_workqueue:
	remove_input_dev(data);
err_input_register_device:
	wakeup_source_unregister(data->ssp_comm_wake_lock);
	wakeup_source_unregister(data->ssp_wake_lock);
	if (data->bbd_on_packet_wq)
		destroy_workqueue(data->bbd_on_packet_wq);
	if (data->bbd_mcu_ready_wq)
		destroy_workqueue(data->bbd_mcu_ready_wq);
	mutex_destroy(&data->comm_mutex);
	mutex_destroy(&data->pending_mutex);
	mutex_destroy(&data->enable_mutex);
	mutex_destroy(&data->ssp_enable_mutex);
	kfree(data->static_matrix);
err_setup:
	kfree(data);
	pr_err("[SSP] %s, probe failed!\n", __func__);
	return iRet;
}

void ssp_shutdown(void)
{
	struct ssp_data *data = ssp_data_g;

	if (!data)
		return;

	func_dbg();
	ssp_data_g = NULL;

	disable_debug_timer(data);

	mutex_lock(&data->ssp_enable_mutex);
	ssp_enable(data, false);
	clean_pending_list(data);
	mutex_unlock(&data->ssp_enable_mutex);

	bbd_register(NULL, NULL);
	free_irq(data->mcu_host_wake_irq, data);
	cancel_delayed_work_sync(&data->work_ssp_tiemstamp_sync);
	cancel_delayed_work_sync(&data->work_ssp_reset);

	mutex_lock(&shutdown_lock);
	cancel_work_sync(&data->work_bbd_on_packet); /* should be cancel before removing iio dev */
	destroy_workqueue(data->bbd_on_packet_wq);
	cancel_work_sync(&data->work_bbd_mcu_ready);
	destroy_workqueue(data->bbd_mcu_ready_wq);
	destroy_workqueue(data->batch_wq); /* HIFI */
	mutex_destroy(&data->batch_events_lock);
	data->bbd_on_packet_wq = NULL;
	data->bbd_mcu_ready_wq = NULL;
	mutex_unlock(&shutdown_lock);

	remove_event_symlink(data);
	remove_sysfs(data);
	remove_input_dev(data);

	ssp_sensorhub_remove(data);

	timer_delete_sync(&data->debug_timer);
	cancel_work_sync(&data->work_debug);
	destroy_workqueue(data->debug_wq);
	wakeup_source_unregister(data->ssp_comm_wake_lock);
	wakeup_source_unregister(data->ssp_wake_lock);
	mutex_destroy(&data->comm_mutex);
	mutex_destroy(&data->pending_mutex);
	mutex_destroy(&data->enable_mutex);
	mutex_destroy(&data->ssp_enable_mutex);
	pr_info("[SSP] %s done\n", __func__);

	kfree(data->static_matrix);
	kfree(data);
}

/* Called from the bridge's PM notifier, while the daemon still runs */
void ssp_suspend(void)
{
	struct ssp_data *data = ssp_data_g;

	if (!data)
		return;

	func_dbg();

	if (SUCCESS != ssp_send_cmd(data, MSG2SSP_AP_STATUS_SUSPEND, 0))
		pr_err("[SSP]: %s MSG2SSP_AP_STATUS_SUSPEND failed\n",
			__func__);

	data->uLastResumeState = MSG2SSP_AP_STATUS_SUSPEND;
	disable_debug_timer(data);

	data->bTimeSyncing = false;
	pr_info("[SSP]: isHandlingIrq:%d\n", data->bHandlingIrq);
}

void ssp_resume(void)
{
	struct ssp_data *data = ssp_data_g;

	if (!data)
		return;

	func_dbg();
	enable_debug_timer(data);

	data->resumeTimestamp = get_current_timestamp();
	data->bIsResumed = true;

	if (SUCCESS != ssp_send_cmd(data, MSG2SSP_AP_STATUS_RESUME, 0))
		pr_err("[SSP]: %s MSG2SSP_AP_STATUS_RESUME failed\n",
			__func__);
	data->uLastResumeState = MSG2SSP_AP_STATUS_RESUME;
}
