/*
 * Copyright 2014 Broadcom Corporation
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2, as
 * published by the Free Software Foundation (the "GPL").
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *  
 * A copy of the GPL is available at 
 * http://www.broadcom.com/licenses/GPLv2.php, or by writing to the Free
 * Software Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA
 * 02111-1307, USA.
 *
 * The BBD (Broadcom Bridge Driver)
 *
 * tabstop = 8
 */

#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/device.h>
#include <linux/cdev.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/poll.h>
#include <linux/wait.h>
#include <linux/delay.h>
#include <linux/circ_buf.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/pm_wakeup.h>
#include <linux/suspend.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include "bbd.h"

static void bbd_log_hex(const char*, const unsigned char*, unsigned long);

//--------------------------------------------------------------
//
//               BBD device struct
//
//--------------------------------------------------------------
#define BBD_BUFF_SIZE (PAGE_SIZE*2)
struct bbd_cdev_priv {
	const char* name;
	struct cdev dev;			/* char device */
	bool busy;
	struct circ_buf read_buf;	    	/* LHD reads from BBD */
	struct mutex lock;			/* Lock for read_buf */
	char _read_buf[BBD_BUFF_SIZE];		/* LHD reads from BBD */
	char write_buf[BBD_BUFF_SIZE];		/* LHD writes into BBD */
	wait_queue_head_t poll_wait;		/* for poll */
};


struct lhd_killer {
	bool enabled;
	long timeout_sec;

	struct task_struct *lhd;
	bool resetting;

	bool timer_enabled;
	struct timer_list timer;
	struct work_struct work;
	struct workqueue_struct *workq;
    spinlock_t lock;

};

struct bbd_device {
	struct kobject *kobj;			/* for sysfs register */
	struct class *class;			/* for device_create */

	struct bbd_cdev_priv priv[BBD_DEVICE_INDEX];/* individual structures */
	struct device *dev;			/* the SPI device */
	dev_t devt;				/* first of BBD_DEVICE_INDEX numbers */
	struct wakeup_source *bbd_ws;
	struct wakeup_source *patch_ws;
	const char *patch_name;			/* firmware file behind /dev/bbd_patch */
	const struct firmware *patch;		/* held while /dev/bbd_patch is open */
	bool db;				/* debug flag */
	bool ready;				/* bbd_init() succeeded */

	void *ssp_priv;				/* private data pointer */
	bbd_callbacks *ssp_cb;			/* callbacks for SSP */

	struct lhd_killer lk;
};

/*
 * Character device names of BBD 
 */
static const char *bbd_dev_name[BBD_DEVICE_INDEX] = {
	"bbd_shmd",
	"bbd_sensor",
	"bbd_control",
	"bbd_patch",
	//"bbd_ssi_spi_debug"
};

//--------------------------------------------------------------
//
//               Globals
//
//--------------------------------------------------------------
/*
 * The global BBD device which has all necessary information.
 * It's not beautiful but useful when we debug by Trace32.
 */
static struct bbd_device bbd;
/*
 * The chip's patch, which the location hub daemon reads from /dev/bbd_patch
 * and downloads through /dev/ttyBCM.  Samsung's kernel embeds it as a 1.1 MB
 * header; here it is a firmware file, loaded while the device is open.
 */
#define BBD_PATCH_FIRMWARE	"brcm/bcm4773-ssp-patch.bin"
MODULE_FIRMWARE(BBD_PATCH_FIRMWARE);

/* Function to push read data into any bbd device's read buf */
static ssize_t bbd_on_read(unsigned int minor, const unsigned char *buf, size_t size);



static void bbd_lk_work(struct work_struct *work)
{
	if (bbd.lk.timer_enabled)
		bbd_mcu_reset();
}

static void bbd_lk_timer_func(struct timer_list *t)
{
	if (bbd.lk.workq)
		queue_work(bbd.lk.workq, &bbd.lk.work);
}

static void bbd_enable_lk(void)
{
	printk("%s timeout:%ld sec\n", __func__, bbd.lk.timeout_sec);
	if (bbd.lk.timer_enabled) {
		printk("%s() lhd kill timer aready enabled. reset timer\n", __func__);
		timer_delete_sync(&bbd.lk.timer);
	}

	mod_timer(&bbd.lk.timer, jiffies + HZ*bbd.lk.timeout_sec);
	bbd.lk.timer_enabled = true;
}

static void bbd_disable_lk(void)
{
	printk("%s \n", __func__);
	if (!bbd.lk.timer_enabled) {
		printk("%s() lhd killer already disabled. skipping.\n", __func__);
		return;
	}
	timer_delete_sync(&bbd.lk.timer);
	bbd.lk.timer_enabled = false;
}

static void bbd_init_lk(void)
{
	memset(&bbd.lk, 0, sizeof(bbd.lk));
	bbd.lk.enabled = true;
	bbd.lk.timeout_sec = 10;
	bbd.lk.workq = create_singlethread_workqueue("BBD_LHD_KILLER");
	INIT_WORK(&bbd.lk.work, bbd_lk_work);
	timer_setup(&bbd.lk.timer, bbd_lk_timer_func, 0);
    spin_lock_init(&bbd.lk.lock);
}

static void bbd_exit_lk(void)
{
	bbd_disable_lk();
	if (bbd.lk.workq) {
		flush_workqueue(bbd.lk.workq);
		destroy_workqueue(bbd.lk.workq);
		bbd.lk.workq = 0;
	}
}
//--------------------------------------------------------------
//
//               SHMD Interface Functions
//
//--------------------------------------------------------------

/**
 * bbd_register - Interface function called from SHMD to register itself to BBD
 *
 * @priv: SHMD's private data provided back to SHMD as callback argument
 * @cb: SHMD's functions to be called
 */
void bbd_register(void *priv, bbd_callbacks *cb)
{
	bbd.ssp_priv = priv;
	bbd.ssp_cb = cb;
}
EXPORT_SYMBOL(bbd_register);

/**
 * bbd_send_packet - Interface function called from SHMD to send sensor packet.
 *
 *     The sensor packet is pushed into /dev/bbd_sensor to be read by gpsd/lhd.
 *     gpsd/lhd wrap the packet into RPC and sends to chip directly.
 *
 * @buf: buffer containing sensor packet
 * @size: size of sensor packet
 * @return: pushed data length = success
 */
ssize_t bbd_send_packet(unsigned char *buf, size_t size)
{
	struct sensor_pkt {
		unsigned short size;
		unsigned char buf[1022];	/*We assume max SSP packet less than 1KB */
	} __attribute__((__packed__)) pkt;

	pkt.size = (unsigned short)size;
	memcpy(pkt.buf, buf, size);

	return bbd_on_read(BBD_MINOR_SENSOR, (unsigned char*)&pkt, size+2); /* +2 for pkt.size */
}
EXPORT_SYMBOL(bbd_send_packet);


/**
 * bbd_pull_packet - Interface function called from SHMD to read sensor packet.
 * 
 *     Read packet consists of sensor packet from gpsd/lhd and from BBD.
 *   
 * @buf: buffer to receive packet
 * @size: 
 * @timeout_ms: if specified, this function waits for sensor packet during given time
 *
 * @return: popped data length = success
 */
ssize_t bbd_pull_packet(unsigned char *buf, size_t size, unsigned int timeout_ms)
{
	struct circ_buf *circ = &bbd.priv[BBD_MINOR_SHMD].read_buf;
	size_t rd_size = 0;
	
	WARN_ON(!buf);
	WARN_ON(!size);

	if (timeout_ms) {
		int ret = wait_event_interruptible_timeout(
					bbd.priv[BBD_MINOR_SHMD].poll_wait,
					circ->head != circ->tail,
					msecs_to_jiffies(timeout_ms));
		if (!ret)
			return -ETIMEDOUT;
	}

	mutex_lock(&bbd.priv[BBD_MINOR_SHMD].lock);

	/* Copy from circ buffer to linear buffer
	 * Because SHMD's buffer is linear, we may require 2 copies from [tail..end] and [start..head]
	 */
	do {
		size_t cnt_to_end = CIRC_CNT_TO_END(circ->head, circ->tail, BBD_BUFF_SIZE);
		size_t copied = min(cnt_to_end, size);

		memcpy(buf + rd_size, (void*) circ->buf + circ->tail, copied);
		size -= copied;
		rd_size += copied;
		circ->tail = (circ->tail + copied) & (BBD_BUFF_SIZE -1);

	} while (size>0 && CIRC_CNT(circ->head, circ->tail, BBD_BUFF_SIZE));

	mutex_unlock(&bbd.priv[BBD_MINOR_SHMD].lock);

	return rd_size;
}
EXPORT_SYMBOL(bbd_pull_packet);

/**
 * bbd_mcu_reset - Interface function called from SHMD to reset chip
 *
 *      BBD pushes reset request into /dev/bbd_control and actual reset is done by gpsd/lhd when it reads the request
 *
 * @return: 0 = success, -1 = failure
 */
int bbd_mcu_reset(void)
{
	pr_info("reset request from sensor hub\n");
	if (bbd.ssp_cb && bbd.ssp_cb->on_mcu_reset)
		bbd.ssp_cb->on_mcu_reset(bbd.ssp_priv);

	if (bbd.lk.enabled) {
        int ret;
		/* to fix lhd hang issue, we don't use lhd's control interface to reset mcu.  */
        spin_lock(&bbd.lk.lock);
		if (bbd.lk.lhd == NULL || bbd.lk.resetting)
		{
			pr_err("[SSP] lhd is NULL or resetting");
			ret = -1;
		}   
        else {
            bbd.lk.resetting = true;
            ret = send_sig(SIGKILL, bbd.lk.lhd, 0);
        }
        spin_unlock(&bbd.lk.lock);
        return ret;
	} else
		return bbd_on_read(BBD_MINOR_CONTROL, BBD_CTRL_RESET_REQ, strlen(BBD_CTRL_RESET_REQ)+1);
}
EXPORT_SYMBOL(bbd_mcu_reset);



//--------------------------------------------------------------
//
//               BBD device struct
//
//--------------------------------------------------------------

/**
 * bbd_control - Handles command string from lhd
 *
 *
 */
static ssize_t bbd_control(const char *buf, ssize_t len)
{
	printk("%s : %s \n", __func__, buf);

	if (strstr(buf, ESW_CTRL_READY)) {

		if (bbd.ssp_cb && bbd.ssp_cb->on_mcu_ready)
			bbd.ssp_cb->on_mcu_ready(bbd.ssp_priv, true);

		__pm_relax(bbd.patch_ws);
	} else if (strstr(buf, ESW_CTRL_NOTREADY)) {
		struct circ_buf *circ = &bbd.priv[BBD_MINOR_SENSOR].read_buf;
		circ->head = circ->tail = 0;
		if (bbd.ssp_cb && bbd.ssp_cb->on_mcu_ready)
			bbd.ssp_cb->on_mcu_ready(bbd.ssp_priv, false);

		__pm_relax(bbd.patch_ws);
	} else if (strstr(buf, ESW_CTRL_CRASHED)) {
		struct circ_buf *circ = &bbd.priv[BBD_MINOR_SENSOR].read_buf;
		circ->head = circ->tail = 0;

		if (bbd.ssp_cb && bbd.ssp_cb->on_mcu_ready)
			bbd.ssp_cb->on_mcu_ready(bbd.ssp_priv, false);
		
		if (bbd.ssp_cb && bbd.ssp_cb->on_control)
		       	bbd.ssp_cb->on_control(bbd.ssp_priv, buf);
	} else if (strstr(buf, BBD_CTRL_SSI_PATCH_BEGIN)) {
		__pm_stay_awake(bbd.patch_ws);
#if 0
	} else if (strstr(buf, BBD_CTRL_DEBUG_ON)) {
		bbd.db = true;
#endif
	} else if (strstr(buf, BBD_CTRL_DEBUG_OFF)) {
		bbd.db = false;
	} else if (strstr(buf, SSP_DEBUG_ON)) {
		ssp_dbg = true;
		ssp_pkt_dbg = true;
	} else if (strstr(buf, SSP_DEBUG_OFF)) {
		ssp_dbg = false;
		ssp_pkt_dbg = false;
	} else if (strstr(buf, SSI_DEBUG_ON)) {
		ssi_dbg = true;
	} else if (strstr(buf, SSI_DEBUG_OFF)) {
		ssi_dbg = false;
	} else if (strstr(buf, BBD_CTRL_PASSTHRU_ON)) {
		printk("[SSPBBD] PatchTimer Start\n");
		bbd_enable_lk();
	} else if (strstr(buf, BBD_CTRL_PASSTHRU_OFF)) {
		printk("[SSPBBD] Patch Done Timer Off\n");
		bbd_disable_lk();
	} else if (bbd.ssp_cb && bbd.ssp_cb->on_control) {
		/* Tell SHMD about the unknown control string */
		bbd.ssp_cb->on_control(bbd.ssp_priv, buf);
	} 

	return len;
}



//--------------------------------------------------------------
//
//               BBD Common File Functions
//
//--------------------------------------------------------------

/**
 * bbd_common_open - Common open function for BBD devices 
 *
 */
static int bbd_common_open(struct inode *inode, struct file *filp)
{
	unsigned int minor = iminor(inode);
	struct circ_buf *circ;

	if (minor >= BBD_DEVICE_INDEX)
		return -ENODEV;

	circ = &bbd.priv[minor].read_buf;

	pr_info("%s[%s]\n", __func__, bbd.priv[minor].name);

	if (bbd.priv[minor].busy && minor!=BBD_MINOR_CONTROL)
		return -EBUSY;

	if (minor == BBD_MINOR_PATCH) {
		int ret = request_firmware(&bbd.patch, bbd.patch_name, bbd.dev);

		if (ret) {
			bbd.patch = NULL;
			return ret;
		}
	}

	bbd.priv[minor].busy = true;

	/* Reset circ buffer */
	circ->head = circ->tail = 0;

	filp->private_data = &bbd;

    if (minor == BBD_MINOR_SENSOR) {
        spin_lock(&bbd.lk.lock);
        bbd.lk.lhd = current;
        bbd.lk.resetting = false;
        spin_unlock(&bbd.lk.lock);
    }
	return 0;
}

/**
 * bbd_common_release - Common release function for BBD devices
 */
static int bbd_common_release(struct inode *inode, struct file *filp)
{
	unsigned int minor = iminor(inode);

	BUG_ON(minor >= BBD_DEVICE_INDEX);

	pr_info("%s[%s]\n", __func__, bbd.priv[minor].name);
	if (minor == BBD_MINOR_PATCH) {
		release_firmware(bbd.patch);
		bbd.patch = NULL;
	}
	bbd.priv[minor].busy = false;
    if (minor == BBD_MINOR_SENSOR) {
        spin_lock(&bbd.lk.lock);
        bbd.lk.lhd = NULL;
        spin_unlock(&bbd.lk.lock);
    }
	return 0;
}

/**
 * bbd_common_read - Common read function for BBD devices
 * 
 * lhd reads from BBD devices via this function
 *
 */
static ssize_t bbd_common_read(struct file *filp, char __user *buf, size_t size, loff_t *ppos)
{
	unsigned int minor = iminor(file_inode(filp));
	//struct bbd_device *bbd = filp->private_data;
	struct circ_buf *circ = &bbd.priv[minor].read_buf;
	size_t rd_size=0;

	BUG_ON(minor >= BBD_DEVICE_INDEX);
	//pr_info("%s[%s]++\n", __func__, bbd.priv[minor].name);

	mutex_lock(&bbd.priv[minor].lock);

	/* Copy from circ buffer to lhd 
	 * Because lhd's buffer is linear, we may require 2 copies from [tail..end] and [end..head]
	 */
	do {
		size_t cnt_to_end = CIRC_CNT_TO_END(circ->head, circ->tail, BBD_BUFF_SIZE);
		size_t copied = min(cnt_to_end, size);

		WARN_ON(copy_to_user(buf + rd_size, (void*) circ->buf + circ->tail, copied));
		size -= copied;
		rd_size += copied;
		circ->tail = (circ->tail + copied) & (BBD_BUFF_SIZE -1);

	} while (size>0 && CIRC_CNT(circ->head, circ->tail, BBD_BUFF_SIZE));

	mutex_unlock(&bbd.priv[minor].lock);

	//pr_info("%s[%s]--\n", __func__, bbd.priv[minor].name);
	return rd_size;
}

/**
 * bbd_common_write - Common write function for BBD devices *
 * lhd writes to BBD devices via this function 
 *
 */
static ssize_t bbd_common_write(struct file *filp, const char __user *buf, size_t size, loff_t *ppos)
{
	unsigned int minor = iminor(file_inode(filp));
	//struct bbd_device *bbd = filp->private_data;

	//BUG_ON(size >= BBD_BUFF_SIZE);
	 if (size >= BBD_BUFF_SIZE)
	 	return -EINVAL;
		
	if (copy_from_user(bbd.priv[minor].write_buf, buf, size))
		return -EFAULT;
	/* bbd_control() treats it as a string */
	bbd.priv[minor].write_buf[size] = 0;

	return size;
}

/**
 * bbd_common_poll - Common poll function for BBD devices
 *
 */
static __poll_t bbd_common_poll(struct file *filp, poll_table *wait)
{
	unsigned int minor = iminor(file_inode(filp));
	//struct bbd_device *bbd = filp->private_data;
	struct circ_buf *circ = &bbd.priv[minor].read_buf;
	__poll_t mask = 0;

	BUG_ON(minor >= BBD_DEVICE_INDEX);

	poll_wait(filp, &bbd.priv[minor].poll_wait, wait);

	if (CIRC_CNT(circ->head, circ->tail, BBD_BUFF_SIZE))
		mask |= EPOLLIN;

	return mask;
}




//--------------------------------------------------------------
//
//               BBD Device Specific File Functions
//
//--------------------------------------------------------------

/**
 * bbd_sensor_write - BBD's RPC calls this function to send sensor packet
 * 
 * @buf: contains sensor packet coming from gpsd/lhd
 *
 */

static ktime_t bbd_sensor_time;
ssize_t bbd_sensor_write(const char *buf, size_t size)
{
	bbd_sensor_time = ktime_get_boottime();

	if (!bbd.ssp_cb)
		return size;

	/* OK. Now call pre-registered SHMD callbacks */
	if (bbd.ssp_cb->on_packet) 
		bbd.ssp_cb->on_packet(bbd.ssp_priv, buf, size);
	else if (bbd.ssp_cb->on_packet_alarm) {
/* Copies into /dev/bbd_shmd. If SHMD was sleeping in poll_wait, bbd_on_read() wakes it up also */
		bbd_on_read(BBD_MINOR_SHMD, buf, size);
		bbd.ssp_cb->on_packet_alarm(bbd.ssp_priv);
	} else
		pr_err("%s no SSP on_packet callback registered. "
				"Dropped %u bytes\n", __func__, (unsigned int)size);

	return size;
}

s64 get_sensor_time_delta_us(void)
{
	return ktime_us_delta(ktime_get_boottime(), bbd_sensor_time);
}


/**
 * bbd_control_write - Write function for BBD control (/dev/bbd_control)
 *
 *  Receives control string from lhd and handles it
 *
 */
static ssize_t bbd_control_write(struct file *filp, const char __user *buf, size_t size, loff_t *ppos)
{
	unsigned int minor = iminor(file_inode(filp));
	//struct bbd_device *bbd = filp->private_data;

	/* get command string first */
	ssize_t len = bbd_common_write(filp, buf, size, ppos);
	if (len <= 0)
		return len;

	/* Process received command string */
	return bbd_control(bbd.priv[minor].write_buf, len);
}

static ssize_t bbd_patch_read(struct file *filp, char __user *buf, size_t size, loff_t *ppos)
{
	const struct firmware *patch = bbd.patch;
        ssize_t rd_size = size;
        size_t  offset = filp->f_pos;

	if (!patch)
		return -ENODATA;

	if (offset >= patch->size) {       /* signal EOF */
		*ppos = 0;
		return 0;
	}
	if (offset+size > patch->size)
		rd_size = patch->size - offset;
	if (copy_to_user(buf, patch->data + offset, rd_size))
		rd_size = -EFAULT;
	else
		*ppos = filp->f_pos + rd_size;
		
        return rd_size;
}


//--------------------------------------------------------------
//
//               Sysfs
//
//--------------------------------------------------------------
/* /sys/bbd is a bare kobject, so these are kobject attributes */
static ssize_t bbd_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t len)
{
	bbd_control(buf, strlen(buf)+1);
	return len;
}

static ssize_t pl_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	/* transport layer statistics: not kept in this version of the bridge */
	return 0;
}

static ssize_t lk_timeout_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t len)
{
	int status = kstrtol(buf, 0, &bbd.lk.timeout_sec);

	if (bbd.lk.timeout_sec < 10)
		bbd.lk.timeout_sec = 10; //base timeout 10sec
	return status ? : len;
}
static ssize_t lk_timeout_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sprintf(buf, "timeout for lhd killer : %ld sec\n", bbd.lk.timeout_sec);
}
static ssize_t lk_enable_store(struct kobject *kobj, struct kobj_attribute *attr, const char *buf, size_t len)
{
	if (len)
		bbd.lk.enabled = buf[0] == '0' ? false : true;

	return len;
}
static ssize_t lk_enable_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sprintf(buf, "lhd killer %s\n", bbd.lk.enabled ? "enabled" : "disabled");
}

static struct kobj_attribute bbd_attr = __ATTR(bbd, 0220, NULL, bbd_store);
static struct kobj_attribute pl_attr = __ATTR(pl, 0440, pl_show, NULL);
static struct kobj_attribute lk_timeout_attr = __ATTR(lk_timeout, 0660, lk_timeout_show, lk_timeout_store);
static struct kobj_attribute lk_enable_attr = __ATTR(lk_enable, 0660, lk_enable_show, lk_enable_store);

static struct attribute *bbd_attributes[] = {
	&bbd_attr.attr,
	&pl_attr.attr,
	&lk_timeout_attr.attr,
	&lk_enable_attr.attr,
	NULL
};

static const struct attribute_group bbd_group = {
	.attrs = bbd_attributes,
};


//--------------------------------------------------------------
//
//               Misc Functions
//
//--------------------------------------------------------------
static void bbd_log_hex(const char*          pIntroduction,
		const unsigned char* pData,
		unsigned long        ulDataLen)
{
	const unsigned char* pDataEnd = pData + ulDataLen;

	if (likely(!bbd.db))
		return;
	if (!pIntroduction) pIntroduction = "...unknown...";

	while (pData < pDataEnd)
	{
		char buf[128];
		size_t bufsize = sizeof(buf) - 3;
		size_t lineLen = pDataEnd - pData;
		size_t perLineCount = lineLen;
		if (lineLen > 32) {
			lineLen = 32;
			perLineCount = lineLen;
		}

		snprintf(buf, bufsize, "%s [%u] { ", pIntroduction,
			       	(unsigned int)lineLen);

		for (; perLineCount > 0; ++pData, --perLineCount)
		{
			size_t len = strlen(buf);
			snprintf(buf+len, bufsize - len, "%02X ", *pData);
		}
		printk(KERN_INFO"%s}\n", buf);
	}
}

/**
 *
 * bbd_on_read - Push data into read buffer of specified char device.
 *   if minor is bbd_sensor
 *
 * @buf: linear buffer
 */
static ssize_t bbd_on_read(unsigned int minor, const unsigned char *buf, size_t size)
{
	struct circ_buf *circ = &bbd.priv[minor].read_buf;
	size_t wr_size = 0;

	bbd_log_hex(bbd_dev_name[minor], buf, size);

	mutex_lock(&bbd.priv[minor].lock);

	/* If there's not enough speace, drop it but try waking up reader */
	if (CIRC_SPACE(circ->head, circ->tail, BBD_BUFF_SIZE)<size) {
		pr_err("%s read buffer full. Dropping %u bytes\n",
			       	bbd_dev_name[minor], (unsigned int)size);
		goto skip;
	}

	/* Copy into circ buffer from linear buffer
	 * We may require 2 copies from [head..end] and [start..head]
	 */
	do {
		size_t space_to_end = CIRC_SPACE_TO_END(circ->head, circ->tail, BBD_BUFF_SIZE);
		size_t copied = min(space_to_end, size);

		memcpy((void*) circ->buf + circ->head, buf + wr_size, copied);
		size -= copied;
		wr_size += copied;
		circ->head = (circ->head + copied) & (BBD_BUFF_SIZE -1);

	} while (size>0 && CIRC_SPACE(circ->head, circ->tail, BBD_BUFF_SIZE));
skip:
	mutex_unlock(&bbd.priv[minor].lock);

	/* Wake up reader */
	wake_up(&bbd.priv[minor].poll_wait);


	return wr_size;
}

ssize_t bbd_request_mcu(bool on)
{
	printk("%s(%s) called", __func__, (on)?"On":"Off");
	if (on)
		return bbd_on_read(BBD_MINOR_CONTROL, GPSD_SENSOR_ON, strlen(GPSD_SENSOR_ON)+1);
	else {
		if (bbd.ssp_cb && bbd.ssp_cb->on_mcu_ready)
			bbd.ssp_cb->on_mcu_ready(bbd.ssp_priv, false);
		return bbd_on_read(BBD_MINOR_CONTROL, GPSD_SENSOR_OFF, strlen(GPSD_SENSOR_OFF)+1);
	}
}
EXPORT_SYMBOL(bbd_request_mcu);

//--------------------------------------------------------------
//
//               PM operation
//
//--------------------------------------------------------------
/*
 * The sensor hub is told about suspend and resume from the PM notifier, that
 * is while user space still runs: the SSP commands travel through the daemon.
 */
static int bbd_notifier(struct notifier_block *nb, unsigned long event, void * data)
{
        switch (event) {
		case PM_SUSPEND_PREPARE:
			pr_info("[SSPBBD]: going to sleep\n");
			ssp_suspend();
			mdelay(20);
			break;
		case PM_POST_SUSPEND:
			pr_info("[SSPBBD]: waking up\n");
			ssp_resume();
			__pm_wakeup_event(bbd.bbd_ws, 500);
			break;
	}
	return NOTIFY_OK;
}

static struct notifier_block bbd_notifier_block = {
        .notifier_call = bbd_notifier,
};

//--------------------------------------------------------------
//
//               BBD Device Init and Exit
//
//--------------------------------------------------------------


static const struct file_operations bbd_fops[BBD_DEVICE_INDEX] = {
        /* bbd shmd file operations */
	{
                .owner          =  THIS_MODULE,
	},
        /* bbd sensor file operations */
        {
                .owner          =  THIS_MODULE,
                .open           =  bbd_common_open,
                .release        =  bbd_common_release,
                .read           =  bbd_common_read,
                .write          =  NULL,
                .poll           =  bbd_common_poll,
        },
	/* bbd control file operations */
	{
		.owner		=  THIS_MODULE,
		.open		=  bbd_common_open,
		.release	=  bbd_common_release,
		.read		=  bbd_common_read,
		.write		=  bbd_control_write,
		.poll		=  bbd_common_poll,
	},
	/* bbd patch file operations */
	{
		.owner		=  THIS_MODULE,
		.open		=  bbd_common_open,
		.release	=  bbd_common_release,
		.read		=  bbd_patch_read,
		.write		=  NULL, /* /dev/bbd_patch is read-only */
		.poll		=  NULL,
	},
};

static void bbd_remove_cdevs(int minor)
{
	while (--minor > BBD_MINOR_SHMD) {
		device_destroy(bbd.class, MKDEV(MAJOR(bbd.devt), minor));
		cdev_del(&bbd.priv[minor].dev);
	}
}

/**
 * bbd_init - create the bridge devices and start the sensor hub driver
 *
 * @dev: the SPI device of the chip
 */
int bbd_init(struct device* dev)
{
	int minor, ret;

	/* Initialize BBD device */
	memset(&bbd, 0, sizeof(bbd));
	bbd.dev = dev;
	bbd.patch_name = BBD_PATCH_FIRMWARE;
	of_property_read_string(dev->of_node, "firmware-name", &bbd.patch_name);

	for (minor = 0; minor < BBD_DEVICE_INDEX; minor++) {
		/* Init buf, waitqueue, mutex, etc. */
		bbd.priv[minor].name = bbd_dev_name[minor];
		bbd.priv[minor].read_buf.buf = bbd.priv[minor]._read_buf;

		init_waitqueue_head(&bbd.priv[minor].poll_wait);
		mutex_init(&bbd.priv[minor].lock);
	}

	bbd_init_lk();
	if (!bbd.lk.workq)
		return -ENOMEM;

	ret = -ENOMEM;
	bbd.bbd_ws = wakeup_source_register(dev, "bbd_wake_lock");
	bbd.patch_ws = wakeup_source_register(dev, "patch_wake_lock");
	if (!bbd.bbd_ws || !bbd.patch_ws)
		goto free_ws;

	/* Create class which is required for device_create() */
	bbd.class = class_create("bbd");
	if (IS_ERR(bbd.class)) {
		ret = PTR_ERR(bbd.class);
		goto free_ws;
	}

	/*
	 * Samsung's driver claims the fixed major 239, which is inside the
	 * range of dynamically allocated majors today.  User space finds the
	 * devices by name.
	 */
	ret = alloc_chrdev_region(&bbd.devt, 0, BBD_DEVICE_INDEX, "bbd");
	if (ret)
		goto free_class;

	/* Create BBD char devices */
	for (minor = BBD_MINOR_SHMD + 1; minor < BBD_DEVICE_INDEX; minor++) {
		dev_t devno = MKDEV(MAJOR(bbd.devt), minor);
		struct cdev *cdev = &bbd.priv[minor].dev;
		const char *name = bbd_dev_name[minor];
		struct device *cdev_dev;

		/* /dev/bbd_shmd is not registered: the SSP driver is in the kernel */

		cdev_init(cdev, &bbd_fops[minor]);
		cdev->owner = THIS_MODULE;
		ret = cdev_add(cdev, devno, 1);
		if (ret) {
			pr_err("BBD:%s()) failed to cdev_add() \"%s\", ret=%d",
						       	__func__, name, ret);
			goto free_cdevs;
		}
		
		/* Let it show in FS */
		cdev_dev = device_create(bbd.class, NULL, devno, NULL, "%s", name);
		if (IS_ERR(cdev_dev)) {
			ret = PTR_ERR(cdev_dev);
			pr_err("BBD:%s() failed to device_create() "
				"\"%s\", ret=%d", __func__, name, ret);
			cdev_del(cdev);
			goto free_cdevs;
		}

		pr_info("BBD:%s(%d,%d) registered /dev/%s\n",
			      __func__, MAJOR(devno), minor, name);
	}

	/* Register sysfs entry */
	bbd.kobj = kobject_create_and_add("bbd", NULL);
	if (!bbd.kobj) {
		ret = -ENOMEM;
		goto free_cdevs;
	}
	ret = sysfs_create_group(bbd.kobj, &bbd_group);
	if (ret < 0) {
		pr_err("%s failed to sysfs_create_group \"bbd\", ret = %d",
							__func__, ret);
		goto free_kobj;
	}

	/* Now, we can initialize SSP */
	ret = ssp_probe(to_spi_device(dev));
	if (ret)
		goto free_group;

	/* Register PM */
	ret = register_pm_notifier(&bbd_notifier_block);
	if (ret)
		goto free_ssp;

	bbd.ready = true;
	return 0;

free_ssp:
	ssp_shutdown();
free_group:
	sysfs_remove_group(bbd.kobj, &bbd_group);
free_kobj:
	kobject_put(bbd.kobj);
free_cdevs:
	bbd_remove_cdevs(minor);
	unregister_chrdev_region(bbd.devt, BBD_DEVICE_INDEX);
free_class:
	class_destroy(bbd.class);	
free_ws:
	wakeup_source_unregister(bbd.patch_ws);
	wakeup_source_unregister(bbd.bbd_ws);
	bbd_exit_lk();
	return ret;
}

void bbd_exit(void)
{
	if (!bbd.ready)
		return;
	bbd.ready = false;

	unregister_pm_notifier(&bbd_notifier_block);

	/* Shutdown SSP first*/
	ssp_shutdown();

	/* Remove sysfs entry */
	sysfs_remove_group(bbd.kobj, &bbd_group);
	kobject_put(bbd.kobj);

	/* Remove BBD char devices */
	bbd_remove_cdevs(BBD_DEVICE_INDEX);
	unregister_chrdev_region(bbd.devt, BBD_DEVICE_INDEX);

	bbd_exit_lk();

	/* Remove class */
	class_destroy(bbd.class);	

	wakeup_source_unregister(bbd.patch_ws);
	wakeup_source_unregister(bbd.bbd_ws);
}
