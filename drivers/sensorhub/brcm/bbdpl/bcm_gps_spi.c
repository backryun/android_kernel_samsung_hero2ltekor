/******************************************************************************
 * Copyright (C) 2015 Broadcom Corporation
 *
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation version 2.
 *
 * This program is distributed "as is" WITHOUT ANY WARRANTY of any
 * kind, whether express or implied; without even the implied warranty
 * of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 ******************************************************************************/

/*
 * Device tree node (child of the SPI controller):
 *
 *	compatible = "samsung,bcm4773-ssp";
 *	spi-max-frequency, spi-cpol, spi-cpha (mode 3)
 *	host-req-gpios		chip -> host, high while the chip has data
 *	mcu-req-gpios		host -> chip, wake the chip for a transfer
 *	mcu-resp-gpios		chip -> host, the chip is awake
 *	batch-wake-gpios	chip -> host, one falling edge per sample batch
 *	nstandby-gpios		optional: GPS_PWR_EN, exposed to the daemons as
 *				/sys/class/sec/gps/GPS_PWR_EN/value
 *	firmware-name		optional: patch file behind /dev/bbd_patch
 *	ssp-acc-position, ssp-mag-position, ssp-ap-rev, ssp-glass-type,
 *	ssp,prox-hi_thresh, ssp,prox-low_thresh, ssp-mag-array
 *				sensor mounting and tuning values under the
 *				names Samsung's device trees use
 */

#include <linux/module.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/spi/spi.h>
#include <linux/circ_buf.h>
#include <linux/interrupt.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/kernel.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/input/sec_class.h>

#include "bbd.h"

#define WORD_BURST_SIZE			4
#define SPI_DMA_BYTES_PER_WORD		4

#define SSI_MODE_STREAM		0x00
#define SSI_MODE_DEBUG		0x80

#define SSI_MODE_HALF_DUPLEX	0x00
#define SSI_MODE_FULL_DUPLEX	0x40

#define SSI_WRITE_TRANS		0x00
#define SSI_READ_TRANS		0x20

#define SSI_WRITE_HD (SSI_WRITE_TRANS | SSI_MODE_HALF_DUPLEX)
#define SSI_READ_HD  (SSI_READ_TRANS  | SSI_MODE_HALF_DUPLEX)

#define WORK_TYPE_RX 1
#define WORK_TYPE_TX 2

bool ssi_dbg;

//--------------------------------------------------------------
//
//               Structs
//
//--------------------------------------------------------------

#define BCM_SPI_READ_BUF_SIZE	(8*PAGE_SIZE)
#define BCM_SPI_WRITE_BUF_SIZE	(8*PAGE_SIZE)

struct bcm_ssi_tx_frame
{		
	unsigned char cmd;
	unsigned char data[BCM_SPI_WRITE_BUF_SIZE-1];
} __attribute__((__packed__));

struct bcm_ssi_rx_frame
{
	unsigned char status;
	unsigned char len;
	unsigned char data[BCM_SPI_READ_BUF_SIZE-2];
} __attribute__((__packed__));

struct bcm_spi_priv;

struct bcm_rxtx_work {
	struct work_struct work;
	int type;
       	struct bcm_spi_priv *priv;
};

struct bcm_spi_priv
{
	struct spi_device *spi;

	/* Char device stuff */
	struct miscdevice misc;
	bool busy;
	struct circ_buf read_buf;
	struct circ_buf write_buf;
	struct mutex rlock;			/* Lock for read_buf */
	struct mutex wlock;			/* Lock for write_buf */
	char _read_buf[BCM_SPI_READ_BUF_SIZE];
	char _write_buf[BCM_SPI_WRITE_BUF_SIZE];
	wait_queue_head_t poll_wait;		/* for poll */

        /* GPIO pins */
	struct gpio_desc *host_req;
	struct gpio_desc *mcu_req;
	struct gpio_desc *mcu_resp;
	struct gpio_desc *nstandby;	/* GPS_PWR_EN, driven by the daemon */
	struct device *gps_dev;		/* /sys/class/sec/gps */
	struct device *gps_pwr_dev;	/* .../GPS_PWR_EN */
	int irq;

        /* IRQ and its control */
	atomic_t irq_enabled;
	spinlock_t irq_lock;

	/* Work */
	struct bcm_rxtx_work tx_work;
	struct bcm_rxtx_work rx_work;
	struct workqueue_struct *serial_wq;
	atomic_t suspending;

	/* SPI tx/rx buf */
	struct bcm_ssi_tx_frame *tx_buf;
	struct bcm_ssi_rx_frame *rx_buf;
};

static struct bcm_spi_priv *g_bcm_gps;

//--------------------------------------------------------------
//
//               File Operations
//
//--------------------------------------------------------------
static int bcm_spi_open(struct inode *inode, struct file *filp)
{
	/* Initially, file->private_data points device itself and we can get our priv structs from it. */
	struct bcm_spi_priv *priv = container_of(filp->private_data, struct bcm_spi_priv, misc);
	unsigned long int flags;

	pr_info("%s++\n", __func__);

	if (priv->busy)
		return -EBUSY;

	priv->busy = true;

	/* Reset circ buffer */
	priv->read_buf.head = priv->read_buf.tail = 0;
	priv->write_buf.head = priv->write_buf.tail = 0;


	/* Enable irq */
	spin_lock_irqsave( &priv->irq_lock, flags);
	if (!atomic_xchg(&priv->irq_enabled, 1))
		enable_irq(priv->irq);

	spin_unlock_irqrestore( &priv->irq_lock, flags);

	enable_irq_wake(priv->irq);

	filp->private_data = priv;
	pr_info("%s--\n", __func__);
	return 0;
}

static int bcm_spi_release(struct inode *inode, struct file *filp)
{
	struct bcm_spi_priv *priv = filp->private_data;
	unsigned long int flags;

	pr_info("%s++\n", __func__);
	priv->busy = false;

	/* Disable irq */
	spin_lock_irqsave( &priv->irq_lock, flags);
	if (atomic_xchg(&priv->irq_enabled, 0))
		disable_irq_nosync(priv->irq);

	spin_unlock_irqrestore( &priv->irq_lock, flags);

	disable_irq_wake(priv->irq);

	pr_info("%s--\n", __func__);
	return 0;
}

static ssize_t bcm_spi_read(struct file *filp, char __user *buf, size_t size, loff_t *ppos)
{
	struct bcm_spi_priv *priv = filp->private_data;
	struct circ_buf *circ = &priv->read_buf;
	size_t rd_size=0;

	//pr_info("[SSPBBD] %s++\n", __func__);
	mutex_lock(&priv->rlock);

	/* Copy from circ buffer to user
	 * We may require 2 copies from [tail..end] and [end..head]
	 */
	do {
		size_t cnt_to_end = CIRC_CNT_TO_END(circ->head, circ->tail, BCM_SPI_READ_BUF_SIZE);
		size_t copied = min(cnt_to_end, size);

		WARN_ON(copy_to_user(buf + rd_size, (void*) circ->buf + circ->tail, copied));
		size -= copied;
		rd_size += copied;
		circ->tail = (circ->tail + copied) & (BCM_SPI_READ_BUF_SIZE-1);

	} while (size>0 && CIRC_CNT(circ->head, circ->tail, BCM_SPI_READ_BUF_SIZE));
	mutex_unlock(&priv->rlock);


	//pr_info("[SSPBBD] %s--(%zd bytes)\n", __func__, rd_size);
	return rd_size;
}

static ssize_t bcm_spi_write(struct file *filp, const char __user *buf, size_t size, loff_t *ppos)
{
	struct bcm_spi_priv *priv = filp->private_data;
	struct circ_buf *circ = &priv->write_buf;
	size_t wr_size=0;

	//pr_info("[SSPBBD] %s++(%zd bytes)\n", __func__, size);

	mutex_lock(&priv->wlock);
	/* Copy from user into circ buffer
	 * We may require 2 copies from [tail..end] and [end..head]
	 */
	do {
		size_t space_to_end = CIRC_SPACE_TO_END(circ->head, circ->tail, BCM_SPI_WRITE_BUF_SIZE);
		size_t copied = min(space_to_end, size);


		WARN_ON(copy_from_user((void*) circ->buf + circ->head, buf + wr_size, copied));
		size -= copied;
		wr_size += copied;
		circ->head = (circ->head + copied) & (BCM_SPI_WRITE_BUF_SIZE-1);
	} while (size>0 && CIRC_SPACE(circ->head, circ->tail, BCM_SPI_WRITE_BUF_SIZE));

	mutex_unlock(&priv->wlock);

	//pr_info("[SSPBBD] %s--(%zd bytes)\n", __func__, wr_size);

	/* kick start rxtx thread */
	/* we don't want to queue work in suspending and shutdown */
	if (!atomic_read(&priv->suspending))
		queue_work(priv->serial_wq, &priv->tx_work.work);

	return wr_size;
}

static __poll_t bcm_spi_poll(struct file *filp, poll_table *wait)
{
	struct bcm_spi_priv *priv = filp->private_data;
	struct circ_buf *rd_circ = &priv->read_buf;
	struct circ_buf *wr_circ = &priv->write_buf;
	__poll_t mask = 0;

	poll_wait(filp, &priv->poll_wait, wait);

	if (CIRC_CNT(rd_circ->head, rd_circ->tail, BCM_SPI_READ_BUF_SIZE))
		mask |= EPOLLIN;

	if (CIRC_SPACE(wr_circ->head, wr_circ->tail, BCM_SPI_WRITE_BUF_SIZE))
		mask |= EPOLLOUT;

	return mask;
}


static const struct file_operations bcm_spi_fops = {
	.owner          =  THIS_MODULE,
	.open           =  bcm_spi_open,
	.release        =  bcm_spi_release,
	.read           =  bcm_spi_read,
	.write          =  bcm_spi_write,
	.poll           =  bcm_spi_poll,
};



//--------------------------------------------------------------
//
//               Misc. functions
//
//--------------------------------------------------------------

/*
 * bcm4773_hello - wakeup chip by toggling mcu_req while monitoring mcu_resp to check if awake
 *
 */
static bool bcm4773_hello(struct bcm_spi_priv *priv)
{
	int count=0, retries=0;

	gpiod_set_value(priv->mcu_req, 1);
	while (!gpiod_get_value(priv->mcu_resp)) {
		if (count++ > 100) {
			gpiod_set_value(priv->mcu_req, 0);
			pr_err("[SSPBBD] MCU_REQ_RESP timeout. MCU_RESP not responding to MCU_REQ\n");
			return false;
		}

		mdelay(1);

		/*if awake, done */
		if (gpiod_get_value(priv->mcu_resp)) break;

		if (count%20==0 && retries++ < 3) {
			gpiod_set_value(priv->mcu_req, 0);
			mdelay(1);
			gpiod_set_value(priv->mcu_req, 1);
			mdelay(1);
		}
	}
	return true;
}

/*
 * bcm4773_bye - set mcu_req low to let chip go to sleep
 *
 */
static void bcm4773_bye(struct bcm_spi_priv *priv)
{
	gpiod_set_value(priv->mcu_req, 0);
}


static unsigned long clock_get_ms(void)
{
	static u64 init_time;
	u64 now = ktime_get_real_ns() / NSEC_PER_MSEC;

	if (init_time == 0)
		init_time = now;

	return now - init_time;
}


static void pk_log(const char *dir_in, unsigned char* data, int len)
{
	char dir[2] = { dir_in[0], 0 };
	char acB[960];
	char *p = acB;
	int  the_trans = len;
	int i,j,n;

	char ic = 'D';
	char xc = dir[0] == 'r' || dir[0] == 'w' ? 'x':'X';

	if (likely(!ssi_dbg))
		return;

	//FIXME: There is print issue. Printing 7 digits instead of 6 when clock is over 1000000. "% 1000000" added
	// E.g.
	//#999829D w 0x68,     1: A2
	//#999829D r 0x68,    34: 8D 00 01 52 5F B0 01 B0 00 8E 00 01 53 8B B0 01 B0 00 8F 00 01 54 61 B0 01 B0 00 90 00 01 55 B5
	//         r              B0 01
	//#1000001D w 0x68,     1: A1
	//#1000001D r 0x68,     1: 00
	n = len;
	p += snprintf(acB,sizeof(acB),"#%06ld%c %2s,      %5d: ",
			clock_get_ms() % 1000000,ic, dir, n); 

	for (i=0, n=32; i<len; i=j, n=32)
	{
		for(j = i; j < (i + n) && j < len && the_trans != 0; j++,the_trans--) {
			p += snprintf(p,sizeof(acB) - (p - acB), "%02X ", data[j]);
		}
		pr_info("%s\n",acB);
		if(j < len) {
			p = acB;
			if ( the_trans == 0 )  { dir[0] = xc; the_trans--; }
			p += snprintf(acB,sizeof(acB),"         %2s              ",dir);
		}
	}

	if (i==0)
		pr_info("%s\n",acB); 
}



//--------------------------------------------------------------
//
//               SSI tx/rx functions
//
//--------------------------------------------------------------
static int bcm_spi_sync(struct bcm_spi_priv *priv, void *tx_buf, void *rx_buf, int len)
{
	struct spi_message msg;
	struct spi_transfer xfer;
	int ret;

	/* Init */
	spi_message_init(&msg);
	memset(&xfer, 0, sizeof(xfer));
	spi_message_add_tail(&xfer, &msg);

	/* Setup */
	msg.spi = priv->spi;
	xfer.len = len; 
	xfer.tx_buf = tx_buf;
	xfer.rx_buf = rx_buf;

	/* Sync */
	pk_log("w", (unsigned char *)xfer.tx_buf, len);
	ret = spi_sync(msg.spi, &msg);
	pk_log("r", (unsigned char *)xfer.rx_buf, len);

	if (ret)
		pr_err("[SSPBBD} spi_sync error, return=%d\n", ret);

	return ret;
}


static int bcm_ssi_tx(struct bcm_spi_priv *priv, int length)
{
	struct bcm_ssi_tx_frame *tx = priv->tx_buf;
	struct bcm_ssi_rx_frame *rx = priv->rx_buf;
	int ret;

//	pr_info("[SSPBBD]: %s ++ (%d bytes)\n", __func__, length);

	tx->cmd = SSI_WRITE_HD;

	ret = bcm_spi_sync(priv, tx, rx, length+1); //1 for tx cmd

//	pr_info("[SSPBBD]: %s --\n", __func__);
	return ret;
}

static int bcm_ssi_rx( struct bcm_spi_priv *priv, size_t *length)
{
	struct bcm_ssi_tx_frame *tx = priv->tx_buf;
	struct bcm_ssi_rx_frame *rx = priv->rx_buf;
	const unsigned char MAX_RX_LEN = 254;

//	pr_info("[SSPBBD]: %s ++\n", __func__);
	/*
	 * Samsung clears the whole 32 KiB frame for every read; only the
	 * first MAX_RX_LEN + 2 bytes are ever clocked out.
	 */
	memset(tx, 0, MAX_RX_LEN + 2);
  	tx->cmd = SSI_READ_HD;
    rx->status = 0;
  	if (bcm_spi_sync(priv, tx, rx, 2))  // 2 for rx status + len
  		return -1;

  	/* Check Sanity */
  	if (rx->status) {	
  		pr_err("[SSPBBD] spi_sync error, status = 0x%02X\n", rx->status);
  		return -1;
    	}
    	
    if (rx->len == 0)
    {
        rx->len = MAX_RX_LEN;
        pr_err("[SSPBBD] rx->len is still read to 0. set MAX_RX_LEN\n");
    }

	/* Max SSI payload length 255 and max SPI transfer size is 255+2 = 257 which will require DMA
	 * But, we don't want DMA because sometimes it's buggy. So, limit max payload to 254
	 */
	*length = min_t(size_t, MAX_RX_LEN, rx->len);
	if (bcm_spi_sync(priv, tx, rx, *length+2)) // 2 for rx status + len
		return -1; 

	/* Check Sanity */
	if (rx->status) {	
		pr_err("[SSPBBD] spi_sync error, status = 0x%02X\n", rx->status);
		return -1;
	}

	if (rx->len < *length) {
		//pr_err("[SSPBBD]: %s read error. Expected %zd but read %d\n", __func__, *length, rx->len);
	       	*length = rx->len; //workaround 
		//return -1;
	}

//	pr_info("[SSPBBD]: %s -- (%d bytes)\n", __func__, *length);

	return 0;
}

void bcm_on_packet_recieved(void *_priv, unsigned char *data, size_t size)
{
	struct bcm_spi_priv *priv = (struct bcm_spi_priv *)_priv;
	struct circ_buf *rd_circ = &priv->read_buf;
	size_t written=0, avail = size;

	//pr_info("[SSPBBD]: %s ++\n", __func__);
	/* Copy into circ buffer */
	mutex_lock(&priv->rlock);
	do {
		size_t space_to_end = CIRC_SPACE_TO_END(rd_circ->head, rd_circ->tail, BCM_SPI_READ_BUF_SIZE);
		size_t copied = min(space_to_end, avail);

		memcpy((void*) rd_circ->buf + rd_circ->head, data + written, copied);
		avail -= copied;
		written += copied;
		rd_circ->head = (rd_circ->head + copied) & (BCM_SPI_READ_BUF_SIZE-1);

	} while (avail>0 && CIRC_SPACE(rd_circ->head, rd_circ->tail, BCM_SPI_READ_BUF_SIZE));
	mutex_unlock(&priv->rlock); 
	wake_up(&priv->poll_wait);

	if (avail>0)
		pr_err("[SSPBBD]: input overrun error by %zd bytes!\n", avail);

	//pr_info("[SSPBBD]: %s received -- (%d bytes)\n", __func__, size);
}

static void bcm_rxtx_work_func( struct work_struct *work )
{
	struct bcm_rxtx_work *bcm_work =
		container_of(work, struct bcm_rxtx_work, work);
	struct bcm_spi_priv *priv = bcm_work->priv;
	struct circ_buf *wr_circ = &priv->write_buf;

	if (!bcm4773_hello(priv)) {
		pr_err("[SSPBBD]: %s[%s] timeout!!\n", __func__,
		       	bcm_work->type == WORK_TYPE_RX ? "RX WORK" : "TX WORK");
	       	bcm4773_debug_info();
	       	bbd_mcu_reset();
		return;
	}

	do {
		/* Read first */
		if (gpiod_get_value(priv->host_req)) {
			size_t avail;
			/* Receive SSI frame */
			if (bcm_ssi_rx(priv, &avail)) 
				break;

			/* Call BBD */
			bbd_parse_asic_data(priv->rx_buf->data, avail, NULL, priv);
		}

		/* Next, write */
		if (CIRC_CNT(wr_circ->head, wr_circ->tail, BCM_SPI_WRITE_BUF_SIZE)) {
			size_t written=0, avail=0;

			mutex_lock(&priv->wlock);
		       	avail = CIRC_CNT(wr_circ->head, wr_circ->tail, BCM_SPI_WRITE_BUF_SIZE);
			/* For big packet, we should align xfer size to DMA word size and burst size.
			 * That is, SSI payload + one byte command should be multiple of (DMA word size * burst size)
			 */
			if (avail + 1 > 256)
				avail -= (avail % (SPI_DMA_BYTES_PER_WORD * WORD_BURST_SIZE)) + 1; //1 for "1 byte cmd"

			/* Copy from wr_circ the data */
			do {
				size_t cnt_to_end = CIRC_CNT_TO_END(wr_circ->head, wr_circ->tail, BCM_SPI_WRITE_BUF_SIZE);
				size_t copied = min(cnt_to_end, avail);

//				pr_info("[SSPBBD]: %s writing ++ (%d bytes)\n", __func__, copied);

				memcpy(priv->tx_buf->data + written, wr_circ->buf + wr_circ->tail, copied);
				avail -= copied;
				written += copied;
				wr_circ->tail = (wr_circ->tail + copied) & (BCM_SPI_WRITE_BUF_SIZE-1);
//				pr_info("[SSPBBD]: %s writing --\n", __func__);
			} while (avail>0); 
			mutex_unlock(&priv->wlock);

			/* Transmit SSI frame */
			if (bcm_ssi_tx(priv, written))
				break;

			wake_up(&priv->poll_wait);
		}

	} while (gpiod_get_value(priv->host_req) || CIRC_CNT(wr_circ->head, wr_circ->tail, BCM_SPI_WRITE_BUF_SIZE));

	bcm4773_bye(priv);

	/* Enable irq */
	{
		unsigned long int flags;
		spin_lock_irqsave( &priv->irq_lock, flags);

 		/* we dont' want to enable irq when going to suspending */
		if (!atomic_read(&priv->suspending))
			if (!atomic_xchg(&priv->irq_enabled, 1))
				enable_irq(priv->irq);

		spin_unlock_irqrestore( &priv->irq_lock, flags);
	}

}


//--------------------------------------------------------------
//
//               IRQ Handler
//
//--------------------------------------------------------------
static irqreturn_t bcm_irq_handler(int irq, void *pdata)
{
	struct bcm_spi_priv *priv = (struct bcm_spi_priv *) pdata;
	
	if (!gpiod_get_value(priv->host_req))
		return IRQ_HANDLED;
	/* Disable irq */
	spin_lock(&priv->irq_lock);
	if (atomic_xchg(&priv->irq_enabled, 0))
		disable_irq_nosync(priv->irq);

	spin_unlock(&priv->irq_lock);

	/* we don't want to queue work in suspending and shutdown */
	if (!atomic_read(&priv->suspending)) {
		queue_work(priv->serial_wq, &priv->rx_work.work);
	} else {
		/*
		 * The line is masked now and cannot wake the phone any more,
		 * so do not go to sleep with it.  The data is read after the
		 * resume.  This also runs early in every resume that the hub
		 * has caused, and has no effect there.
		 */
		pr_info("[SSPBBD]: data from the hub while suspended\n");
		pm_system_wakeup();
	}

	return IRQ_HANDLED;
}


//--------------------------------------------------------------
//
//               GPS_PWR_EN (nSTANDBY of the BCM4773)
//
//--------------------------------------------------------------
/*
 * Samsung's kernel exports this pin through the GPIO sysfs interface and
 * links it as /sys/class/sec/gps/GPS_PWR_EN; the location hub daemon and
 * gpsd write "1"/"0" to GPS_PWR_EN/value.  The same file, without the GPIO
 * sysfs interface behind it.  The kernel only ever drives the pin low.
 */
static ssize_t value_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct bcm_spi_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", gpiod_get_value_cansleep(priv->nstandby));
}

static ssize_t value_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct bcm_spi_priv *priv = dev_get_drvdata(dev);
	long val;
	int ret;

	ret = kstrtol(buf, 0, &val);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(priv->nstandby, val != 0);
	return count;
}
static DEVICE_ATTR_RW(value);

static void bcm_gps_power_release(struct device *dev)
{
	kfree(dev);
}

static int bcm_gps_power_init(struct bcm_spi_priv *priv)
{
	struct device *dev;
	int ret;

	if (!priv->nstandby)
		return 0;

	priv->gps_dev = sec_device_create(priv, "gps");
	if (IS_ERR(priv->gps_dev)) {
		ret = PTR_ERR(priv->gps_dev);
		priv->gps_dev = NULL;
		return ret;
	}

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev) {
		ret = -ENOMEM;
		goto err_gps;
	}
	device_initialize(dev);
	dev->parent = priv->gps_dev;
	dev->release = bcm_gps_power_release;
	dev_set_drvdata(dev, priv);
	ret = dev_set_name(dev, "GPS_PWR_EN");
	if (!ret)
		ret = device_add(dev);
	if (ret) {
		put_device(dev);
		goto err_gps;
	}
	priv->gps_pwr_dev = dev;

	ret = device_create_file(dev, &dev_attr_value);
	if (ret)
		goto err_pwr;

	return 0;

err_pwr:
	device_unregister(priv->gps_pwr_dev);
	priv->gps_pwr_dev = NULL;
err_gps:
	sec_device_destroy(priv->gps_dev);
	priv->gps_dev = NULL;
	return ret;
}

static void bcm_gps_power_exit(struct bcm_spi_priv *priv)
{
	if (priv->gps_pwr_dev) {
		device_remove_file(priv->gps_pwr_dev, &dev_attr_value);
		device_unregister(priv->gps_pwr_dev);
	}
	if (priv->gps_dev)
		sec_device_destroy(priv->gps_dev);
}

//--------------------------------------------------------------
//
//               SPI driver operations
//
//--------------------------------------------------------------
static void bcm_spi_quiesce(struct bcm_spi_priv *priv)
{
	unsigned long int flags;

	atomic_set(&priv->suspending, 1);

	/* Disable irq */
	spin_lock_irqsave(&priv->irq_lock, flags);
	if (atomic_xchg(&priv->irq_enabled, 0))
		disable_irq_nosync(priv->irq);

	spin_unlock_irqrestore(&priv->irq_lock, flags);

	flush_workqueue(priv->serial_wq);
}

/*
 * Samsung's driver goes to sleep with the interrupt disabled.  In deep sleep
 * that does no harm, the PMU watches the pin itself.  s2idle needs the
 * interrupt: if HOST_REQ rises after this function and before the core has
 * armed the wake-up interrupts, a disabled interrupt is masked and forgotten,
 * HOST_REQ stays high, and nothing from the hub wakes the phone during that
 * sleep.  So stop the transport, but leave the interrupt on.
 */
static int bcm_spi_suspend(struct device *dev)
{
	struct bcm_spi_priv *priv = dev_get_drvdata(dev);
	unsigned long flags;

	pr_info("[SSPBBD]: %s ++ \n", __func__);
	atomic_set(&priv->suspending, 1);
	synchronize_irq(priv->irq);
	flush_workqueue(priv->serial_wq);

	/* The work that has just ended may have left it off */
	spin_lock_irqsave(&priv->irq_lock, flags);
	if (priv->busy && !atomic_xchg(&priv->irq_enabled, 1))
		enable_irq(priv->irq);
	spin_unlock_irqrestore(&priv->irq_lock, flags);

	/* The daemon is frozen: what it has not read waits for the resume */
	pr_info("[SSPBBD]: %s -- %zu bytes unread\n", __func__,
		(size_t)CIRC_CNT(priv->read_buf.head, priv->read_buf.tail,
				 BCM_SPI_READ_BUF_SIZE));
	return 0;
}

static int bcm_spi_resume(struct device *dev)
{
	struct bcm_spi_priv *priv = dev_get_drvdata(dev);
	unsigned long int flags;

	atomic_set(&priv->suspending, 0);

	/*
	 * Enable irq.  Samsung's driver enables it here even when nobody has
	 * /dev/ttyBCM open; with nobody to talk to the chip there is nothing
	 * to read, so only do it for an open device.
	 */
	spin_lock_irqsave(&priv->irq_lock, flags);
	if (priv->busy && !atomic_xchg(&priv->irq_enabled, 1))
		enable_irq(priv->irq);

	spin_unlock_irqrestore( &priv->irq_lock, flags);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bcm_spi_pm_ops, bcm_spi_suspend, bcm_spi_resume);

static void bcm_spi_shutdown(struct spi_device *spi)
{
	struct bcm_spi_priv *priv = spi_get_drvdata(spi);

	/* As Samsung's driver: stop the transport, leave the rest alone */
	pr_info("[SSPBBD]: %s ++ \n", __func__);
	bcm_spi_quiesce(priv);
	pr_info("[SSPBBD]: %s -- \n", __func__);
}

static int bcm_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct bcm_spi_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->spi = spi;

	/*
	 * HOST_REQ: the chip has data (level, high).  MCU_REQ: wake the chip
	 * for a transfer.  MCU_RESP: the chip is awake.  All active high.
	 */
	priv->host_req = devm_gpiod_get(dev, "host-req", GPIOD_IN);
	if (IS_ERR(priv->host_req))
		return dev_err_probe(dev, PTR_ERR(priv->host_req), "host-req\n");
	priv->mcu_req = devm_gpiod_get(dev, "mcu-req", GPIOD_OUT_LOW);
	if (IS_ERR(priv->mcu_req))
		return dev_err_probe(dev, PTR_ERR(priv->mcu_req), "mcu-req\n");
	priv->mcu_resp = devm_gpiod_get(dev, "mcu-resp", GPIOD_IN);
	if (IS_ERR(priv->mcu_resp))
		return dev_err_probe(dev, PTR_ERR(priv->mcu_resp), "mcu-resp\n");
	/* As Samsung's sec_gps driver: low until the daemon raises it */
	priv->nstandby = devm_gpiod_get_optional(dev, "nstandby", GPIOD_OUT_LOW);
	if (IS_ERR(priv->nstandby))
		return dev_err_probe(dev, PTR_ERR(priv->nstandby), "nstandby\n");

	priv->irq = gpiod_to_irq(priv->host_req);
	if (priv->irq < 0)
		return dev_err_probe(dev, priv->irq, "host-req interrupt\n");

	spi->mode = SPI_MODE_3;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup\n");

	priv->tx_buf = devm_kmalloc(dev, sizeof(struct bcm_ssi_tx_frame), GFP_KERNEL);
	priv->rx_buf = devm_kmalloc(dev, sizeof(struct bcm_ssi_rx_frame), GFP_KERNEL);
	if (!priv->tx_buf || !priv->rx_buf)
		return -ENOMEM;

	/* Init - miscdev stuff */
	init_waitqueue_head(&priv->poll_wait);
	priv->read_buf.buf = priv->_read_buf;
	priv->write_buf.buf = priv->_write_buf;
	mutex_init(&priv->rlock);
	mutex_init(&priv->wlock);
	priv->busy = false;

	/* Init - work */
	INIT_WORK(&priv->rx_work.work, bcm_rxtx_work_func);
	priv->rx_work.type = WORK_TYPE_RX;
       	priv->rx_work.priv = priv;
	INIT_WORK(&priv->tx_work.work, bcm_rxtx_work_func);
	priv->tx_work.type = WORK_TYPE_TX;
       	priv->tx_work.priv = priv;
	/* Init - irq stuff */
	spin_lock_init(&priv->irq_lock);
	atomic_set(&priv->irq_enabled, 0);
	atomic_set(&priv->suspending, 0);

	priv->serial_wq = alloc_workqueue("bcm4773_wq", WQ_HIGHPRI|WQ_UNBOUND|WQ_MEM_RECLAIM, 1);
	if (!priv->serial_wq)
		return -ENOMEM;

	/*
	 * The interrupt stays off until the daemon opens /dev/ttyBCM.
	 * Samsung's driver requests it enabled and disables it afterwards,
	 * which lets a level interrupt fire before the work items exist.
	 */
	ret = request_irq(priv->irq, bcm_irq_handler,
			  IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN, "ttyBCM", priv);
	if (ret) {
		dev_err(dev, "Failed to register BCM4773 SPI TTY IRQ %d.\n", priv->irq);
		goto free_wq;
	}

	spi_set_drvdata(spi, priv);
	g_bcm_gps = priv;

	ret = bcm_gps_power_init(priv);
	if (ret) {
		dev_err(dev, "GPS_PWR_EN: %d\n", ret);
		goto free_irq;
	}

	/* Init BBD & SSP */
	ret = bbd_init(dev);
	if (ret)
		goto free_gps;

	/* Register misc device */
	priv->misc.minor = MISC_DYNAMIC_MINOR;
	priv->misc.name = "ttyBCM";
	priv->misc.fops = &bcm_spi_fops;

	ret = misc_register(&priv->misc);
	if (ret) {
		dev_err(dev, "Failed to register bcm_gps_spi's misc dev. err=%d\n", ret);
		goto free_bbd;
	}

	dev_notice(dev, "[SSPBBD]: Probe OK. irq=%d\n", priv->irq);
	return 0;

free_bbd:
	bbd_exit();
free_gps:
	bcm_gps_power_exit(priv);
free_irq:
	g_bcm_gps = NULL;
	free_irq(priv->irq, priv);
free_wq:
	destroy_workqueue(priv->serial_wq);
	return ret;
}


static void bcm_spi_remove(struct spi_device *spi)
{
	struct bcm_spi_priv *priv = spi_get_drvdata(spi);

	pr_notice("[SSPBBD]:  %s : called\n", __func__);

	misc_deregister(&priv->misc);
	bcm_spi_quiesce(priv);
	bbd_exit();
	bcm_gps_power_exit(priv);

	free_irq(priv->irq, priv);
	destroy_workqueue(priv->serial_wq);

	g_bcm_gps = NULL;
}

void bcm4773_debug_info(void) 
{
    int pin_ttyBCM, pin_MCU_REQ, pin_MCU_RESP;
    int irq_enabled;

    if (!g_bcm_gps)
	    return;

    pin_ttyBCM = gpiod_get_value(g_bcm_gps->host_req);
    pin_MCU_REQ = gpiod_get_value(g_bcm_gps->mcu_req);
    pin_MCU_RESP = gpiod_get_value(g_bcm_gps->mcu_resp);

    irq_enabled = atomic_read(&g_bcm_gps->irq_enabled);

    printk("[SSPBBD]: %s pin_ttyBCM:%d, pin_MCU_REQ:%d, pin_MCU_RESP:%d\n",
		    __func__, pin_ttyBCM, pin_MCU_REQ, pin_MCU_RESP);
    printk("[SSPBBD]: %s irq_enabled:%d\n", __func__, irq_enabled);
}


static const struct spi_device_id bcm_spi_id[] = {
	{ "bcm4773-ssp" },
	{}
};
MODULE_DEVICE_TABLE(spi, bcm_spi_id);

static const struct of_device_id match_table[] = {
	{ .compatible = "samsung,bcm4773-ssp" },
	{},
};
MODULE_DEVICE_TABLE(of, match_table);

static struct spi_driver bcm_spi_driver =
{
	.id_table = bcm_spi_id,
	.probe = bcm_spi_probe,
	.remove = bcm_spi_remove,
	.shutdown = bcm_spi_shutdown,
	.driver = {
		.name = "bcm4773-ssp",
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&bcm_spi_pm_ops),
		.of_match_table = match_table,
	},
};

/*
 * One module: the "sensors" class of the sensor attributes has to exist
 * before the hub is probed.
 */
static int __init bcm_spi_init(void)
{
	int ret;

	ret = sensors_class_init();
	if (ret)
		return ret;

	ret = spi_register_driver(&bcm_spi_driver);
	if (ret)
		sensors_class_exit();

	return ret;
}
module_init(bcm_spi_init);

static void __exit bcm_spi_exit(void)
{
	spi_unregister_driver(&bcm_spi_driver);
	sensors_class_exit();
}
module_exit(bcm_spi_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("BCM SPI/SSI Driver");
