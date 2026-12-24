// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S3FWRN5 family transport for the Android userspace NCI stack.
 * The ABI and power sequence follow Samsung's SM-G935K sec_nfc driver.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define SEC_NFC_SET_MODE	_IOW('S', 1, unsigned int)
#define SEC_NFC_SLEEP		_IOW('S', 2, unsigned int)
#define SEC_NFC_WAKEUP		_IOW('S', 3, unsigned int)
#define SEC_NFC_HEADER		3
#define SEC_NFC_VEN_MS		100

struct sec_nfc {
	struct miscdevice misc;
	struct kref ref;
	struct i2c_client *client;
	struct gpio_desc *en;
	struct gpio_desc *wake;
	struct gpio_desc *req;
	struct gpio_desc *data;	/* the level of the data interrupt */
	struct clk *clk;
	struct mutex clk_lock;
	int clk_irq;
	bool clk_on;

	struct mutex lock;
	wait_queue_head_t wait;
	bool opened;
	bool powered;
	bool wake_irq;
	bool armed;
	bool ready;
	u8 payload;
	u8 buf[SEC_NFC_HEADER + U8_MAX];
};

static void sec_nfc_free(struct kref *ref)
{
	kfree(container_of(ref, struct sec_nfc, ref));
}

static void sec_nfc_put(void *data)
{
	struct sec_nfc *nfc = data;

	kref_put(&nfc->ref, sec_nfc_free);
}

static int sec_nfc_clock(struct sec_nfc *nfc, bool follow)
{
	int ret = 0;

	mutex_lock(&nfc->clk_lock);
	if (follow) {
		ret = gpiod_get_value_cansleep(nfc->req);
		if (ret < 0)
			goto out;
		follow = ret;
		ret = 0;
	}

	if (follow != nfc->clk_on) {
		if (follow)
			ret = clk_prepare_enable(nfc->clk);
		else
			clk_disable_unprepare(nfc->clk);
		if (!ret)
			nfc->clk_on = follow;
	}
out:
	mutex_unlock(&nfc->clk_lock);
	return ret;
}

static irqreturn_t sec_nfc_clk_irq(int irq, void *data)
{
	struct sec_nfc *nfc = data;

	if (sec_nfc_clock(nfc, true))
		dev_err_ratelimited(&nfc->client->dev, "clock request failed\n");
	return IRQ_HANDLED;
}

static irqreturn_t sec_nfc_irq(int irq, void *data)
{
	struct sec_nfc *nfc = data;

	/*
	 * The chip holds the line until its data has been read. A pulse that
	 * is over already announces nothing and must not keep the phone awake
	 * (Samsung: "Warning,irq-gpio state is low").
	 */
	if (nfc->data && !gpiod_get_value(nfc->data)) {
		dev_dbg(&nfc->client->dev, "pulse without data\n");
		return IRQ_HANDLED;
	}

	/* Discard the power-up pulse before the first command. */
	if (READ_ONCE(nfc->armed)) {
		WRITE_ONCE(nfc->ready, true);
		pm_wakeup_event(&nfc->client->dev, 2000);
		wake_up_interruptible(&nfc->wait);
	}
	return IRQ_HANDLED;
}

static int sec_nfc_power(struct sec_nfc *nfc, bool on)
{
	struct i2c_client *client = nfc->client;
	int ret;

	if (on == nfc->powered)
		return 0;

	if (on) {
		msleep(SEC_NFC_VEN_MS);
		gpiod_set_value_cansleep(nfc->en, 0);
		enable_irq(nfc->clk_irq);
		ret = sec_nfc_clock(nfc, true);
		if (ret) {
			disable_irq(nfc->clk_irq);
			gpiod_set_value_cansleep(nfc->en, 1);
			sec_nfc_clock(nfc, false);
			return ret;
		}
		enable_irq(client->irq);
		if (device_may_wakeup(&client->dev))
			nfc->wake_irq = !enable_irq_wake(client->irq);
		msleep(SEC_NFC_VEN_MS / 2);
	} else {
		if (nfc->wake_irq) {
			disable_irq_wake(client->irq);
			nfc->wake_irq = false;
		}
		disable_irq(client->irq);
		disable_irq(nfc->clk_irq);
		gpiod_set_value_cansleep(nfc->en, 1);
		gpiod_set_value_cansleep(nfc->wake, 0);
		sec_nfc_clock(nfc, false);
		nfc->armed = false;
		nfc->ready = false;
		nfc->payload = 0;
		pm_relax(&client->dev);
	}
	nfc->powered = on;
	return 0;
}

static long sec_nfc_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct sec_nfc *nfc = file->private_data;

	guard(mutex)(&nfc->lock);
	if (!nfc->client)
		return -ENODEV;

	switch (cmd) {
	case SEC_NFC_SET_MODE:
		/* No firmware download or factory modes on this interface. */
		if (arg > 1)
			return -EINVAL;
		return sec_nfc_power(nfc, arg);
	case SEC_NFC_SLEEP:
	case SEC_NFC_WAKEUP:
		if (!nfc->powered)
			return -EHOSTDOWN;
		gpiod_set_value_cansleep(nfc->wake, cmd == SEC_NFC_WAKEUP);
		/* The HAL is done with the last data, as in Samsung's driver */
		if (cmd == SEC_NFC_SLEEP)
			pm_relax(&nfc->client->dev);
		return 0;
	default:
		return -ENOTTY;
	}
}

static ssize_t sec_nfc_write(struct file *file, const char __user *buf,
			     size_t len, loff_t *pos)
{
	struct sec_nfc *nfc = file->private_data;
	int ret;

	if (len < SEC_NFC_HEADER || len > sizeof(nfc->buf))
		return -EMSGSIZE;

	guard(mutex)(&nfc->lock);
	if (!nfc->powered)
		return -ENODEV;
	if (copy_from_user(nfc->buf, buf, len))
		return -EFAULT;
	if (len != SEC_NFC_HEADER + nfc->buf[2])
		return -EINVAL;

	WRITE_ONCE(nfc->armed, true);
	ret = i2c_master_send(nfc->client, nfc->buf, len);
	if (ret < 0)
		return ret;
	return ret == len ? ret : -EIO;
}

static __poll_t sec_nfc_poll(struct file *file, poll_table *wait)
{
	struct sec_nfc *nfc = file->private_data;

	poll_wait(file, &nfc->wait, wait);
	guard(mutex)(&nfc->lock);
	if (!nfc->client)
		return EPOLLHUP | EPOLLERR;

	/* Only the header reader polls. A second HAL thread reads the body. */
	return !nfc->payload && READ_ONCE(nfc->ready) ? EPOLLIN | EPOLLRDNORM : 0;
}

static ssize_t sec_nfc_read(struct file *file, char __user *buf, size_t len,
			    loff_t *pos)
{
	struct sec_nfc *nfc = file->private_data;
	int ret;

	guard(mutex)(&nfc->lock);
	if (!nfc->powered)
		return -ENODEV;

	/* A read past the end of an NCI frame stalls this I2C controller. */
	if (len != (nfc->payload ? nfc->payload : SEC_NFC_HEADER))
		return -EMSGSIZE;
	if (!nfc->payload && !xchg(&nfc->ready, false))
		return -EAGAIN;

	ret = i2c_master_recv(nfc->client, nfc->buf, len);
	if (ret != len) {
		nfc->payload = 0;
		return ret < 0 ? ret : -EIO;
	}
	nfc->payload = nfc->payload ? 0 : nfc->buf[2];
	if (!nfc->payload && READ_ONCE(nfc->ready))
		wake_up_interruptible(&nfc->wait);

	return copy_to_user(buf, nfc->buf, len) ? -EFAULT : ret;
}

static int sec_nfc_open(struct inode *inode, struct file *file)
{
	struct sec_nfc *nfc = container_of(file->private_data, struct sec_nfc, misc);

	guard(mutex)(&nfc->lock);
	if (nfc->opened)
		return -EBUSY;
	nfc->opened = true;
	kref_get(&nfc->ref);
	file->private_data = nfc;
	return nonseekable_open(inode, file);
}

static int sec_nfc_release(struct inode *inode, struct file *file)
{
	struct sec_nfc *nfc = file->private_data;

	mutex_lock(&nfc->lock);
	sec_nfc_power(nfc, false);
	nfc->opened = false;
	mutex_unlock(&nfc->lock);
	sec_nfc_put(nfc);
	return 0;
}

static const struct file_operations sec_nfc_fops = {
	.owner = THIS_MODULE,
	.open = sec_nfc_open,
	.release = sec_nfc_release,
	.unlocked_ioctl = sec_nfc_ioctl,
	.compat_ioctl = sec_nfc_ioctl,
	.write = sec_nfc_write,
	.read = sec_nfc_read,
	.poll = sec_nfc_poll,
};

static int sec_nfc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sec_nfc *nfc;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	nfc = kzalloc_obj(*nfc);
	if (!nfc)
		return -ENOMEM;
	kref_init(&nfc->ref);
	ret = devm_add_action_or_reset(dev, sec_nfc_put, nfc);
	if (ret)
		return ret;

	nfc->client = client;
	i2c_set_clientdata(client, nfc);
	mutex_init(&nfc->lock);
	mutex_init(&nfc->clk_lock);
	init_waitqueue_head(&nfc->wait);

	nfc->en = devm_gpiod_get(dev, "en", GPIOD_OUT_HIGH);
	if (IS_ERR(nfc->en))
		return dev_err_probe(dev, PTR_ERR(nfc->en), "enable GPIO\n");
	nfc->wake = devm_gpiod_get(dev, "wake", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->wake))
		return dev_err_probe(dev, PTR_ERR(nfc->wake), "wake GPIO\n");
	nfc->req = devm_gpiod_get(dev, "clk-req", GPIOD_IN);
	if (IS_ERR(nfc->req))
		return dev_err_probe(dev, PTR_ERR(nfc->req), "clock request GPIO\n");
	nfc->data = devm_gpiod_get_optional(dev, "data-ready", GPIOD_IN);
	if (IS_ERR(nfc->data))
		return dev_err_probe(dev, PTR_ERR(nfc->data), "data ready GPIO\n");
	nfc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(nfc->clk))
		return dev_err_probe(dev, PTR_ERR(nfc->clk), "reference clock\n");
	nfc->clk_irq = gpiod_to_irq(nfc->req);
	if (nfc->clk_irq < 0)
		return nfc->clk_irq;
	ret = devm_request_threaded_irq(dev, nfc->clk_irq, NULL, sec_nfc_clk_irq,
					IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "nfc-clk-req", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "clock request IRQ\n");
	ret = devm_request_irq(dev, client->irq, sec_nfc_irq, IRQF_NO_AUTOEN,
			       "sec-nfc", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "data ready IRQ\n");

	nfc->misc.minor = MISC_DYNAMIC_MINOR;
	nfc->misc.name = "sec-nfc";
	nfc->misc.parent = dev;
	nfc->misc.fops = &sec_nfc_fops;
	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = misc_register(&nfc->misc);
	if (ret)
		device_init_wakeup(dev, false);
	return ret;
}

static void sec_nfc_shutdown(struct i2c_client *client)
{
	struct sec_nfc *nfc = i2c_get_clientdata(client);

	guard(mutex)(&nfc->lock);
	sec_nfc_power(nfc, false);
}

static void sec_nfc_remove(struct i2c_client *client)
{
	struct sec_nfc *nfc = i2c_get_clientdata(client);

	misc_deregister(&nfc->misc);
	mutex_lock(&nfc->lock);
	sec_nfc_power(nfc, false);
	nfc->client = NULL;
	mutex_unlock(&nfc->lock);
	wake_up_interruptible(&nfc->wait);
	device_init_wakeup(&client->dev, false);
}

static const struct of_device_id sec_nfc_of_match[] = {
	{ .compatible = "samsung,s3fwrn5-i2c" },
	{}
};
MODULE_DEVICE_TABLE(of, sec_nfc_of_match);

static struct i2c_driver sec_nfc_driver = {
	.driver = {
		.name = "sec-nfc",
		.of_match_table = sec_nfc_of_match,
	},
	.probe = sec_nfc_probe,
	.remove = sec_nfc_remove,
	.shutdown = sec_nfc_shutdown,
};
module_i2c_driver(sec_nfc_driver);

MODULE_DESCRIPTION("Samsung NFC I2C transport for userspace NCI");
MODULE_LICENSE("GPL");
