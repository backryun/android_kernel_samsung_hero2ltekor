// SPDX-License-Identifier: GPL-2.0
/* MAX77854 micro-USB ID detection and host power sequencing. */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#define ID_MASK		(MAX77854_STATUS1_ADC | MAX77854_STATUS1_ADCERR | \
			 MAX77854_STATUS1_ADC1K)
#define CHARGER_MASK	(MAX77854_STATUS2_CHGTYP | MAX77854_STATUS2_CHGDETRUN | \
			 MAX77854_STATUS2_DXOVP)

/* Only the worker touches the switch, its saved state and the VBUS reference. */
struct max77854_conn {
	struct device *dev;
	struct regmap *map;
	struct usb_role_switch *sw;
	struct regulator *vbus;
	struct delayed_work work;
	unsigned int ctrl, cdet;
	unsigned long ready, deadline;
	bool routed;
	bool powered;
	bool blocked;
	bool stopping;
};

static bool max77854_otg_id(const u8 *status)
{
	return !(status[0] & ID_MASK) && !(status[1] & CHARGER_MASK);
}

static int max77854_conn_prepare(struct max77854_conn *conn)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(conn->map, MAX77854_MUIC_REG_CTRL1, &conn->ctrl);
	if (ret)
		return ret;
	ret = regmap_read(conn->map, MAX77854_MUIC_REG_CDETCTRL1, &conn->cdet);
	if (ret)
		return ret;

	/* Don't take over an audio, UART or other accessory route. */
	conn->ctrl &= MAX77854_CTRL1_COM_MASK;
	if (conn->ctrl && conn->ctrl != MAX77854_CTRL1_COM_USB)
		return -EBUSY;

	conn->routed = true;
	ret = regmap_clear_bits(conn->map, MAX77854_MUIC_REG_CDETCTRL1,
				MAX77854_CDETCTRL1_CHGDETEN);
	if (ret)
		return ret;
	ret = regmap_update_bits(conn->map, MAX77854_MUIC_REG_CTRL1,
				 MAX77854_CTRL1_COM_MASK, MAX77854_CTRL1_COM_USB);
	if (ret)
		return ret;

	ret = regmap_read(conn->map, MAX77854_MUIC_REG_CDETCTRL1, &reg);
	if (ret || (reg & MAX77854_CDETCTRL1_CHGDETEN))
		return ret ?: -EIO;
	ret = regmap_read(conn->map, MAX77854_MUIC_REG_CTRL1, &reg);
	if (ret || (reg & MAX77854_CTRL1_COM_MASK) != MAX77854_CTRL1_COM_USB)
		return ret ?: -EIO;

	/* DWC3 tears down the gadget asynchronously before creating xHCI. */
	conn->ready = jiffies + msecs_to_jiffies(50);
	conn->deadline = jiffies + msecs_to_jiffies(1000);
	return usb_role_switch_set_role(conn->sw, USB_ROLE_HOST);
}

static int max77854_conn_stop(struct max77854_conn *conn)
{
	int ret;

	if (conn->powered) {
		ret = regulator_disable(conn->vbus);
		if (ret)
			return ret;
		conn->powered = false;
		/* Same VBUS discharge interval as Samsung's MAX77854 driver. */
		msleep(50);
	}
	if (!conn->routed)
		return 0;

	ret = usb_role_switch_set_role(conn->sw, USB_ROLE_DEVICE);
	if (ret)
		return ret;
	ret = regmap_update_bits(conn->map, MAX77854_MUIC_REG_CTRL1,
				 MAX77854_CTRL1_COM_MASK, conn->ctrl);
	if (ret)
		return ret;
	ret = regmap_update_bits(conn->map, MAX77854_MUIC_REG_CDETCTRL1,
				 MAX77854_CDETCTRL1_CHGDETEN, conn->cdet);
	if (ret)
		return ret;
	conn->routed = false;
	dev_info(conn->dev, "VBUS off, device role requested\n");
	return 0;
}

static void max77854_conn_work(struct work_struct *work)
{
	struct max77854_conn *conn = container_of(to_delayed_work(work),
						 struct max77854_conn, work);
	unsigned int flags = 0;
	u8 status[2];
	int ret;

	if (conn->stopping)
		goto stop;
	ret = regmap_bulk_read(conn->map, MAX77854_MUIC_REG_STATUS1, status, 2);
	if (ret)
		goto fault;
	if (!max77854_otg_id(status)) {
		/* Keep a fault latched until ID is positively observed open. */
		if ((status[0] & ID_MASK) == MAX77854_STATUS1_ADC)
			conn->blocked = false;
		else if (conn->routed)
			conn->blocked = true;
		goto stop;
	}
	if (conn->blocked)
		goto stop;

	if (conn->powered) {
		ret = regulator_get_error_flags(conn->vbus, &flags);
		if (ret || flags || !(status[1] & MAX77854_STATUS2_VBVOLT)) {
			ret = ret ?: -EIO;
			goto fault;
		}
		/* Cover a missed detach or bypass interrupt. */
		schedule_delayed_work(&conn->work, msecs_to_jiffies(250));
		return;
	}

	if (status[1] & MAX77854_STATUS2_VBVOLT) {
		ret = -EBUSY;
		goto fault;
	}
	if (!conn->routed) {
		pm_stay_awake(conn->dev);
		ret = max77854_conn_prepare(conn);
		if (ret)
			goto fault;
		goto settle;
	}
	if (time_before(jiffies, conn->ready))
		goto settle;
	if (usb_role_switch_get_role(conn->sw) != USB_ROLE_HOST) {
		if (time_before(jiffies, conn->deadline))
			goto settle;
		ret = -ETIMEDOUT;
		goto fault;
	}

	ret = regulator_is_enabled(conn->vbus);
	if (ret) {
		ret = ret > 0 ? -EBUSY : ret;
		goto fault;
	}
	ret = regulator_enable(conn->vbus);
	if (ret)
		goto fault;
	conn->powered = true;
	dev_info(conn->dev, "ID grounded, host role, VBUS on\n");
settle:
	schedule_delayed_work(&conn->work, msecs_to_jiffies(50));
	return;

fault:
	if (conn->routed || !conn->blocked)
		dev_warn_ratelimited(conn->dev, "OTG inhibited: %d, regulator flags %#x\n",
				     ret, flags);
	conn->blocked = true;
stop:
	ret = max77854_conn_stop(conn);
	if (ret) {
		conn->stopping = true;
		dev_err_ratelimited(conn->dev, "OTG shutdown failed: %d\n", ret);
		goto settle;
	}
	pm_relax(conn->dev);
	if (conn->stopping) {
		conn->stopping = false;
		schedule_delayed_work(&conn->work, 0);
	}
}

static irqreturn_t max77854_conn_irq(int irq, void *data)
{
	struct max77854_conn *conn = data;

	mod_delayed_work(system_wq, &conn->work, 0);
	return IRQ_HANDLED;
}

static void max77854_conn_shutdown(struct platform_device *pdev)
{
	struct max77854_conn *conn = platform_get_drvdata(pdev);

	disable_delayed_work_sync(&conn->work);
	if (max77854_conn_stop(conn))
		dev_err(conn->dev, "OTG shutdown failed\n");
	pm_relax(conn->dev);
}

static void max77854_conn_release(void *data)
{
	struct platform_device *pdev = data;
	struct max77854_conn *conn = platform_get_drvdata(pdev);

	max77854_conn_shutdown(pdev);
	usb_role_switch_put(conn->sw);
}

static int max77854_conn_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct max77854_conn *conn;
	int adc, byp, ret;

	adc = platform_get_irq_byname(pdev, "adc");
	if (adc < 0)
		return adc;
	byp = platform_get_irq_byname(pdev, "bypass");
	if (byp < 0)
		return byp;

	conn = devm_kzalloc(dev, sizeof(*conn), GFP_KERNEL);
	if (!conn)
		return -ENOMEM;

	conn->dev = dev;
	conn->map = dev_get_regmap(dev->parent, NULL);
	if (!conn->map)
		return -ENODEV;
	conn->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(conn->vbus))
		return dev_err_probe(dev, PTR_ERR(conn->vbus), "missing VBUS\n");
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	conn->sw = usb_role_switch_get(dev);
	if (IS_ERR_OR_NULL(conn->sw))
		return dev_err_probe(dev, conn->sw ? PTR_ERR(conn->sw) : -ENODEV,
				     "missing USB role switch\n");

	INIT_DELAYED_WORK(&conn->work, max77854_conn_work);
	platform_set_drvdata(pdev, conn);
	ret = devm_add_action_or_reset(dev, max77854_conn_release, pdev);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, byp, NULL, max77854_conn_irq,
					IRQF_ONESHOT, "max77854-bypass", conn);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, adc, NULL, max77854_conn_irq,
					IRQF_ONESHOT, "max77854-id", conn);
	if (ret)
		return ret;
	dev_info(dev, "micro-USB ID and VBUS monitoring ready\n");
	schedule_delayed_work(&conn->work, 0);
	return 0;
}

static int max77854_conn_suspend(struct device *dev)
{
	struct max77854_conn *conn = dev_get_drvdata(dev);

	disable_delayed_work_sync(&conn->work);
	if (!conn->routed)
		return 0;
	if (enable_delayed_work(&conn->work))
		schedule_delayed_work(&conn->work, 0);
	return -EBUSY;
}

static int max77854_conn_resume(struct device *dev)
{
	struct max77854_conn *conn = dev_get_drvdata(dev);

	if (enable_delayed_work(&conn->work))
		schedule_delayed_work(&conn->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77854_conn_pm, max77854_conn_suspend,
				max77854_conn_resume);

static const struct of_device_id max77854_conn_match[] = {
	{ .compatible = "maxim,max77854-usb-connector" },
	{}
};
MODULE_DEVICE_TABLE(of, max77854_conn_match);

static struct platform_driver max77854_conn_driver = {
	.probe = max77854_conn_probe,
	.shutdown = max77854_conn_shutdown,
	.driver = {
		.name = "max77854-connector",
		.of_match_table = max77854_conn_match,
		.pm = pm_sleep_ptr(&max77854_conn_pm),
	},
};
module_platform_driver(max77854_conn_driver);

MODULE_DESCRIPTION("MAX77854 micro-USB connector");
MODULE_LICENSE("GPL");
