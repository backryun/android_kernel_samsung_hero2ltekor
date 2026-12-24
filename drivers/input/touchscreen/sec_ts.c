// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung LSI "sec_ts" touchscreen controller of the Galaxy S7 edge.
 *
 * Register map and event format from Samsung's
 * drivers/input/touchscreen/sec_ts/ (SM-G935, Linux 3.18).  It is not the
 * map of s6sy761.c: sense on/off, the event read and the touch function
 * register have other numbers and the event bytes are laid out differently.
 *
 * Left out on purpose: every firmware path (Samsung's probe compares
 * versions and flashes), calibration, self test, raw data, low power
 * gestures, hover, cover, charger and grip settings.  The driver never
 * writes the controller's flash or its non-volatile memory.
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/sec_class.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/sysfs.h>

/*
 * The name the 5.10 port of this phone gave the device.  Samsung's driver
 * says "sec_touchscreen", and the ROM's sec_touchscreen.idc/.kl apply to
 * that name only.
 */
#define SEC_TS_INPUT_NAME		"sec_ts"

/* writes */
#define SEC_TS_CMD_SENSE_ON		0x40
#define SEC_TS_CMD_SENSE_OFF		0x41
#define SEC_TS_CMD_CLEAR_EVENT_STACK	0x60
#define SEC_TS_CMD_SET_TOUCHFUNCTION	0x63

/* reads */
#define SEC_TS_READ_DEVICE_ID		0x52
#define SEC_TS_READ_SUB_ID		0x53
#define SEC_TS_READ_BOOT_STATUS		0x55
#define SEC_TS_READ_TS_STATUS		0x70
#define SEC_TS_READ_ONE_EVENT		0x71
#define SEC_TS_READ_IMG_VERSION		0xa5

#define SEC_TS_STATUS_APP_MODE		0x20
#define SEC_TS_SYSTEM_MODE_FLASH	4

#define SEC_TS_FUNC_MUTUAL		BIT(0)
#define SEC_TS_FUNC_GLOVE		BIT(3)

#define SEC_TS_EVENT_SIZE		8
#define SEC_TS_MAX_EVENTS		32
#define SEC_TS_MAX_FINGERS		10
#define SEC_TS_MAX_COORD		4095

/* byte 0 of an event: bits 7..6 */
#define SEC_TS_EID_STATUS		0
#define SEC_TS_EID_COORDINATE		1
#define SEC_TS_EID_GESTURE		2

/* a status event is identified by all of byte 0 */
#define SEC_TS_STATUS_ACK		1
#define SEC_TS_STATUS_ERR		2
#define SEC_TS_ACK_BOOT_COMPLETE	0x0c
#define SEC_TS_ERR_QUEUE_FULL		0x29
#define SEC_TS_ERR_ESD			0xff
#define SEC_TS_BOOT_WATCHDOG		0x20

/* coordinate event, byte 0 bits 2..0 and 5..3 */
#define SEC_TS_ACTION_PRESS		1
#define SEC_TS_ACTION_MOVE		2
#define SEC_TS_ACTION_RELEASE		3
#define SEC_TS_TYPE_NORMAL		0
#define SEC_TS_TYPE_GLOVE		3
#define SEC_TS_TYPE_PALM		6

#define SEC_TS_CMD_LEN			64
#define SEC_TS_RESULT_LEN		96

enum sec_ts_cmd_state {
	SEC_TS_CMD_WAITING,
	SEC_TS_CMD_RUNNING,
	SEC_TS_CMD_OK,
	SEC_TS_CMD_FAIL,
	SEC_TS_CMD_NOT_APPLICABLE,
};

struct sec_ts {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct device *sec_dev;

	struct mutex io_lock;	/* a register read is two transfers */
	struct mutex lock;	/* sensing, enabled, suspended, cmd_* */

	bool enabled;		/* what user space asked for */
	bool suspended;
	bool sensing;
	bool glove_restore_failed;
	u8 touch_functions;
	u8 img_ver[4];

	enum sec_ts_cmd_state cmd_state;
	char cmd_result[SEC_TS_RESULT_LEN];
};

static int sec_ts_write(struct sec_ts *ts, u8 reg, const u8 *data, int len)
{
	u8 buf[4];
	int ret;

	if (len < 0 || len > (int)sizeof(buf) - 1)
		return -EINVAL;

	buf[0] = reg;
	if (len)
		memcpy(&buf[1], data, len);

	guard(mutex)(&ts->io_lock);

	ret = i2c_master_send(ts->client, buf, len + 1);
	if (ret < 0)
		return ret;

	return ret == len + 1 ? 0 : -EIO;
}

/*
 * Samsung's driver sends the register number and fetches the data in two
 * transfers, with a stop in between and 100 us apart.
 */
static int sec_ts_read(struct sec_ts *ts, u8 reg, u8 *data, int len)
{
	int ret;

	guard(mutex)(&ts->io_lock);

	ret = i2c_master_send(ts->client, &reg, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;

	udelay(100);

	ret = i2c_master_recv(ts->client, data, len);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static void sec_ts_release_all(struct sec_ts *ts)
{
	int i;

	for (i = 0; i < SEC_TS_MAX_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void sec_ts_status_event(struct sec_ts *ts, const u8 *ev)
{
	struct device *dev = &ts->client->dev;
	int ret;

	if (!ev[0])
		return;

	dev_dbg(dev, "status %*ph\n", SEC_TS_EVENT_SIZE, ev);

	if (ev[0] == SEC_TS_STATUS_ACK && ev[1] == SEC_TS_ACK_BOOT_COMPLETE &&
	    ev[2] == SEC_TS_BOOT_WATCHDOG) {
		/* The controller restarted by itself and no longer scans. */
		dev_warn(dev, "controller restarted by its watchdog\n");
		sec_ts_release_all(ts);
		if (ts->touch_functions)
			sec_ts_write(ts, SEC_TS_CMD_SET_TOUCHFUNCTION,
				     &ts->touch_functions, 1);
		ret = sec_ts_write(ts, SEC_TS_CMD_SENSE_ON, NULL, 0);
		if (ret)
			dev_err(dev, "sense on failed: %d\n", ret);
	} else if (ev[0] == SEC_TS_STATUS_ERR &&
		   ev[1] == SEC_TS_ERR_QUEUE_FULL) {
		dev_warn(dev, "event queue of the controller was full\n");
		sec_ts_release_all(ts);
	} else if (ev[0] == SEC_TS_STATUS_ERR && ev[1] == SEC_TS_ERR_ESD) {
		/* Samsung's driver power cycles here; the rails are not ours. */
		dev_err(dev, "controller reports ESD, not handled\n");
		sec_ts_release_all(ts);
	}
}

static void sec_ts_coordinate_event(struct sec_ts *ts, const u8 *ev)
{
	unsigned int action = ev[0] & 0x7;
	unsigned int type = (ev[0] >> 3) & 0x7;
	int slot = (ev[1] & 0xf) - 1;
	unsigned int x = (ev[2] << 4) | (ev[4] >> 4);
	unsigned int y = (ev[3] << 4) | (ev[4] & 0xf);

	/* Slot 10 is the hover object, which is never switched on here. */
	if (slot < 0 || slot >= SEC_TS_MAX_FINGERS)
		return;

	if (type != SEC_TS_TYPE_NORMAL && type != SEC_TS_TYPE_GLOVE &&
	    type != SEC_TS_TYPE_PALM)
		return;

	input_mt_slot(ts->input, slot);

	switch (action) {
	case SEC_TS_ACTION_PRESS:
	case SEC_TS_ACTION_MOVE:
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, ev[6]);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, ev[7]);
		break;
	case SEC_TS_ACTION_RELEASE:
		input_mt_report_slot_inactive(ts->input);
		break;
	default:
		break;
	}
}

static irqreturn_t sec_ts_irq(int irq, void *data)
{
	struct sec_ts *ts = data;
	struct device *dev = &ts->client->dev;
	u8 ev[SEC_TS_EVENT_SIZE];
	bool more = false;
	int count = 0;
	int ret;

	/* One event per read until a status event or an empty queue. */
	do {
		ret = sec_ts_read(ts, SEC_TS_READ_ONE_EVENT, ev, sizeof(ev));
		if (ret) {
			dev_err_ratelimited(dev, "event read failed: %d\n",
					    ret);
			/* The line is level triggered: do not spin on it. */
			msleep(20);
			break;
		}

		if (++count > SEC_TS_MAX_EVENTS) {
			dev_warn_ratelimited(dev, "too many events at once\n");
			sec_ts_write(ts, SEC_TS_CMD_CLEAR_EVENT_STACK, NULL, 0);
			break;
		}

		switch (ev[0] >> 6) {
		case SEC_TS_EID_STATUS:
			sec_ts_status_event(ts, ev);
			more = false;
			break;
		case SEC_TS_EID_COORDINATE:
			sec_ts_coordinate_event(ts, ev);
			more = true;
			break;
		default:
			/* gestures belong to the low power mode */
			dev_dbg(dev, "event %*ph\n", SEC_TS_EVENT_SIZE, ev);
			more = true;
			break;
		}
	} while (more);

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

/* ts->lock held */
static int sec_ts_start(struct sec_ts *ts)
{
	int ret;

	if (ts->sensing)
		return 0;

	/* Only when user space changed it: the controller keeps its own. */
	if (ts->touch_functions) {
		ret = sec_ts_write(ts, SEC_TS_CMD_SET_TOUCHFUNCTION,
				   &ts->touch_functions, 1);
		ts->glove_restore_failed = ret != 0;
		if (ret)
			dev_err(&ts->client->dev,
				"touch function write failed: %d\n", ret);
	}

	ret = sec_ts_write(ts, SEC_TS_CMD_SENSE_ON, NULL, 0);
	if (ret) {
		dev_err(&ts->client->dev, "sense on failed: %d\n", ret);
		return ret;
	}

	ts->sensing = true;
	enable_irq(ts->client->irq);

	return 0;
}

/* ts->lock held */
static void sec_ts_stop(struct sec_ts *ts)
{
	int ret;

	if (!ts->sensing)
		return;

	disable_irq(ts->client->irq);
	ts->sensing = false;
	sec_ts_release_all(ts);

	/*
	 * Samsung's driver switches the rails off here.  They are always on
	 * for now, so the controller is only told to stop scanning.
	 */
	ret = sec_ts_write(ts, SEC_TS_CMD_SENSE_OFF, NULL, 0);
	if (ret)
		dev_err(&ts->client->dev, "sense off failed: %d\n", ret);
}

static int sec_ts_set_enabled(struct input_dev *input, bool on)
{
	struct sec_ts *ts = input_get_drvdata(input);

	guard(mutex)(&ts->lock);

	ts->enabled = on;
	if (ts->suspended)
		return 0;

	if (!on) {
		sec_ts_stop(ts);
		return 0;
	}

	return sec_ts_start(ts);
}

/*
 * /sys/class/sec/tsp: the part of Samsung's factory command interface that
 * the LineageOS touch HAL uses.  A command is "name[,number...]" written to
 * cmd; cmd_result then reads "<what was written>:<answer>".
 */

/* ts->lock held */
static int sec_ts_set_glove(struct sec_ts *ts, bool enabled)
{
	u8 func = ts->touch_functions | SEC_TS_FUNC_MUTUAL;
	int ret;

	if (enabled)
		func |= SEC_TS_FUNC_GLOVE;
	else
		func &= ~SEC_TS_FUNC_GLOVE;

	/* While it does not scan the function is written at the next start. */
	if (ts->sensing) {
		ret = sec_ts_write(ts, SEC_TS_CMD_SET_TOUCHFUNCTION, &func, 1);
		if (ret)
			return ret;
	}

	ts->glove_restore_failed = false;
	ts->touch_functions = func;
	return 0;
}

static int sec_ts_cmd_glove_mode(struct sec_ts *ts, int argc, const int *argv,
				 char *answer, size_t size)
{
	int ret;

	if (argc != 1 || argv[0] < 0 || argv[0] > 1)
		return -EINVAL;

	ret = sec_ts_set_glove(ts, argv[0]);
	if (!ret)
		strscpy(answer, "OK", size);
	return ret;
}

/* cmd_result describes the last factory command, which may be unrelated. */
static ssize_t glove_mode_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	struct sec_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->lock);

	if (ts->sensing && ts->glove_restore_failed)
		return -EIO;
	return sysfs_emit(buf, "%u\n", !!(ts->touch_functions & SEC_TS_FUNC_GLOVE));
}

static ssize_t glove_mode_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct sec_ts *ts = dev_get_drvdata(dev);
	unsigned int val;
	int ret;

	if (kstrtouint(buf, 10, &val) || val > 1)
		return -EINVAL;

	guard(mutex)(&ts->lock);

	ret = sec_ts_set_glove(ts, val);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_RW(glove_mode);

/* ts->lock held */
static int sec_ts_cmd_get_fw_ver_ic(struct sec_ts *ts, int argc,
				    const int *argv, char *answer, size_t size)
{
	/*
	 * Samsung prints the panel revision from the LCD ID in the first
	 * pair; that is not known here.
	 */
	snprintf(answer, size, "SE00%02X%02X", ts->img_ver[2], ts->img_ver[3]);

	return 0;
}

static const struct sec_ts_cmd {
	const char *name;
	int (*run)(struct sec_ts *ts, int argc, const int *argv, char *answer,
		   size_t size);
} sec_ts_cmds[] = {
	{ "get_fw_ver_ic", sec_ts_cmd_get_fw_ver_ic },
	{ "glove_mode", sec_ts_cmd_glove_mode },
};

static ssize_t cmd_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct sec_ts *ts = dev_get_drvdata(dev);
	const struct sec_ts_cmd *cmd = NULL;
	char line[SEC_TS_CMD_LEN];
	char answer[16] = "NG";
	char *args, *name, *arg;
	int argv[4];
	int argc = 0;
	size_t len;
	size_t used;
	size_t i;
	int ret;

	len = count;
	if (len && buf[len - 1] == '\n')
		len--;
	if (!len || len >= sizeof(line))
		return -EINVAL;

	memcpy(line, buf, len);
	line[len] = '\0';

	guard(mutex)(&ts->lock);

	/* The answer starts with the whole command line. */
	ts->cmd_state = SEC_TS_CMD_RUNNING;
	used = scnprintf(ts->cmd_result, sizeof(ts->cmd_result), "%s:", line);

	args = line;
	name = strsep(&args, ",");

	for (i = 0; i < ARRAY_SIZE(sec_ts_cmds); i++) {
		if (!strcmp(name, sec_ts_cmds[i].name)) {
			cmd = &sec_ts_cmds[i];
			break;
		}
	}

	if (!cmd) {
		scnprintf(ts->cmd_result + used, sizeof(ts->cmd_result) - used,
			  "NA");
		ts->cmd_state = SEC_TS_CMD_NOT_APPLICABLE;
		return count;
	}

	while (argc < (int)ARRAY_SIZE(argv) && (arg = strsep(&args, ","))) {
		if (kstrtoint(arg, 10, &argv[argc]))
			break;
		argc++;
	}

	ret = cmd->run(ts, argc, argv, answer, sizeof(answer));
	if (ret)
		strscpy(answer, "NG", sizeof(answer));

	scnprintf(ts->cmd_result + used, sizeof(ts->cmd_result) - used, "%s",
		  answer);
	ts->cmd_state = ret ? SEC_TS_CMD_FAIL : SEC_TS_CMD_OK;

	return count;
}
static DEVICE_ATTR_WO(cmd);

static ssize_t cmd_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	static const char * const names[] = {
		[SEC_TS_CMD_WAITING] = "WAITING",
		[SEC_TS_CMD_RUNNING] = "RUNNING",
		[SEC_TS_CMD_OK] = "OK",
		[SEC_TS_CMD_FAIL] = "FAIL",
		[SEC_TS_CMD_NOT_APPLICABLE] = "NOT_APPLICABLE",
	};
	struct sec_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->lock);

	return sysfs_emit(buf, "%s\n", names[ts->cmd_state]);
}
static DEVICE_ATTR_RO(cmd_status);

static ssize_t cmd_result_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct sec_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->lock);

	ts->cmd_state = SEC_TS_CMD_WAITING;

	return sysfs_emit(buf, "%s\n", ts->cmd_result);
}
static DEVICE_ATTR_RO(cmd_result);

static ssize_t cmd_list_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	ssize_t len;
	size_t i;

	len = sysfs_emit(buf, "++factory command list++\n");
	for (i = 0; i < ARRAY_SIZE(sec_ts_cmds); i++)
		len += sysfs_emit_at(buf, len, "%s\n", sec_ts_cmds[i].name);

	return len;
}
static DEVICE_ATTR_RO(cmd_list);

static struct attribute *sec_ts_cmd_attrs[] = {
	&dev_attr_cmd.attr,
	&dev_attr_cmd_status.attr,
	&dev_attr_cmd_result.attr,
	&dev_attr_cmd_list.attr,
	&dev_attr_glove_mode.attr,
	NULL
};

static const struct attribute_group sec_ts_cmd_group = {
	.attrs = sec_ts_cmd_attrs,
};

static void sec_ts_sec_remove(void *data)
{
	struct sec_ts *ts = data;

	sysfs_remove_link(&ts->sec_dev->kobj, "input");
	sysfs_remove_group(&ts->sec_dev->kobj, &sec_ts_cmd_group);
	sec_device_destroy(ts->sec_dev);
}

static int sec_ts_sec_add(struct sec_ts *ts)
{
	struct device *dev = &ts->client->dev;
	int ret;

	ts->sec_dev = sec_device_create(ts, "tsp");
	if (IS_ERR(ts->sec_dev))
		return PTR_ERR(ts->sec_dev);

	ret = sysfs_create_group(&ts->sec_dev->kobj, &sec_ts_cmd_group);
	if (ret) {
		sec_device_destroy(ts->sec_dev);
		return ret;
	}

	ret = sysfs_create_link(&ts->sec_dev->kobj, &ts->input->dev.kobj,
				"input");
	if (ret) {
		sysfs_remove_group(&ts->sec_dev->kobj, &sec_ts_cmd_group);
		sec_device_destroy(ts->sec_dev);
		return ret;
	}

	return devm_add_action_or_reset(dev, sec_ts_sec_remove, ts);
}

/* Reads only.  Fails when the controller does not run its firmware. */
static int sec_ts_identify(struct sec_ts *ts)
{
	struct device *dev = &ts->client->dev;
	u8 ev[SEC_TS_EVENT_SIZE];
	u8 status[4];
	u8 boot;
	u8 id[3];
	u8 sub[5];
	int ret;
	int i;

	/*
	 * The rails were on before the kernel started, so the "boot
	 * complete" event Samsung's probe waits for is either the first in
	 * the queue or was read long ago.  Empty the queue either way.
	 */
	for (i = 0; i < SEC_TS_MAX_EVENTS; i++) {
		ret = sec_ts_read(ts, SEC_TS_READ_ONE_EVENT, ev, sizeof(ev));
		if (ret)
			return dev_err_probe(dev, ret,
					     "no answer from the controller\n");
		if (!ev[0])
			break;

		dev_info(dev, "pending event %*ph\n", SEC_TS_EVENT_SIZE, ev);
	}

	ret = sec_ts_read(ts, SEC_TS_READ_BOOT_STATUS, &boot, 1);
	if (ret)
		return dev_err_probe(dev, ret, "boot status read failed\n");

	ret = sec_ts_read(ts, SEC_TS_READ_TS_STATUS, status, sizeof(status));
	if (ret)
		return dev_err_probe(dev, ret, "status read failed\n");

	dev_info(dev, "boot status %#04x, status %*ph\n", boot,
		 (int)sizeof(status), status);

	if (boot != SEC_TS_STATUS_APP_MODE ||
	    status[1] == SEC_TS_SYSTEM_MODE_FLASH)
		return dev_err_probe(dev, -ENODEV,
				     "controller does not run its firmware; this driver does not flash\n");

	ret = sec_ts_read(ts, SEC_TS_READ_DEVICE_ID, id, sizeof(id));
	if (ret)
		return dev_err_probe(dev, ret, "device ID read failed\n");

	ret = sec_ts_read(ts, SEC_TS_READ_IMG_VERSION, ts->img_ver,
			  sizeof(ts->img_ver));
	if (ret)
		return dev_err_probe(dev, ret, "version read failed\n");

	ret = sec_ts_read(ts, SEC_TS_READ_SUB_ID, sub, sizeof(sub));
	if (ret)
		return dev_err_probe(dev, ret, "sub ID read failed\n");

	dev_info(dev, "device ID %*ph, image version %*ph, %u x %u lines\n",
		 (int)sizeof(id), id, (int)sizeof(ts->img_ver), ts->img_ver,
		 sub[3], sub[4]);

	return 0;
}

static int sec_ts_probe(struct i2c_client *client)
{
	static const char * const supplies[] = { "vdd", "avdd" };
	struct device *dev = &client->dev;
	struct sec_ts *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->enabled = true;
	mutex_init(&ts->io_lock);
	mutex_init(&ts->lock);
	i2c_set_clientdata(client, ts);

	/*
	 * Both rails are on from the boot loader and always-on in the device
	 * tree; this takes references and does not switch anything.  The
	 * driver never asks for a voltage.
	 */
	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(supplies),
					     supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	ret = sec_ts_identify(ts);
	if (ret)
		return ret;

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = SEC_TS_INPUT_NAME;
	ts->input->phys = SEC_TS_INPUT_NAME "/input1";
	ts->input->id.bustype = BUS_I2C;
	input_set_drvdata(ts->input, ts);

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, SEC_TS_MAX_COORD,
			     0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, SEC_TS_MAX_COORD,
			     0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, SEC_TS_MAX_FINGERS,
				  INPUT_MT_DIRECT);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	/* The trigger type comes from the device tree (level, low). */
	ret = devm_request_threaded_irq(dev, client->irq, NULL, sec_ts_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"sec_ts", ts);
	if (ret)
		return dev_err_probe(dev, ret, "interrupt\n");

	ret = sec_ts_sec_add(ts);
	if (ret)
		return dev_err_probe(dev, ret, "/sys/class/sec/tsp\n");

	ret = devm_sec_input_enabled_add(dev, ts->input, sec_ts_set_enabled);
	if (ret)
		return ret;

	/* The one register write of probe: sense on, as Samsung's does. */
	scoped_guard(mutex, &ts->lock)
		ret = sec_ts_start(ts);

	return ret;
}

static void sec_ts_shutdown(struct i2c_client *client)
{
	struct sec_ts *ts = i2c_get_clientdata(client);

	if (!ts)
		return;

	guard(mutex)(&ts->lock);

	if (ts->sensing) {
		disable_irq(client->irq);
		ts->sensing = false;
	}
}

static int sec_ts_suspend(struct device *dev)
{
	struct sec_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->lock);

	ts->suspended = true;
	sec_ts_stop(ts);

	return 0;
}

static int sec_ts_resume(struct device *dev)
{
	struct sec_ts *ts = dev_get_drvdata(dev);
	int tries = 3;

	guard(mutex)(&ts->lock);

	/* Android believes it is on: nobody else would try again */
	ts->suspended = false;
	while (ts->enabled && sec_ts_start(ts) && --tries)
		msleep(20);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sec_ts_pm_ops, sec_ts_suspend, sec_ts_resume);

static const struct of_device_id sec_ts_of_match[] = {
	{ .compatible = "samsung,sec-ts" },
	{ }
};
MODULE_DEVICE_TABLE(of, sec_ts_of_match);

static const struct i2c_device_id sec_ts_id[] = {
	{ "sec-ts" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sec_ts_id);

static struct i2c_driver sec_ts_driver = {
	.driver = {
		.name = "sec_ts",
		.of_match_table = sec_ts_of_match,
		.pm = pm_sleep_ptr(&sec_ts_pm_ops),
	},
	.probe = sec_ts_probe,
	.shutdown = sec_ts_shutdown,
	.id_table = sec_ts_id,
};
module_i2c_driver(sec_ts_driver);

MODULE_DESCRIPTION("Samsung sec_ts touchscreen (Galaxy S7 edge)");
MODULE_LICENSE("GPL");
