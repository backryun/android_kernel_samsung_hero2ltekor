// SPDX-License-Identifier: GPL-2.0-only
/* Galaxy S7 edge mDNIe UI profiles, based on Samsung's mdnie_lite.c. */

#include <linux/lcd.h>

#include "../dsim.h"
#include "mdnie.h"
#include "mdnie-hero2.h"

/* Preserve the fixed-point rounding of the four Samsung colour boundaries. */
static unsigned int white_index(u16 x, u16 y)
{
	s64 a = (s64)x << 10;
	s64 b = (s64)y << 10;
	s64 f1 = (b - a * 43 / 40 + (45 << 10)) >> 10;
	s64 f2 = (b - a * 310 / 297 - (3 << 10)) >> 10;
	s64 f3 = (b + a * 367 / 84 - (16305 << 10)) >> 10;
	s64 f4 = (b + a * 333 / 107 - (12396 << 10)) >> 10;
	unsigned int row = f1 > 0 ? 0 : (f2 < 0 ? 2 : 1);
	unsigned int col = f3 > 0 ? 2 : (f4 < 0 ? 0 : 1);

	return 3 * row + col;
}

/* The F0 key is shared with the brightness commands under panel->lock. */
static int mdnie_apply(struct dsim_device *dsim, unsigned int mode, bool wake)
{
	static const u8 unlock[] = { 0xf0, 0x5a, 0x5a };
	static const u8 lock[] = { 0xf0, 0xa5, 0xa5 };
	struct panel_private *panel = &dsim->priv;
	const struct mdnie_profile *p = &profiles[mode];
	u16 x = panel->coordinate[0], y = panel->coordinate[1];
	u8 ascr[sizeof(p->ascr)], control[sizeof(p->control)];
	int ret, close, drain;

	lockdep_assert_held(&panel->lock);
	memcpy(ascr, p->ascr, sizeof(ascr));
	if (x || y) {
		const u8 *white = p->white[white_index(x, y)];

		ascr[50] = white[0];
		ascr[52] = white[1];
		ascr[54] = white[2];
	}
	memcpy(control, p->control, sizeof(control));
	if (wake)
		control[17] = 0; /* No transition from the panel reset state. */

	ret = dsim_write_hl_data(dsim, unlock, sizeof(unlock));
	if (!ret)
		ret = dsim_write_hl_data(dsim, ascr, sizeof(ascr));
	if (!ret)
		ret = dsim_write_hl_data(dsim, p->enhance, sizeof(p->enhance));
	if (!ret)
		ret = dsim_write_hl_data(dsim, control, sizeof(control));
	close = dsim_write_hl_data(dsim, lock, sizeof(lock));
	drain = dsim_wait_for_cmd_done(dsim);

	return ret ?: close ?: drain;
}

void mdnie_display_on(struct dsim_device *dsim)
{
	struct panel_private *panel = &dsim->priv;
	int ret;

	if (!panel->mdnie_support)
		return;

	mutex_lock(&panel->lock);
	panel->mdnie_active = true;
	ret = mdnie_apply(dsim, panel->mdnie_mode, true);
	mutex_unlock(&panel->lock);
	if (ret)
		dev_warn(dsim->dev, "Failed to restore mDNIe mode: %d\n", ret);
}

void mdnie_suspend(struct dsim_device *dsim)
{
	struct panel_private *panel = &dsim->priv;

	mutex_lock(&panel->lock);
	panel->mdnie_active = false;
	mutex_unlock(&panel->lock);
}

static ssize_t mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dsim_device *dsim = dev_get_drvdata(dev);
	struct panel_private *panel = &dsim->priv;
	unsigned int mode;

	mutex_lock(&panel->lock);
	mode = panel->mdnie_mode;
	mutex_unlock(&panel->lock);
	return sysfs_emit(buf, "%u\n", mode);
}

static ssize_t mode_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct dsim_device *dsim = dev_get_drvdata(dev);
	struct panel_private *panel = &dsim->priv;
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret || mode >= ARRAY_SIZE(profiles))
		return -EINVAL;

	mutex_lock(&panel->lock);
	if (panel->mdnie_active)
		ret = mdnie_apply(dsim, mode, false);
	if (!ret)
		panel->mdnie_mode = mode;
	mutex_unlock(&panel->lock);

	if (ret)
		return ret < 0 ? ret : -EIO;
	return count;
}
static DEVICE_ATTR_RW(mode);

static ssize_t mode_max_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%zu\n", ARRAY_SIZE(profiles));
}
static DEVICE_ATTR_RO(mode_max);

static struct attribute *mdnie_attrs[] = {
	&dev_attr_mode.attr,
	&dev_attr_mode_max.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mdnie);

static const struct class mdnie_class = {
	.name = "mdnie",
};

static void mdnie_unregister(void *data)
{
	device_unregister(data);
	class_unregister(&mdnie_class);
}

void mdnie_register(struct dsim_device *dsim)
{
	struct panel_private *panel = &dsim->priv;
	struct device *dev;
	int ret;

	if (!panel->mdnie_support || panel->lcdConnected == PANEL_DISCONNECTED)
		return;

	panel->mdnie_mode = MDNIE_AUTO;
	ret = class_register(&mdnie_class);
	if (ret)
		goto fail;
	dev = device_create_with_groups(&mdnie_class, &dsim->lcd->dev, 0,
					dsim, mdnie_groups, "mdnie");
	if (IS_ERR(dev)) {
		ret = PTR_ERR(dev);
		class_unregister(&mdnie_class);
		goto fail;
	}
	ret = devm_add_action_or_reset(dsim->dev, mdnie_unregister, dev);
	if (ret)
		goto fail;

	if (dsim->handover)
		mdnie_display_on(dsim);
	return;

fail:
	panel->mdnie_support = 0;
	dev_warn(dsim->dev, "Failed to register mDNIe: %d\n", ret);
}
