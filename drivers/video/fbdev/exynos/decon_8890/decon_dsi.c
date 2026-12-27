/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Core file for Samsung EXYNOS DECON driver
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * 6.18 port (hero2ltekor): the frame buffer operations of the default
 * window, the TE interrupt and the vsync sysfs interface.  The LPD
 * (hibernation) half of the stock file is not ported.
*/

#include <linux/of.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>

#include "decon.h"
#include "dsim.h"
#include "decon_helper.h"

static u32 fb_visual(u32 bits_per_pixel, unsigned short palette_sz)
{
	switch (bits_per_pixel) {
	case 32:
	case 24:
	case 16:
	case 12:
		return FB_VISUAL_TRUECOLOR;
	case 8:
		if (palette_sz >= 256)
			return FB_VISUAL_PSEUDOCOLOR;
		else
			return FB_VISUAL_TRUECOLOR;
	case 1:
		return FB_VISUAL_MONO01;
	default:
		return FB_VISUAL_PSEUDOCOLOR;
	}
}

static inline u32 fb_linelength(u32 xres_virtual, u32 bits_per_pixel)
{
	return (xres_virtual * bits_per_pixel) / 8;
}

static u16 fb_panstep(u32 res, u32 res_virtual)
{
	return res_virtual > res ? 1 : 0;
}

/*
 * The frame buffer has one mode: the panel's resolution, 32 bits per
 * pixel, two pages high.  set_par only refreshes the fixed information;
 * the window itself is programmed by decon_show_fb() (pan, unblank).
 */
int decon_set_par(struct fb_info *info)
{
	struct fb_var_screeninfo *var = &info->var;

	info->fix.visual = fb_visual(var->bits_per_pixel, 0);
	info->fix.line_length = fb_linelength(var->xres_virtual,
			var->bits_per_pixel);
	info->fix.xpanstep = fb_panstep(var->xres, var->xres_virtual);
	info->fix.ypanstep = fb_panstep(var->yres, var->yres_virtual);

	return 0;
}

/*
 * Stock accepts 8...32 bpp and always describes 32 bpp as B,G,R in memory
 * (red at bit 16) while its pan_display programs the channel for R,G,B
 * (red at bit 0).  Here only what the hardware is really told is offered:
 * 32 bpp with red at bit 0 (the layout of the boot loader's picture and of
 * Android's RGBA_8888; default) or red at bit 16 (BGRA_8888), chosen by the
 * caller through red.offset.
 */
int decon_check_var(struct fb_var_screeninfo *var, struct fb_info *info)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;
	struct decon_lcd *lcd = decon->lcd_info;
	bool bgr = var->red.offset == 16;

	if (var->bits_per_pixel != 32 && var->bits_per_pixel != 24)
		return -EINVAL;
	if (var->xres != lcd->xres || var->yres != lcd->yres)
		return -EINVAL;

	var->bits_per_pixel = 32;
	var->xres_virtual = lcd->xres;
	var->yres_virtual = lcd->yres * 2;
	if (var->xoffset || var->yoffset > lcd->yres)
		return -EINVAL;

	var->red.length = var->green.length = var->blue.length = 8;
	var->red.offset = bgr ? 16 : 0;
	var->green.offset = 8;
	var->blue.offset = bgr ? 0 : 16;
	var->transp.offset = 24;
	var->transp.length = 8;
	var->red.msb_right = var->green.msb_right = 0;
	var->blue.msb_right = var->transp.msb_right = 0;

	win->fps = lcd->fps;

	return 0;
}

static inline unsigned int chan_to_field(unsigned int chan,
					 struct fb_bitfield *bf)
{
	chan &= 0xffff;
	chan >>= 16 - bf->length;
	return chan << bf->offset;
}

int decon_setcolreg(unsigned regno,
			    unsigned red, unsigned green, unsigned blue,
			    unsigned transp, struct fb_info *info)
{
	unsigned int val;

	switch (info->fix.visual) {
	case FB_VISUAL_TRUECOLOR:
		/* true-colour, use pseudo-palette */
		if (regno < 16) {
			u32 *pal = info->pseudo_palette;

			val  = chan_to_field(red,   &info->var.red);
			val |= chan_to_field(green, &info->var.green);
			val |= chan_to_field(blue,  &info->var.blue);

			pal[regno] = val;
		}
		break;
	default:
		return 1;	/* unknown type */
	}

	return 0;
}

int decon_pan_display(struct fb_var_screeninfo *var, struct fb_info *info)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;
	int ret = 0;

	if (var->xoffset || var->yoffset + info->var.yres > info->var.yres_virtual)
		return -EINVAL;

	/* the console's oops path comes here in atomic context */
	if (oops_in_progress)
		return -EBUSY;

	mutex_lock(&decon->output_lock);
	info->var.yoffset = var->yoffset;
	/*
	 * Not while the composer owns the screen (the frame buffer console
	 * pans, too), and not while the display is off: the next unblank
	 * shows fb0 at the offset recorded above.
	 */
	if (decon_is_on(decon) && decon->fb_refresh)
		ret = decon_show_fb(decon, info);
	else
		decon_dbg("%s: decon%d state(%d), not shown\n",
				__func__, decon->id, decon->state);
	mutex_unlock(&decon->output_lock);

	return ret;
}

int decon_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	struct decon_win *win = info->par;
	struct decon_device *decon = win->decon;

	if (!decon->fb_dmabuf)
		return -ENODEV;

	return dma_buf_mmap(decon->fb_dmabuf, vma, vma->vm_pgoff);
}

/*
 * TE (tearing effect) interrupt: the panel's vsync in command mode.  The
 * same signal triggers DECON's frame transfer in hardware (pin gpb0-1,
 * "decon_te_on"); this GPIO interrupt only gives the time stamp.
 */
static irqreturn_t decon_fb_isr_for_eint(int irq, void *dev_id)
{
	struct decon_device *decon = dev_id;
	struct decon_mode_info psr;
	ktime_t timestamp = ktime_get();

	/* an edge from the time the interrupt was off, delivered now */
	if (ktime_us_delta(timestamp, READ_ONCE(decon->vsync_info.irq_on)) < 100)
		return IRQ_HANDLED;

	spin_lock(&decon->slock);

	if (decon->pdata->trig_mode == DECON_SW_TRIG) {
		decon_to_psr_info(decon, &psr);
		decon_reg_set_trigger(decon->id, &psr, DECON_TRIG_ENABLE);
	}

	decon->vsync_info.timestamp = timestamp;
	decon->vsync_info.te_count++;
	wake_up_interruptible_all(&decon->vsync_info.wait);

	spin_unlock(&decon->slock);

	return IRQ_HANDLED;
}

int decon_config_eint_for_te(struct platform_device *pdev, struct decon_device *decon)
{
	struct device *dev = decon->dev;
	int ret;

	decon->te_gpio = devm_gpiod_get(dev, "te", GPIOD_IN);
	if (IS_ERR(decon->te_gpio))
		return dev_err_probe(dev, PTR_ERR(decon->te_gpio), "te gpio\n");

	ret = gpiod_to_irq(decon->te_gpio);
	if (ret < 0)
		return dev_err_probe(dev, ret, "te irq\n");
	decon->irq = ret;

	/* mask at once: the core shall not replay an edge at enable_irq() */
	irq_set_status_flags(decon->irq, IRQ_DISABLE_UNLAZY);
	ret = devm_request_irq(dev, decon->irq, decon_fb_isr_for_eint,
			       IRQF_TRIGGER_RISING | IRQF_NO_AUTOEN,
			       "decon-te", decon);
	if (ret)
		return ret;

	/* the software trigger needs every edge, a time stamp only its users */
	if (decon->pdata->trig_mode == DECON_SW_TRIG)
		decon_activate_vsync(decon);

	return 0;
}

static ssize_t vsync_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct decon_device *decon = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%llu\n",
			ktime_to_ns(decon->vsync_info.timestamp));
}
static DEVICE_ATTR_RO(vsync);

static ssize_t psr_info_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct decon_device *decon = dev_get_drvdata(dev);
	struct decon_lcd *lcd_info = decon->lcd_info;
	int dsc_y_slice_size = 0;
	int psr_info = 0;

	if (lcd_info->dsc_enabled) {
		if (lcd_info->dsc_slice_num == 2)
			dsc_y_slice_size = 64; /* in multi-resolution HD case, it is bigger than 32 */
		else if (lcd_info->dsc_slice_num == 4)
			dsc_y_slice_size = 64;
	}

	psr_info = decon->pdata->psr_mode | (lcd_info->dsc_enabled << 2);

	return sysfs_emit(buf, "%d\n%d\n%d\n", psr_info,
			lcd_info->dsc_slice_num, dsc_y_slice_size);
}
static DEVICE_ATTR_RO(psr_info);

/*
 * The hardware composer (libhwc1 of the Exynos 8890) opens
 * /sys/devices/13960000.decon_f/vsync and .../psr_info by these exact
 * names: on 3.18 platform devices made from top level device tree nodes
 * have no parent.  Now the platform device is
 * /sys/devices/platform/soc@0/13960000.decon_f.  A device without parent,
 * bus and class lands where the composer looks; it carries the two files.
 */
static void decon_sysfs_dev_release(struct device *dev)
{
	kfree(dev);
}

static int decon_create_sysfs_dev(struct decon_device *decon)
{
	struct device *sdev;
	int ret;

	if (decon->sysfs_dev)
		return 0;

	sdev = kzalloc(sizeof(*sdev), GFP_KERNEL);
	if (!sdev)
		return -ENOMEM;

	device_initialize(sdev);
	sdev->release = decon_sysfs_dev_release;
	dev_set_drvdata(sdev, decon);
	ret = dev_set_name(sdev, "%s", dev_name(decon->dev));
	if (!ret)
		ret = device_add(sdev);
	if (ret) {
		put_device(sdev);
		return ret;
	}
	decon->sysfs_dev = sdev;

	return 0;
}

static int decon_wait_for_vsync_thread(void *data)
{
	struct decon_device *decon = data;

	while (!kthread_should_stop()) {
		ktime_t timestamp = decon->vsync_info.timestamp;
		int ret = wait_event_interruptible(decon->vsync_info.wait,
			kthread_should_stop() ||
			(timestamp != decon->vsync_info.timestamp &&
			 decon->vsync_info.active));

		if (!ret && !kthread_should_stop())
			sysfs_notify(&decon->sysfs_dev->kobj, NULL, "vsync");
	}

	return 0;
}

int decon_f_create_vsync_thread(struct decon_device *decon)
{
	int ret = 0;

	ret = decon_create_sysfs_dev(decon);
	if (ret)
		return ret;

	ret = device_create_file(decon->sysfs_dev, &dev_attr_vsync);
	if (ret) {
		decon_err("failed to create vsync file\n");
		device_unregister(decon->sysfs_dev);
		decon->sysfs_dev = NULL;
		return ret;
	}

	decon->vsync_info.thread = kthread_run(decon_wait_for_vsync_thread,
			decon, "s3c-fb-vsync");
	if (IS_ERR(decon->vsync_info.thread)) {
		decon_err("failed to run vsync thread\n");
		ret = PTR_ERR(decon->vsync_info.thread);
		decon->vsync_info.thread = NULL;
		device_remove_file(decon->sysfs_dev, &dev_attr_vsync);
		device_unregister(decon->sysfs_dev);
		decon->sysfs_dev = NULL;
	}

	return ret;
}

int decon_f_create_psr_thread(struct decon_device *decon)
{
	int ret = 0;

	ret = device_create_file(decon->sysfs_dev, &dev_attr_psr_info);
	if (ret)
		decon_err("failed to create psr info file\n");

	return ret;
}

void decon_f_destroy_vsync_thread(struct decon_device *decon)
{
	if (decon->vsync_info.thread)
		kthread_stop(decon->vsync_info.thread);
	decon->vsync_info.thread = NULL;
	if (decon->sysfs_dev) {
		device_remove_file(decon->sysfs_dev, &dev_attr_vsync);
		device_unregister(decon->sysfs_dev);
		decon->sysfs_dev = NULL;
	}
}

void decon_f_destroy_psr_thread(struct decon_device *decon)
{
	if (decon->sysfs_dev)
		device_remove_file(decon->sysfs_dev, &dev_attr_psr_info);
}
