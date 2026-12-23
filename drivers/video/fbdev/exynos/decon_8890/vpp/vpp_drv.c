/* linux/drivers/video/exynos/decon/vpp/vpp_drv.c
 *
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * Samsung EXYNOS5 SoC series VPP driver
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * 6.18 port (hero2ltekor): the DMA/scaler channels that feed DECON's
 * windows.  DECON calls vpp_win_config()/vpp_stop() directly instead of
 * going through v4l2 sub-device ioctls.  Not ported: BTS/bus min locks,
 * sysmmu prefetch buffer tuning, TUI/content protection, runtime PM (the
 * DISP0 power domain is kept on by the power domain driver).
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/of.h>

#include "vpp.h"
#include "vpp_common.h"

/*
 * Content firewall: the stock driver tells the secure world that a channel
 * carries unprotected content before it first uses it.
 * Values from include/linux/smc.h of the 3.18 tree.
 */
#define MC_FC_SET_CFW_PROT		(0x82002040)
#define MC_FC_DRM_SET_CFW_PROT		(0x10000000)
#define PROT_G0				(3)
#define PROT_G1				(4)
#define PROT_VGR0			(9)
#define PROT_G3				(8)

#define check_align(width, height, align_w, align_h)\
	(IS_ALIGNED(width, align_w) && IS_ALIGNED(height, align_h))
#define is_err_irq(irq) ((irq == VG_IRQ_DEADLOCK_STATUS) ||\
			(irq == VG_IRQ_READ_SLAVE_ERROR))

#define FRAMEDONE_TIMEOUT	msecs_to_jiffies(30)

struct vpp_dev *vpp_for_decon[MAX_VPP_SUBDEV];

static void vpp_dump_registers(struct vpp_dev *vpp)
{
	if (!test_bit(VPP_RUNNING, &vpp->state)) {
		dev_err(DEV, "vpp clocks are disabled\n");
		return;
	}
	dev_info(DEV, "=== VPP%d SFR DUMP ===\n", vpp->id);
	dev_info(DEV, "start count : %d, done count : %d\n",
			vpp->start_count, vpp->done_count);

	print_hex_dump(KERN_INFO, "", DUMP_PREFIX_ADDRESS, 32, 4,
			vpp->regs, 0x90, false);
	print_hex_dump(KERN_INFO, "", DUMP_PREFIX_ADDRESS, 32, 4,
			vpp->regs + 0xA00, 0x8, false);
	print_hex_dump(KERN_INFO, "", DUMP_PREFIX_ADDRESS, 32, 4,
			vpp->regs + 0xA48, 0x10, false);
	print_hex_dump(KERN_INFO, "", DUMP_PREFIX_ADDRESS, 32, 4,
			vpp->regs + 0xB00, 0x100, false);
}

static void vpp_op_timer_handler(struct timer_list *t)
{
	struct vpp_dev *vpp = timer_container_of(vpp, t, op_timer);
	struct decon_device *decon = get_decon_drvdata(0);

	static int dumps;

	if (decon && decon->ignore_vsync) {
		dev_info(DEV, "VPP[%d] irq hasn't been occured but ignore_vsync is true skip", vpp->id);
		return;
	}

	/* stock dumps every time */
	if (dumps++ < 3)
		vpp_dump_registers(vpp);

	dev_info(DEV, "VPP[%d] irq hasn't been occured", vpp->id);
}

int vpp_wait_for_framedone(struct vpp_dev *vpp)
{
	int done_cnt;
	int ret;

	if (test_bit(VPP_POWER_ON, &vpp->state)) {
		done_cnt = vpp->done_count;
		dev_dbg(DEV, "%s (%d, %d)\n", __func__,
				done_cnt, vpp->done_count);
		ret = wait_event_interruptible_timeout(vpp->framedone_wq,
				(done_cnt != vpp->done_count),
				FRAMEDONE_TIMEOUT);
		if (ret == 0) {
			dev_dbg(DEV, "timeout of frame done(st:%d, %d, do:%d)\n",
				vpp->start_count, done_cnt, vpp->done_count);
			return -ETIMEDOUT;
		}
	}
	return 0;
}

static void vpp_separate_fraction_value(struct vpp_dev *vpp,
		int *integer, u32 *fract_val)
{
	struct decon_win_config *config = vpp->config;
	if (is_vpp_rgb32(config) || is_yuv420(config)) {
		/*
		 * [30:15] : fraction val, [14:0] : integer val.
		 */
		*fract_val = (*integer >> 15) << 4;
		if (*fract_val & ~VG_POSITION_F_MASK) {
			dev_warn(DEV, "%d is unsupported value",
					*fract_val);
			*fract_val &= VG_POSITION_F_MASK;
		}

		*integer = (*integer & 0x7fff);
	} else
		dev_err(DEV, "0x%x format did not support fraction\n",
				config->format);
}

static void vpp_set_initial_phase(struct vpp_dev *vpp)
{
	struct decon_win_config *config = vpp->config;
	struct decon_frame *src = &config->src;
	struct vpp_fraction *fr = &vpp->fract_val;

	if (is_fraction(src->x)) {
		vpp_separate_fraction_value(vpp, &src->x, &fr->y_x);
		fr->c_x = is_yuv(config) ? fr->y_x / 2 : fr->y_x;
	}

	if (is_fraction(src->y)) {
		vpp_separate_fraction_value(vpp, &src->y, &fr->y_y);
		fr->c_y = is_yuv(config) ? fr->y_y / 2 : fr->y_y;
	}

	if (is_fraction(src->w)) {
		vpp_separate_fraction_value(vpp, &src->w, &fr->w);
		src->w++;
	}

	if (is_fraction(src->h)) {
		vpp_separate_fraction_value(vpp, &src->h, &fr->h);
		src->h++;
	}
}

static int vpp_check_size(struct vpp_dev *vpp, struct vpp_img_format *vi)
{
	struct decon_win_config *config = vpp->config;
	struct decon_frame *src = &config->src;
	struct decon_frame *dst = &config->dst;
	struct vpp_size_constraints vc;

	vpp_constraints_params(&vc, vi);

	if ((!check_align(src->x, src->y, vc.src_mul_x, vc.src_mul_y)) ||
	   (!check_align(src->f_w, src->f_h, vc.src_mul_w, vc.src_mul_h)) ||
	   (!check_align(src->w, src->h, vc.img_mul_w, vc.img_mul_h)) ||
	   (!check_align(dst->w, dst->h, vc.sca_mul_w, vc.sca_mul_h))) {
		dev_err(DEV, "Alignment error\n");
		goto err;
	}

	if (src->w > vc.src_w_max || src->w < vc.src_w_min ||
		src->h > vc.src_h_max || src->h < vc.src_h_min) {
		dev_err(DEV, "Unsupported source size\n");
		goto err;
	}

	if (dst->w > vc.sca_w_max || dst->w < vc.sca_w_min ||
		dst->h > vc.sca_h_max || dst->h < vc.sca_h_min) {
		dev_err(DEV, "Unsupported dest size\n");
		goto err;
	}

	return 0;
err:
	dev_err(DEV, "offset x : %d, offset y: %d\n", src->x, src->y);
	dev_err(DEV, "src_mul_x : %d, src_mul_y : %d\n", vc.src_mul_x, vc.src_mul_y);
	dev_err(DEV, "src f_w : %d, src f_h: %d\n", src->f_w, src->f_h);
	dev_err(DEV, "src_mul_w : %d, src_mul_h : %d\n", vc.src_mul_w, vc.src_mul_h);
	dev_err(DEV, "src w : %d, src h: %d\n", src->w, src->h);
	dev_err(DEV, "img_mul_w : %d, img_mul_h : %d\n", vc.img_mul_w, vc.img_mul_h);
	dev_err(DEV, "dst w : %d, dst h: %d\n", dst->w, dst->h);
	dev_err(DEV, "sca_mul_w : %d, sca_mul_h : %d\n", vc.sca_mul_w, vc.sca_mul_h);
	dev_err(DEV, "rotation : %d, color_format : %d\n",
				config->vpp_parm.rot, config->format);

	return -EINVAL;
}

static int vpp_check_scale_ratio(struct vpp_dev *vpp)
{
	struct decon_win_config *config = vpp->config;
	struct decon_frame *src = &config->src;
	struct decon_frame *dst = &config->dst;
	u32 sc_up_max_w;
	u32 sc_up_max_h;
	u32 sc_down_min_w;
	u32 sc_down_min_h;

	if (is_rotation(config)) {
		sc_up_max_w = config->dst.h << 1;
		sc_up_max_h = config->dst.w << 1;
		sc_down_min_w = config->src.h >> 3;
		sc_down_min_h = config->src.w >> 3;
	} else {
		sc_up_max_w = config->dst.w << 1;
		sc_up_max_h = config->dst.h << 1;
		sc_down_min_w = config->src.w >> 3;
		sc_down_min_h = config->src.h >> 3;
	}

	if (src->w > sc_up_max_w || src->h > sc_up_max_h) {
		dev_err(DEV, "Unsupported max(2x) scale ratio\n");
		goto err;
	}

	if (dst->w < sc_down_min_w || dst->h < sc_down_min_h) {
		dev_err(DEV, "Unsupported min(1/8x) scale ratio\n");
		goto err;
	}

	return 0;
err:
	dev_err(DEV, "src w : %d, src h: %d\n", src->w, src->h);
	dev_err(DEV, "dst w : %d, dst h: %d\n", dst->w, dst->h);
	return -EINVAL;
}

static int vpp_set_scale_info(struct vpp_dev *vpp, struct vpp_size_param *p)
{
	struct decon_win_config *config = vpp->config;

	if (vpp_check_scale_ratio(vpp))
		return -EINVAL;
	vpp_reg_set_scale_ratio(vpp->id, p, is_rotation(config));

	return 0;
}

static int vpp_check_rotation(struct vpp_dev *vpp)
{
	struct decon_win_config *config = vpp->config;
	enum vpp_rotate rot = config->vpp_parm.rot;
	if (!is_vgr(vpp) && (rot > VPP_ROT_NORMAL)) {
		dev_err(DEV, "vpp-%d can't rotate\n", vpp->id);
		return -EINVAL;
	}

	return 0;
}

static int vpp_smc_cfw_unprotect(struct vpp_dev *vpp)
{
	struct arm_smccc_res res;
	unsigned long prot;

	if (vpp->id == 0 || vpp->id == 2)
		prot = PROT_G0;
	else if (vpp->id == 1 || vpp->id == 3)
		prot = PROT_G1;
	else if (vpp->id == 4 || vpp->id == 6)
		prot = PROT_VGR0;
	else
		prot = PROT_G3;

	arm_smccc_smc(MC_FC_SET_CFW_PROT, MC_FC_DRM_SET_CFW_PROT, prot, 0,
		      0, 0, 0, 0, &res);
	if (res.a0 != 2) {
		/*
		 * The stock driver gives up here (-EBUSY).  Carry on: the
		 * boot loader shows its picture through these channels
		 * without this call having been made by any kernel.
		 */
		dev_warn(DEV, "vpp%d: CFW unprotect smc returned %#lx (stock expects 2)\n",
			 vpp->id, res.a0);
		return -EBUSY;
	}
	return 0;
}

static int vpp_init(struct vpp_dev *vpp)
{
	vpp_smc_cfw_unprotect(vpp);

	vpp_reg_init(vpp->id);
	vpp->h_ratio = vpp->v_ratio = 0;
	vpp->fract_val.y_x = vpp->fract_val.y_y = 0;
	vpp->fract_val.c_x = vpp->fract_val.c_y = 0;

	vpp->start_count = 0;
	vpp->done_count = 0;

	set_bit(VPP_POWER_ON, &vpp->state);

	return 0;
}

static int vpp_deinit(struct vpp_dev *vpp, bool do_sw_reset)
{
	clear_bit(VPP_POWER_ON, &vpp->state);

	vpp_reg_deinit(vpp->id, do_sw_reset);

	return 0;
}

static bool vpp_check_block_mode(struct vpp_dev *vpp)
{
	struct decon_win_config *config = vpp->config;
	u32 b_w = config->block_area.w;
	u32 b_h = config->block_area.h;

	if (config->vpp_parm.rot != VPP_ROT_NORMAL)
		return false;
	if (is_scaling(vpp))
		return false;
	if (!is_rgb(config))
		return false;
	if (b_w < BLK_WIDTH_MIN || b_h < BLK_HEIGHT_MIN)
		return false;

	return true;
}

static int vpp_set_config(struct vpp_dev *vpp)
{
	struct decon_win_config *config = vpp->config;
	struct vpp_size_param p;
	struct vpp_img_format vi;
	int ret = -EINVAL;
	unsigned long flags;

	if (test_bit(VPP_STOPPING, &vpp->state)) {
		dev_warn(DEV, "vpp is ongoing stop(%d)\n", vpp->id);
		return 0;
	}

	if (!test_bit(VPP_RUNNING, &vpp->state)) {
		dev_dbg(DEV, "vpp start(%d)\n", vpp->id);
		spin_lock_irqsave(&vpp->slock, flags);
		vpp_init(vpp);
		/* The state need to be set here to handle err case */
		set_bit(VPP_RUNNING, &vpp->state);
		spin_unlock_irqrestore(&vpp->slock, flags);
		enable_irq(vpp->irq);
	}

	vpp_reg_wait_pingpong_clear(vpp->id);

	vpp_set_initial_phase(vpp);
	vpp_to_scale_params(vpp, &p);
	ret = vpp_set_scale_info(vpp, &p);
	if (ret)
		goto err;
	vpp->h_ratio = p.vpp_h_ratio;
	vpp->v_ratio = p.vpp_v_ratio;

	vpp_select_format(vpp, &vi);
	vpp_reg_set_rgb_type(vpp->id, config->vpp_parm.eq_mode);

	if (config->compression && is_rotation(config)) {
		dev_err(DEV,"Unsupported rotation when using afbc enable");
		return -EINVAL;
	}

	ret = vpp_reg_set_in_format(vpp->id, &vi);
	if (ret)
		goto err;

	ret = vpp_check_size(vpp, &vi);
	if (ret)
		goto err;

	ret = vpp_check_rotation(vpp);
	if (ret)
		goto err;

	vpp_reg_set_in_size(vpp->id, &p);

	config->src.w = p.src_w;
	config->src.h = p.src_h;
	vpp_reg_set_out_size(vpp->id, config->dst.w, config->dst.h);

	vpp_reg_set_rotation(vpp->id, &p);
	/*
	 * Stock: sysmmu prefetch buffer order for the rotating channels and
	 * the chroma address of the single-fd NV12N formats.  Neither is
	 * ported; decon_core does not hand those formats down.
	 */
	vpp_reg_set_in_buf_addr(vpp->id, &p, &vi);
	vpp_reg_set_smart_if_pix_num(vpp->id, config->dst.w, config->dst.h);

	if (vpp_check_block_mode(vpp))
		vpp_reg_set_in_block_size(vpp->id, true, &p);
	else
		vpp_reg_set_in_block_size(vpp->id, false, &p);

	mod_timer(&vpp->op_timer, jiffies + 1 * HZ);

	vpp->start_count++;
	return 0;
err:
	dev_err(DEV, "failed to set config\n");
	return ret;
}

int vpp_win_config(struct vpp_dev *vpp, struct decon_win_config *config)
{
	int ret;

	mutex_lock(&vpp->mlock);
	vpp->config = config;
	ret = vpp_set_config(vpp);
	if (ret)
		dev_err(DEV, "Failed vpp-%d configuration\n", vpp->id);
	mutex_unlock(&vpp->mlock);

	return ret;
}

int vpp_stop(struct vpp_dev *vpp, enum vpp_stop_status state)
{
	unsigned long flags;
	bool need_reset;
	int ret = 0;

	mutex_lock(&vpp->mlock);
	if (!test_bit(VPP_RUNNING, &vpp->state)) {
		dev_warn(DEV, "vpp-%d is already stopped\n", vpp->id);
		goto err;
	}
	set_bit(VPP_STOPPING, &vpp->state);
	if (state != VPP_STOP_ERR) {
		ret = vpp_reg_wait_op_status(vpp->id);
		if (ret < 0) {
			dev_err(DEV, "%s : vpp-%d is working\n",
					__func__, vpp->id);
			goto err;
		}
	}
	need_reset = (state > 0) ? true : false;
	clear_bit(VPP_RUNNING, &vpp->state);
	disable_irq(vpp->irq);
	spin_lock_irqsave(&vpp->slock, flags);
	timer_delete(&vpp->op_timer);
	vpp_deinit(vpp, need_reset);
	spin_unlock_irqrestore(&vpp->slock, flags);
	dev_dbg(DEV, "vpp stop(%d)\n", vpp->id);
err:
	clear_bit(VPP_STOPPING, &vpp->state);
	mutex_unlock(&vpp->mlock);
	return ret;
}

void vpp_dump(struct vpp_dev *vpp)
{
	vpp_dump_registers(vpp);
}

void vpp_wait_idle(struct vpp_dev *vpp)
{
	if (test_bit(VPP_RUNNING, &vpp->state))
		vpp_reg_wait_idle(vpp->id);
}

bool vpp_is_running(struct vpp_dev *vpp)
{
	return test_bit(VPP_RUNNING, &vpp->state);
}

static irqreturn_t vpp_irq_handler(int irq, void *priv)
{
	struct vpp_dev *vpp = priv;
	int vpp_irq = 0;

	spin_lock(&vpp->slock);
	if (test_bit(VPP_POWER_ON, &vpp->state)) {
		vpp_irq = vpp_reg_get_irq_status(vpp->id);
		vpp_reg_set_clear_irq(vpp->id, vpp_irq);

		if (is_err_irq(vpp_irq)) {
			dev_err(DEV, "vpp%d interrupt info(0x%x)\n",vpp->id, vpp_irq);
			if ((vpp_irq == VG_IRQ_DEADLOCK_STATUS) && (vpp->id == 6 || vpp->id == 7))
				vpp->afbc_re = vpp_reg_set_debug_sfr(vpp->id);
			if (!(vpp_irq == VG_IRQ_DEADLOCK_STATUS))
				goto err;
		}
	}

	if (vpp_irq & VG_IRQ_FRAMEDONE) {
		vpp->done_count++;
		wake_up_interruptible_all(&vpp->framedone_wq);
	}

	dev_dbg(DEV, "irq status : 0x%x\n", vpp_irq);
err:
	timer_delete(&vpp->op_timer);
	spin_unlock(&vpp->slock);

	return IRQ_HANDLED;
}
static int vpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vpp_dev *vpp;
	int irq;
	int vpp_irq = 0;
	int ret = 0;

	vpp = devm_kzalloc(dev, sizeof(*vpp), GFP_KERNEL);
	if (!vpp)
		return -ENOMEM;

	vpp->id = of_alias_get_id(dev->of_node, "vpp");
	if (vpp->id < 0 || vpp->id >= MAX_VPP_SUBDEV)
		return dev_err_probe(dev, -EINVAL, "no usable vpp alias\n");
	vpp->pdev = pdev;

	vpp->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(vpp->regs))
		return PTR_ERR(vpp->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/*
	 * The stock driver switches its gate around every use; the gates of
	 * this block are left on here (see the clock note in decon_f.c).
	 * They are enabled further down.
	 */
	vpp->num_clks = devm_clk_bulk_get_all(dev, &vpp->clks);
	if (vpp->num_clks < 0)
		return dev_err_probe(dev, vpp->num_clks, "clocks\n");

	spin_lock_init(&vpp->slock);
	mutex_init(&vpp->mlock);
	init_waitqueue_head(&vpp->framedone_wq);
	timer_setup(&vpp->op_timer, vpp_op_timer_handler, 0);
	platform_set_drvdata(pdev, vpp);

	ret = devm_request_irq(dev, irq, vpp_irq_handler, IRQF_NO_AUTOEN,
			       dev_name(dev), vpp);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to install irq\n");
	vpp->irq = irq;

	/*
	 * Nothing can fail from here on.  Enabled for good, and not through
	 * devm: a failed probe must not gate what the boot loader left on.
	 */
	ret = clk_bulk_prepare_enable(vpp->num_clks, vpp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "clock enable\n");

	/* the register helpers and DECON find the channel through this */
	vpp_for_decon[vpp->id] = vpp;

	/*
	 * Stock clears pending interrupts and fails the probe when the
	 * channel is busy.  A channel that is showing the boot loader's
	 * picture may be busy: note it and go on, nothing is written to a
	 * channel before DECON first configures it.
	 */
	vpp_irq = vpp_reg_get_irq_status(vpp->id);
	if (vpp_read(vpp->id, VG_ENABLE) & VG_ENABLE_OP_STATUS)
		dev_info(dev, "VPP%d is operating (boot loader picture?), irq status %#x\n",
			 vpp->id, vpp_irq);
	else
		vpp_reg_set_clear_irq(vpp->id, vpp_irq);

	dev_info(dev, "VPP%d probed, VG_ENABLE %#x base addr %#x\n", vpp->id,
		 vpp_read(vpp->id, VG_ENABLE), vpp_read(vpp->id, VG_BASE_ADDR_Y(0)));

	return 0;
}

static void vpp_remove(struct platform_device *pdev)
{
	struct vpp_dev *vpp = platform_get_drvdata(pdev);

	timer_delete_sync(&vpp->op_timer);
	vpp_for_decon[vpp->id] = NULL;
}

static const struct of_device_id vpp_device_table[] = {
	{ .compatible = "samsung,exynos8890-vpp" },
	{},
};

static struct platform_driver vpp_driver = {
	.probe		= vpp_probe,
	.remove		= vpp_remove,
	.driver = {
		.name	= "exynos8890-vpp",
		.of_match_table = vpp_device_table,
		.suppress_bind_attrs = true,
	}
};
builtin_platform_driver(vpp_driver);
