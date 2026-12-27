/*
 * Copyright (c) 2014 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * Samsung's decon.h, reduced for the 6.18 port (hero2ltekor): DECON_F with
 * one DSI output only.  Gone: media controller, BTS, pm_qos, LPD, DSU,
 * window update, TUI, content protection, ESD, the event log, DECON_S/T.
 * The structures passed through S3CFB_WIN_CONFIG are unchanged.
 */

#ifndef ___SAMSUNG_DECON_H__
#define ___SAMSUNG_DECON_H__

#include <linux/alarmtimer.h>
#include <linux/fb.h>
#include <linux/kernel.h>
#include <linux/spinlock.h>
#include <linux/interrupt.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/kthread.h>
#include <linux/delay.h>
#include <linux/seq_file.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/io.h>
#include <linux/iosys-map.h>
#include <linux/gpio/consumer.h>

#include "regs-decon.h"
#include "decon_common.h"
#include "./panels/decon_lcd.h"
#include "dsim.h"

extern struct decon_device *decon_f_drvdata;
extern int decon_log_level;
extern bool decon_aod_on;

#define DRIVER_NAME		"decon"
#define MAX_NAME_SIZE		32
#define MAX_BUF_PLANE_CNT	3
#define VSYNC_TIMEOUT_MSEC	200
#define LCD_DEFAULT_BPP		24
#define MAX_DMA_TYPE		10

/*
 * Stock kernel: CONFIG_FB_WINDOW_UPDATE=y.  config[DECON_WIN_UPDATE_IDX] of
 * S3CFB_WIN_CONFIG carries the partial update rectangle; it is accepted and
 * ignored here (always a full frame).
 */
#define DECON_WIN_UPDATE_IDX	(8)

/* MIC compressed size formula selector of decon_reg_8890.c (stock value) */
#define DECON_CR0_SETTING_BY_UM		1
#define DECON_CR0_SETTING_BY_GUIDE	0
#define DECON_CR0_SETTING		DECON_CR0_SETTING_BY_GUIDE

#define UNDERRUN_FILTER_INTERVAL_MS    100
#define UNDERRUN_FILTER_INIT           0
#define UNDERRUN_FILTER_IDLE           1

#ifndef KHZ
#define KHZ (1000)
#endif
#ifndef MHZ
#define MHZ (1000*1000)
#endif

#define decon_err(fmt, ...)							\
	do {									\
		if (decon_log_level >= 3)					\
			pr_err(pr_fmt(fmt), ##__VA_ARGS__);			\
	} while (0)

#define decon_warn(fmt, ...)							\
	do {									\
		if (decon_log_level >= 4)					\
			pr_warn(pr_fmt(fmt), ##__VA_ARGS__);			\
	} while (0)

#define decon_info(fmt, ...)							\
	do {									\
		if (decon_log_level >= 6)					\
			pr_info(pr_fmt(fmt), ##__VA_ARGS__);			\
	} while (0)

#define decon_dbg(fmt, ...)							\
	do {									\
		if (decon_log_level >= 8)					\
			pr_info(pr_fmt(fmt), ##__VA_ARGS__);			\
	} while (0)

/*
 * DECON_STATE_INIT : running as left by the boot loader, nothing shown by us
 * DECON_STATE_ON : decon/dsim clock on & lcd on
 * DECON_STATE_OFF : decon stopped, dsim and lcd off
 * DECON_STATE_DOZE : as ON, with the lcd in its low power mode
 * DECON_STATE_DOZE_SUSPEND : decon and dsim stopped, the lcd shows its memory
 * (the LPD states of the stock driver are not implemented)
 */
enum decon_state {
	DECON_STATE_INIT = 0,
	DECON_STATE_ON,
	DECON_STATE_LPD_ENT_REQ,
	DECON_STATE_LPD_EXIT_REQ,
	DECON_STATE_LPD,
	DECON_STATE_OFF,
	DECON_STATE_DOZE,
	DECON_STATE_DOZE_SUSPEND,
};

struct exynos_decon_platdata {
	enum decon_psr_mode	psr_mode;
	enum decon_trig_mode	trig_mode;
	enum decon_dsi_mode	dsi_mode;
	enum decon_output_type	out_type;
	int	out_idx;	/* dsim index */
	int	max_win;
	int	default_win;
};

struct decon_vsync {
	wait_queue_head_t	wait;
	ktime_t			timestamp;
	unsigned int		te_count;
	bool			active;
	int			irq_refcount;
	struct mutex		irq_lock;
	ktime_t			irq_on;
	struct task_struct	*thread;
};

struct decon_dma_buf_data {
	struct dma_buf			*dma_buf;
	struct dma_buf_attachment	*attachment;
	struct sg_table			*sg_table;
	dma_addr_t			dma_addr;
	struct dma_fence		*fence;
};

struct decon_win_rect {
	int x;
	int y;
	u32 w;
	u32 h;
};

struct decon_resources {
	struct clk *pclk;
	struct clk *eclk;
	struct clk *eclk_leaf;
	struct clk *vclk;
	struct clk *vclk_leaf;
	struct clk *vclk_top;
	struct clk *vclk_mux;
};

struct decon_win {
	struct decon_device		*decon;
	struct fb_info			*fbinfo;
	struct decon_dma_buf_data	dma_buf_data[MAX_BUF_PLANE_CNT];
	int				plane_cnt;
	int	fps;
	int	index;
	int	vpp_id;
	u32	pseudo_palette[16];
};

struct decon_user_window {
	int x;
	int y;
};

struct s3c_fb_user_plane_alpha {
	int		channel;
	unsigned char	red;
	unsigned char	green;
	unsigned char	blue;
};

struct s3c_fb_user_chroma {
	int		enabled;
	unsigned char	red;
	unsigned char	green;
	unsigned char	blue;
};

struct s3c_fb_user_ion_client {
	int	fd[MAX_BUF_PLANE_CNT];
	int	offset;
};

enum decon_pixel_format {
	/* RGB 32bit */
	DECON_PIXEL_FORMAT_ARGB_8888 = 0,
	DECON_PIXEL_FORMAT_ABGR_8888,
	DECON_PIXEL_FORMAT_RGBA_8888,
	DECON_PIXEL_FORMAT_BGRA_8888,
	DECON_PIXEL_FORMAT_XRGB_8888,
	DECON_PIXEL_FORMAT_XBGR_8888,
	DECON_PIXEL_FORMAT_RGBX_8888,
	DECON_PIXEL_FORMAT_BGRX_8888,
	/* RGB 16 bit */
	DECON_PIXEL_FORMAT_RGBA_5551,
	DECON_PIXEL_FORMAT_RGB_565,
	/* YUV422 2P */
	DECON_PIXEL_FORMAT_NV16,
	DECON_PIXEL_FORMAT_NV61,
	/* YUV422 3P */
	DECON_PIXEL_FORMAT_YVU422_3P,
	/* YUV420 2P */
	DECON_PIXEL_FORMAT_NV12,
	DECON_PIXEL_FORMAT_NV21,
	DECON_PIXEL_FORMAT_NV12M,
	DECON_PIXEL_FORMAT_NV21M,
	/* YUV420 3P */
	DECON_PIXEL_FORMAT_YUV420,
	DECON_PIXEL_FORMAT_YVU420,
	DECON_PIXEL_FORMAT_YUV420M,
	DECON_PIXEL_FORMAT_YVU420M,
	/* YUV - support for single plane */
	DECON_PIXEL_FORMAT_NV12N,
	DECON_PIXEL_FORMAT_NV12N_10B,

	DECON_PIXEL_FORMAT_MAX,
};

enum decon_blending {
	DECON_BLENDING_NONE = 0,
	DECON_BLENDING_PREMULT = 1,
	DECON_BLENDING_COVERAGE = 2,
	DECON_BLENDING_MAX = 3,
};

enum vpp_rotate {
	VPP_ROT_NORMAL = 0x0,
	VPP_ROT_XFLIP,
	VPP_ROT_YFLIP,
	VPP_ROT_180,
	VPP_ROT_90,
	VPP_ROT_90_XFLIP,
	VPP_ROT_90_YFLIP,
	VPP_ROT_270,
};

enum vpp_csc_eq {
	BT_601_NARROW = 0x0,
	BT_601_WIDE,
	BT_709_NARROW,
	BT_709_WIDE,
};

enum vpp_stop_status {
	VPP_STOP_NORMAL = 0x0,
	VPP_STOP_LPD,
	VPP_STOP_ERR,
};

struct vpp_params {
	dma_addr_t addr[MAX_BUF_PLANE_CNT];
	enum vpp_rotate rot;
	enum vpp_csc_eq eq_mode;
};

struct decon_frame {
	int x;
	int y;
	u32 w;
	u32 h;
	u32 f_w;
	u32 f_h;
};

/*
 * User ABI (S3CFB_WIN_CONFIG).  Layout as built by the stock kernel
 * (CONFIG_FB_DSU=y, CONFIG_FB_WINDOW_UPDATE=y): do not change.
 */
struct decon_win_config {
	enum {
		DECON_WIN_STATE_DISABLED = 0,
		DECON_WIN_STATE_COLOR,
		DECON_WIN_STATE_BUFFER,
		DECON_WIN_STATE_UPDATE,
	} state;

	/* Reusability:This struct is used for IDMA and ODMA */
	union {
		__u32 color;
		struct {
			int				fd_idma[3];
			int				fence_fd;
			int				plane_alpha;
			enum decon_blending		blending;
			enum decon_idma_type		idma_type;
			enum decon_pixel_format		format;
			struct vpp_params		vpp_parm;
			/* no read area of IDMA */
			struct decon_win_rect		block_area;
			struct decon_win_rect		transparent_area;
			struct decon_win_rect		opaque_area;
			/* source framebuffer coordinates */
			struct decon_frame		src;
		};
		/* CONFIG_FB_DSU of the stock kernel */
		struct {
			int left;
			int top;
			int right;
			int bottom;
			int enableDSU;
		};
	};

	/* destination OSD coordinates */
	struct decon_frame dst;
	bool protection;
	bool compression;
};

struct decon_reg_data {
	struct list_head		list;
	struct decon_window_regs	win_regs[MAX_DECON_WIN];
	struct decon_dma_buf_data	dma_buf_data[MAX_DECON_WIN + 1][MAX_BUF_PLANE_CNT];
	unsigned int			num_of_window;
	struct decon_win_config		vpp_config[MAX_DECON_WIN + 1];
	struct dma_fence		*release_fence;
};

struct decon_win_config_data {
	int	fence;
	int	fd_odma;
	struct decon_win_config config[MAX_DECON_WIN + 1];
};

union decon_ioctl_data {
	struct decon_user_window user_window;
	struct s3c_fb_user_plane_alpha user_alpha;
	struct s3c_fb_user_chroma user_chroma;
	struct decon_win_config_data win_data;
	u32 vsync;
};

struct decon_underrun_stat {
	int	chmap;
	int	total_underrun_cnt;
	unsigned long used_windows;
};

/*
 * Always-on display, see decon_aod.c.  Under output_lock, except that the
 * frame thread writes "last", "sent", "failed" and "errors": whoever holds
 * output_lock flushes the thread before looking at them.
 */
struct decon_aod {
	struct alarm		alarm;
	struct work_struct	off_work;
	struct delayed_work	test_work;

	/* what the composer showed last; the windows still hold its buffers */
	struct decon_reg_data	*last;
	/* the frame is in the panel's memory */
	bool			sent;
	/* DSI error: screen off, no new try before a normal picture */
	bool			failed;

	bool			test;
	unsigned int		test_te;
	ktime_t			test_time;

	unsigned int		errors;
	unsigned int		frames;
	unsigned int		link_ups;
	unsigned int		link_downs;
	ktime_t			frame_begin;
	s64			frame_max_us;
};

struct vpp_dev;

struct decon_device {
	u32				default_idma;
	void __iomem			*regs;
	void __iomem			*ss_regs;
	struct device			*dev;
	struct exynos_decon_platdata	*pdata;
	struct decon_win		*windows[MAX_DECON_WIN];
	struct decon_resources		res;
	struct dsim_device		*dsim;
	struct vpp_dev			*vpp[MAX_VPP_SUBDEV];

	struct mutex			update_regs_list_lock;
	struct list_head		update_regs_list;
	struct task_struct		*update_regs_thread;
	struct kthread_worker		update_regs_worker;
	struct kthread_work		update_regs_work;

	/* release fences: see decon_create_release_fence() */
	u64				fence_context;
	spinlock_t			fence_lock;
	struct list_head		fence_list;
	unsigned int			timeline_value;
	unsigned int			timeline_max;

	struct mutex			output_lock;
	spinlock_t			slock;
	struct decon_vsync		vsync_info;
	enum decon_state		state;
	struct decon_aod		aod;

	int				id;
	union decon_ioctl_data		ioctl_data;

	bool				vpp_used[MAX_VPP_SUBDEV];
	bool				vpp_err_stat[MAX_VPP_SUBDEV];
	u32				vpp_usage_bitmask;

	struct decon_lcd		*lcd_info;
	struct decon_underrun_stat	underrun_stat;

	unsigned int			irq;
	struct gpio_desc		*te_gpio;
	struct dentry			*debug_root;
	struct pinctrl			*pinctrl;
	struct pinctrl_state		*decon_te_on;
	struct pinctrl_state		*decon_te_off;

	int				frame_done_cnt_cur;
	int				frame_start_cnt_cur;
	wait_queue_head_t		wait_frmdone;
	wait_queue_head_t		wait_vstatus;
	struct work_struct		fifo_irq_work;
	struct workqueue_struct		*fifo_irq_wq;
	int				fifo_irq_status;

	bool				ignore_vsync;
	/* send DISPLAY_ON once the next frame is out (after an unblank) */
	bool				req_display_on;
	/* taken over from the boot loader without a reset */
	bool				handover;
	/*
	 * No S3CFB_WIN_CONFIG user yet (frame buffer console, plain fbdev
	 * clients): leave the TE trigger unmasked so that every TE pulse
	 * sends a frame and writes to the fb0 memory become visible.
	 */
	bool				fb_refresh;

	/* fb0 memory */
	struct dma_buf			*fb_dmabuf;
	struct iosys_map		fb_map;
	struct decon_dma_buf_data	fb_dma;
	bool				fb_shown;
	atomic_t			user_opens;

	/*
	 * The channels read through the sysmmus and buffer addresses are
	 * I/O virtual ones; decided once in probe (decon_iommu_check()).
	 * If false: physical addresses, contiguous buffers only.
	 */
	bool				iommu_on;
	/* translation was switched on by this driver (runtime PM held) */
	bool				iommu_started;
	unsigned long			iommu_faults;


	/* /sys/devices/13960000.decon_f, where the hardware composer looks */
	struct device			*sysfs_dev;
};

static inline struct decon_device *get_decon_drvdata(u32 id)
{
	return decon_f_drvdata;
}

/* register access subroutines */
static inline u32 decon_read(u32 id, u32 reg_id)
{
	struct decon_device *decon = get_decon_drvdata(id);
	return readl(decon->regs + reg_id);
}

static inline u32 decon_read_mask(u32 id, u32 reg_id, u32 mask)
{
	u32 val = decon_read(id, reg_id);
	val &= (mask);
	return val;
}

static inline void decon_write(u32 id, u32 reg_id, u32 val)
{
	struct decon_device *decon = get_decon_drvdata(id);
	writel(val, decon->regs + reg_id);
}

static inline void decon_write_mask(u32 id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = decon_read(id, reg_id);

	val = (val & mask) | (old & ~mask);
	decon_write(id, reg_id, val);
}

static inline u32 dsc_read(u32 dsc_id, u32 reg_id)
{
	struct decon_device *decon = get_decon_drvdata(0);
	u32 dsc_offset = dsc_id ? DSC1_OFFSET : DSC0_OFFSET;

	return readl(decon->regs + dsc_offset + reg_id);
}

static inline void dsc_write(u32 dsc_id, u32 reg_id, u32 val)
{
	struct decon_device *decon = get_decon_drvdata(0);
	u32 dsc_offset = dsc_id ? DSC1_OFFSET : DSC0_OFFSET;

	writel(val, decon->regs + dsc_offset + reg_id);
}

static inline void dsc_write_mask(u32 dsc_id, u32 reg_id, u32 val, u32 mask)
{
	u32 old = dsc_read(dsc_id, reg_id);

	val = (val & mask) | (old & ~mask);
	dsc_write(dsc_id, reg_id, val);
}

/* common function API */
bool decon_validate_x_alignment(struct decon_device *decon, int x, u32 w,
		u32 bits_per_pixel);
int decon_f_register_irq(struct platform_device *pdev, struct decon_device *decon);
irqreturn_t decon_f_irq_handler(int irq, void *dev_data);
int decon_f_get_clocks(struct decon_device *decon);
int decon_f_enable_clocks(struct decon_device *decon);
void decon_f_set_clocks(struct decon_device *decon);
int decon_enable(struct decon_device *decon);
int decon_disable(struct decon_device *decon);
int __decon_enable(struct decon_device *decon);
int __decon_disable(struct decon_device *decon);
int decon_stop(struct decon_device *decon, enum decon_state state);
int decon_panel_display_on(struct decon_device *decon);
void decon_activate_vsync(struct decon_device *decon);
void decon_deactivate_vsync(struct decon_device *decon);
int decon_wait_for_vsync(struct decon_device *decon, u32 timeout);
void decon_dump(struct decon_device *decon);
int decon_show_fb(struct decon_device *decon, struct fb_info *info);

static inline bool decon_is_on(struct decon_device *decon)
{
	return decon->state == DECON_STATE_ON || decon->state == DECON_STATE_DOZE;
}

static inline bool decon_in_aod(struct decon_device *decon)
{
	return decon->state == DECON_STATE_DOZE ||
	       decon->state == DECON_STATE_DOZE_SUSPEND;
}

/* always-on display */
void decon_aod_init(struct decon_device *decon);
void decon_aod_register(struct decon_device *decon);
void decon_aod_power_mode(struct decon_device *decon, u32 mode);
void decon_aod_leave(struct decon_device *decon);
void decon_aod_fail(struct decon_device *decon, int err);
bool decon_aod_frame_begin(struct decon_device *decon);
void decon_aod_frame_end(struct decon_device *decon);
int decon_aod_pm_suspend(struct device *dev);

/* internal only function API */
int decon_config_eint_for_te(struct platform_device *pdev, struct decon_device *decon);
int decon_f_create_vsync_thread(struct decon_device *decon);
int decon_f_create_psr_thread(struct decon_device *decon);
void decon_f_destroy_vsync_thread(struct decon_device *decon);
void decon_f_destroy_psr_thread(struct decon_device *decon);
int decon_check_var(struct fb_var_screeninfo *var, struct fb_info *info);
int decon_set_par(struct fb_info *info);
int decon_pan_display(struct fb_var_screeninfo *var, struct fb_info *info);
int decon_setcolreg(unsigned regno,
			    unsigned red, unsigned green, unsigned blue,
			    unsigned transp, struct fb_info *info);
int decon_mmap(struct fb_info *info, struct vm_area_struct *vma);

u32 wincon(u32 transp_len, u32 a0, u32 a1, int plane_alpha, enum decon_blending blending);

#define is_rotation(config) (config->vpp_parm.rot >= VPP_ROT_90)

static inline u32 win_start_pos(int x, int y)
{
	return (WIN_STRPTR_Y_F(y) | WIN_STRPTR_X_F(x));
}

static inline u32 win_end_pos(int x, int y,  u32 xres, u32 yres)
{
	return (WIN_ENDPTR_Y_F(y + yres - 1) | WIN_ENDPTR_X_F(x + xres - 1));
}

/* IOCTL commands */
#define S3CFB_WIN_POSITION		_IOW('F', 203, \
						struct decon_user_window)
#define S3CFB_WIN_SET_PLANE_ALPHA	_IOW('F', 204, \
						struct s3c_fb_user_plane_alpha)
#define S3CFB_WIN_SET_CHROMA		_IOW('F', 205, \
						struct s3c_fb_user_chroma)
#define S3CFB_SET_VSYNC_INT		_IOW('F', 206, __u32)

#define S3CFB_GET_ION_USER_HANDLE	_IOWR('F', 208, \
						struct s3c_fb_user_ion_client)
#define S3CFB_WIN_CONFIG		_IOW('F', 209, \
						struct decon_win_config_data)
#define S3CFB_WIN_PSR_EXIT		_IOW('F', 210, int)

/* CONFIG_LCD_DOZE_MODE of the stock kernel */
#define S3CFB_POWER_MODE		_IOW('F', 223, __u32)
enum disp_pwr_mode {
	DECON_POWER_MODE_OFF = 0,
	DECON_POWER_MODE_DOZE,
	DECON_POWER_MODE_NORMAL,
	DECON_POWER_MODE_DOZE_SUSPEND,
};

#endif /* ___SAMSUNG_DECON_H__ */
