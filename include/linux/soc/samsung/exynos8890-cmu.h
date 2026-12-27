/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 8890: what the clock driver and the power domain driver share about
 * the camera blocks and MSCL (drivers/clk/samsung/clk-exynos8890.c,
 * drivers/pmdomain/samsung/exynos-pm-domains.c), and the lock over the
 * registers of CMU_TOP for exynos8890-busfreq.c.
 */
#ifndef __LINUX_SOC_EXYNOS8890_CMU_H
#define __LINUX_SOC_EXYNOS8890_CMU_H

#include <linux/errno.h>
#include <linux/spinlock_types.h>
#include <linux/types.h>

/* The camera blocks: each a power domain with two clock controllers */
enum {
	EXYNOS8890_BLK_CAM0,
	EXYNOS8890_BLK_CAM1,
	EXYNOS8890_BLK_ISP0,
	EXYNOS8890_BLK_ISP1,
	EXYNOS8890_NR_CAM_BLK,
};

/* The clock part of a switch of a camera power domain */
#ifdef CONFIG_EXYNOS_ARM64_COMMON_CLK
int exynos8890_cmu_cam_domain_switch(unsigned int blk, bool power_on,
				     unsigned int powered);
/* 0 if the clock controller of MSCL is ready for the domain to go off */
int exynos8890_cmu_mscl_off_ready(void);
/* Interrupts off.  NULL until CMU_TOP is registered */
spinlock_t *exynos8890_cmu_top_lock(void);
#else
static inline int exynos8890_cmu_cam_domain_switch(unsigned int blk,
						   bool power_on,
						   unsigned int powered)
{
	return -ENODEV;
}

static inline int exynos8890_cmu_mscl_off_ready(void)
{
	return -ENODEV;
}

static inline spinlock_t *exynos8890_cmu_top_lock(void)
{
	return NULL;
}
#endif

#endif /* __LINUX_SOC_EXYNOS8890_CMU_H */
