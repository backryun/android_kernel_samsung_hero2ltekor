/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 8890: what other drivers tell drivers/soc/samsung/exynos8890-busfreq.c
 * about the speed of memory and bus that they need.  It only keeps that in mind
 * unless its parameters "on" and "automatic" are Y.
 */
#ifndef __LINUX_SOC_EXYNOS8890_BUSFREQ_H
#define __LINUX_SOC_EXYNOS8890_BUSFREQ_H

#include <linux/types.h>

#ifdef CONFIG_EXYNOS8890_BUSFREQ
/*
 * Before the display starts, and before a frame with more windows than the last
 * one.  Returns when memory and bus are fast enough, so it may sleep.
 */
void exynos8890_busfreq_display_need(unsigned int layers);
/* The frame before this one has left.  0: display off.  Never waits */
void exynos8890_busfreq_display_now(unsigned int layers);
/* Never wait */
void exynos8890_busfreq_gpu_clock(unsigned int mhz);
void exynos8890_busfreq_gpu_power(bool on);
/*
 * Blocks of 16 x 16 pixels a second for all streams of the video codec, 0: not
 * known.  Before the codec gets more to do; returns when memory and bus are fast
 * enough, so it may sleep.  The power domain of the codec must not be locked.
 */
void exynos8890_busfreq_codec(unsigned int blocks, bool encodes);
/* From the CPU driver, which measures it.  May sleep */
void exynos8890_busfreq_cold(bool cold);
#else
static inline void exynos8890_busfreq_display_need(unsigned int layers)
{
}

static inline void exynos8890_busfreq_display_now(unsigned int layers)
{
}

static inline void exynos8890_busfreq_gpu_clock(unsigned int mhz)
{
}

static inline void exynos8890_busfreq_gpu_power(bool on)
{
}

static inline void exynos8890_busfreq_codec(unsigned int blocks, bool encodes)
{
}

static inline void exynos8890_busfreq_cold(bool cold)
{
}
#endif

#endif /* __LINUX_SOC_EXYNOS8890_BUSFREQ_H */
