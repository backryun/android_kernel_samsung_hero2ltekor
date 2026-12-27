/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 8890: what other drivers tell drivers/soc/samsung/exynos8890-busfreq.c
 */
#ifndef __LINUX_SOC_EXYNOS8890_BUSFREQ_H
#define __LINUX_SOC_EXYNOS8890_BUSFREQ_H

#include <linux/types.h>

#ifdef CONFIG_EXYNOS8890_BUSFREQ
/* From the CPU driver, which measures it.  May sleep */
void exynos8890_busfreq_cold(bool cold);
#else
static inline void exynos8890_busfreq_cold(bool cold)
{
}
#endif

#endif /* __LINUX_SOC_EXYNOS8890_BUSFREQ_H */
