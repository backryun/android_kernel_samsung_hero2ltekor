/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 8890: what the SoC needs around a PSCI CPU_SUSPEND that powers a
 * core down (see drivers/soc/samsung/exynos8890-cpupm.c).
 */
#ifndef __LINUX_SOC_EXYNOS8890_CPUPM_H
#define __LINUX_SOC_EXYNOS8890_CPUPM_H

#include <linux/jump_label.h>

#ifdef CONFIG_EXYNOS8890_CPUPM
DECLARE_STATIC_KEY_FALSE(exynos8890_cpupm_key);
int __exynos8890_cpupm_enter(void);
void __exynos8890_cpupm_abort(void);

/* Before the suspend finisher; an error keeps the core up */
static inline int exynos8890_cpupm_enter(void)
{
	if (static_branch_unlikely(&exynos8890_cpupm_key))
		return __exynos8890_cpupm_enter();
	return 0;
}

/* The finisher came back: the firmware did not power the core down */
static inline void exynos8890_cpupm_abort(void)
{
	if (static_branch_unlikely(&exynos8890_cpupm_key))
		__exynos8890_cpupm_abort();
}
#else
static inline int exynos8890_cpupm_enter(void) { return 0; }
static inline void exynos8890_cpupm_abort(void) { }
#endif

#endif
