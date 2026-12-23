/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Exynos 8890 (Mali-T880 MP12), minimal platform code.
 */

#ifndef _MALI_KBASE_CONFIG_PLATFORM_H_
#define _MALI_KBASE_CONFIG_PLATFORM_H_

/*
 * Only reported to user space (gpu_freq_khz_min/max of the core properties):
 * the range of Samsung's DVFS table for the 8890 as shipped (260..650 MHz).
 * Nothing in the kernel sets a frequency from these.
 */
#define GPU_FREQ_KHZ_MAX 650000
#define GPU_FREQ_KHZ_MIN 260000

#define POWER_MANAGEMENT_CALLBACKS (&pm_callbacks)
#define PLATFORM_FUNCS (&platform_funcs)

extern struct kbase_pm_callback_conf pm_callbacks;
extern struct kbase_platform_funcs_conf platform_funcs;

#endif /* _MALI_KBASE_CONFIG_PLATFORM_H_ */
