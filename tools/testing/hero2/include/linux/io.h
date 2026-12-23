/* SPDX-License-Identifier: GPL-2.0 */
/* Registers are plain memory of the test */
#ifndef HERO2_TEST_IO_H
#define HERO2_TEST_IO_H

#include <linux/types.h>

static inline u32 readl(const void *reg)
{
	return *(const u32 *)reg;
}

static inline void writel(u32 val, void *reg)
{
	*(u32 *)reg = val;
}

#endif
