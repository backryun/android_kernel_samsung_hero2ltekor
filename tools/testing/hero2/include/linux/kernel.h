/* SPDX-License-Identifier: GPL-2.0 */
#ifndef HERO2_TEST_KERNEL_H
#define HERO2_TEST_KERNEL_H

#include <stdio.h>
#include <linux/bits.h>
#include <linux/types.h>

#define scnprintf	snprintf

static inline int max(int a, int b)
{
	return a > b ? a : b;
}

#endif
