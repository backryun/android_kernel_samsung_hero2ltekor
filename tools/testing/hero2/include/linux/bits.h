/* SPDX-License-Identifier: GPL-2.0 */
/* For include/linux/mfd/max77854.h in the host test */
#ifndef HERO2_TEST_BITS_H
#define HERO2_TEST_BITS_H

#define BIT(n)		(1U << (n))
#define GENMASK(h, l)	(((~0U) << (l)) & (~0U >> (31 - (h))))

#endif
