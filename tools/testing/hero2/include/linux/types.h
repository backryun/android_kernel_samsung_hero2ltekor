/* SPDX-License-Identifier: GPL-2.0 */
/* For kernel code that is built into a host test */
#ifndef HERO2_TEST_TYPES_H
#define HERO2_TEST_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef int8_t s8;
typedef int32_t s32;

#define U32_MAX		UINT32_MAX
#define __iomem

#endif
