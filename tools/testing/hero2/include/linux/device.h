/* SPDX-License-Identifier: GPL-2.0 */
#ifndef HERO2_TEST_DEVICE_H
#define HERO2_TEST_DEVICE_H

#include <stdio.h>

struct device;

#define dev_info(dev, ...)	((void)(dev), (void)printf("  " __VA_ARGS__))
#define dev_err			dev_info

#endif
