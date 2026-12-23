/* SPDX-License-Identifier: GPL-2.0 */
/*
 * HERO2: test hook for bringing up the ISP core (not Samsung's code).
 * See fimc-is-isp-test.c.
 */
#ifndef FIMC_IS_ISP_TEST_H
#define FIMC_IS_ISP_TEST_H

struct fimc_is_core;

void fimc_is_isp_test_probe(struct fimc_is_core *core);

#endif
