/* SPDX-License-Identifier: GPL-2.0 */
#ifndef HERO2_TEST_IOPOLL_H
#define HERO2_TEST_IOPOLL_H

/* Nothing changes while the test waits, so one look decides */
#define readl_poll_timeout(reg, val, cond, sleep_us, timeout_us)	\
	((void)(sleep_us), (void)(timeout_us),				\
	 (val) = readl(reg), (cond) ? 0 : -ETIMEDOUT)

#endif
