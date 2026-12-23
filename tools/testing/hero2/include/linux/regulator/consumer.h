/* SPDX-License-Identifier: GPL-2.0 */
/* Implemented by the test */
#ifndef HERO2_TEST_REGULATOR_CONSUMER_H
#define HERO2_TEST_REGULATOR_CONSUMER_H

struct regulator;

int regulator_get_voltage(struct regulator *regulator);
int regulator_set_voltage(struct regulator *regulator, int min_uv, int max_uv);

#endif
