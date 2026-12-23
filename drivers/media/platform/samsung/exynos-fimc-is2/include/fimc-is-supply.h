/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Supplies of the camera modules, by the names Samsung's power sequences use.
 */
#ifndef FIMC_IS_SUPPLY_H
#define FIMC_IS_SUPPLY_H

#include <linux/types.h>

struct device;

int fimc_is_supply_ctrl(struct device *dev, const char *name, bool on, int uV);
int fimc_is_supply_set_voltage(struct device *dev, const char *name, int uV);
int fimc_is_supply_is_enabled(struct device *dev, const char *name);
int fimc_is_supply_get_voltage(struct device *dev, const char *name);
int fimc_is_supply_get_uV(struct device *dev, const char *name);
int fimc_is_supply_check(const char *name, int uV);
int fimc_is_supply_rails_count(void);
const char *fimc_is_supply_rail_name(int i, const char **regulator);

#endif
