/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HERO2_MDNIE_H
#define HERO2_MDNIE_H

struct dsim_device;

void mdnie_register(struct dsim_device *dsim);
void mdnie_display_on(struct dsim_device *dsim);
void mdnie_suspend(struct dsim_device *dsim);

#endif
