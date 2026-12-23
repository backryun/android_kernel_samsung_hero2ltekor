/* SPDX-License-Identifier: GPL-2.0 */
/* Implemented by the test */
#ifndef HERO2_TEST_CLK_H
#define HERO2_TEST_CLK_H

struct clk;

int clk_prepare_enable(struct clk *clk);
void clk_disable_unprepare(struct clk *clk);
int clk_set_parent(struct clk *clk, struct clk *parent);
int clk_set_rate(struct clk *clk, unsigned long hz);
unsigned long clk_get_rate(struct clk *clk);
long clk_round_rate(struct clk *clk, unsigned long hz);

#endif
