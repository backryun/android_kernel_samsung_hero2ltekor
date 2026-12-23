# SPDX-License-Identifier: GPL-2.0
# Host test of the Galaxy S7 charging policy: make -C tools/testing/hero2 run
CFLAGS ?= -O2 -g
CFLAGS += -Wall -Wextra -Werror -Iinclude

POLICY := ../../../drivers/power/supply/hero2_charge_policy.c

charge_policy_test: charge_policy_test.c $(POLICY) \
		../../../drivers/power/supply/hero2_charge_policy.h \
		../../../include/linux/mfd/max77854.h
	$(CC) $(CFLAGS) -o $@ charge_policy_test.c $(POLICY)

run: charge_policy_test
	./charge_policy_test

clean:
	rm -f charge_policy_test

.PHONY: run clean
