# SPDX-License-Identifier: GPL-2.0
# Host tests of Galaxy S7 kernel code: make -C tools/testing/hero2 run
CFLAGS ?= -O2 -g
CFLAGS += -Wall -Wextra -Werror -Iinclude

POLICY := ../../../drivers/power/supply/hero2_charge_policy.c
G3D := ../../../drivers/gpu/arm/midgard/platform/exynos8890/exynos8890_g3d.c

TESTS := charge_policy_test g3d_level_test

all: $(TESTS)

charge_policy_test: charge_policy_test.c $(POLICY) \
		../../../drivers/power/supply/hero2_charge_policy.h \
		../../../include/linux/mfd/max77854.h
	$(CC) $(CFLAGS) -o $@ charge_policy_test.c $(POLICY)

g3d_level_test: g3d_level_test.c $(G3D) $(G3D:.c=.h) \
		../../../include/linux/soc/samsung/exynos8890-ect.h
	$(CC) $(CFLAGS) -I../../../include '-DIS_ENABLED(x)=1' -o $@ g3d_level_test.c $(G3D)

run: $(TESTS)
	./charge_policy_test
	./g3d_level_test

clean:
	rm -f $(TESTS)

.PHONY: all run clean
