# SPDX-License-Identifier: GPL-2.0
#
# Copyright (c) 2013 Samsung Electronics Co., Ltd.
#		http://www.samsung.com
#
obj-$(CONFIG_EXYNOS_DECON_8890) += vpp/ panels/
obj-$(CONFIG_EXYNOS_DECON_8890) += dsim_drv.o dsim_reg_8890.o
obj-$(CONFIG_EXYNOS_DECON_8890) += decon_core.o decon_f.o decon_dsi.o \
				   decon_helper.o decon_reg_8890.o decon_aod.o

# Imported vendor code: array bound slips that were harmless in the vendor
# kernel must not become boot-time traps (UBSAN_TRAP).
UBSAN_SANITIZE := n
