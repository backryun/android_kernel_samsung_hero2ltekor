# SPDX-License-Identifier: GPL-2.0
obj-y += dsim_panel.o
obj-$(CONFIG_EXYNOS_DECON_MDNIE_LITE) += mdnie.o
obj-$(CONFIG_PANEL_S6E3HF4_WQHD) += s6e3ha3_s6e3ha2_wqhd_lcd_ctrl.o \
				    dimming_core_hero.o dsim_backlight_dynamic.o

# Imported vendor code: array bound slips that were harmless in the vendor
# kernel must not become boot-time traps (UBSAN_TRAP).
UBSAN_SANITIZE := n
UBSAN_SANITIZE_mdnie.o := y
