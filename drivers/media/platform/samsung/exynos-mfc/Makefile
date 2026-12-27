# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_VIDEO_EXYNOS_MFC) := exynos-mfc.o
exynos-mfc-y += s5p_mfc.o s5p_mfc_intr.o
exynos-mfc-y += s5p_mfc_dec.o s5p_mfc_enc.o
exynos-mfc-y += s5p_mfc_ctrl.o s5p_mfc_inst.o
exynos-mfc-y += s5p_mfc_mem.o s5p_mfc_pm.o
exynos-mfc-y += s5p_mfc_buf.o s5p_mfc_enc_param.o s5p_mfc_utils.o
exynos-mfc-y += s5p_mfc_nal_q.o s5p_mfc_qos.o
exynos-mfc-y += s5p_mfc_opr_v6.o s5p_mfc_cmd_v6.o

# Vendor code written without the bounds sanitizer in mind: reports in a GKI
# kernel must not become boot-time traps (UBSAN_TRAP).
UBSAN_SANITIZE := n

# Vendor code: style warnings that say nothing about its function are not
# made errors (CONFIG_WERROR); everything else is fixed in the code.
ccflags-y += -Wno-missing-prototypes -Wno-parentheses-equality
ccflags-y += -Wno-implicit-fallthrough
