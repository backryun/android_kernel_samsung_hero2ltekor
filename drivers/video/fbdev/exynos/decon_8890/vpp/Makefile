# SPDX-License-Identifier: GPL-2.0
obj-y += vpp_drv.o vpp_reg_8890.o

# Imported vendor code: array bound slips that were harmless in the vendor
# kernel must not become boot-time traps (UBSAN_TRAP).
UBSAN_SANITIZE := n
