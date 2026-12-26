# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_TRUSTONIC_TEE) += mcDrvModule.o

mcDrvModule-y := admin.o client.o fastcall.o logging.o main.o mcp.o mmu.o \
		 scheduler.o session.o user.o

ccflags-$(CONFIG_TRUSTONIC_TEE_DEBUG) += -DDEBUG
