# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_VIDEO_EXYNOS_FIMC_IS2) := exynos-fimc-is2.o

# One module.  The order is Samsung's link order, which was the order of the
# initcalls and with it the order in which the drivers register and probe;
# fimc-is-core.c registers them in that order from the one module_init.
exynos-fimc-is2-y += fimc-is-core.o fimc-is-spi.o fimc-is-i2c.o
exynos-fimc-is2-y += fimc-is-debug.o fimc-is-mem.o fimc-is-pipe.o
exynos-fimc-is2-y += fimc-is-framemgr.o fimc-is-groupmgr.o
exynos-fimc-is2-y += fimc-is-resourcemgr.o
exynos-fimc-is2-y += fimc-is-video.o fimc-is-video-sensor.o
exynos-fimc-is2-y += fimc-is-video-3aa.o fimc-is-video-3aac.o
exynos-fimc-is2-y += fimc-is-video-3aap.o fimc-is-video-isp.o
exynos-fimc-is2-y += fimc-is-video-ispc.o fimc-is-video-ispp.o
exynos-fimc-is2-y += fimc-is-video-dis.o fimc-is-video-scc.o
exynos-fimc-is2-y += fimc-is-video-scp.o fimc-is-video-mcs.o
exynos-fimc-is2-y += fimc-is-video-mcsp.o fimc-is-video-vra.o
exynos-fimc-is2-y += fimc-is-video-ssvc0.o fimc-is-video-ssvc1.o
exynos-fimc-is2-y += fimc-is-video-ssvc2.o fimc-is-video-ssvc3.o
exynos-fimc-is2-y += fimc-is-subdev-ctrl.o fimc-is-device-flite.o
exynos-fimc-is2-y += fimc-is-device-sensor.o fimc-is-device-ischain.o
exynos-fimc-is2-y += fimc-is-time.o fimc-is-dvfs.o fimc-is-dt.o fimc-is-supply.o
exynos-fimc-is2-y += fimc-is-clk-gate.o fimc-is-binary.o
exynos-fimc-is2-y += fimc-is-interface-wrap-fw.o fimc-is-interface.o
exynos-fimc-is2-y += fimc-is-device-preprocessor.o
exynos-fimc-is2-y += fimc-is-video-preprocessor.o
exynos-fimc-is2-y += fimc-is-device-csi_v2.o

# HERO2: the camera clock level and the ISP bring-up test hook
exynos-fimc-is2-y += fimc-is-cam-level.o fimc-is-isp-test.o

exynos-fimc-is2-y += sensor/fimc-is-helper-i2c.o
exynos-fimc-is2-y += sensor/module/fimc-is-module-2l1.o
exynos-fimc-is2-y += sensor/module/fimc-is-module-imx260.o
exynos-fimc-is2-y += sensor/module/fimc-is-module-4e6.o
exynos-fimc-is2-y += sensor/module/fimc-is-module-4e6-c2.o
exynos-fimc-is2-y += sensor/csi2/fimc-is-hw-csi-v4_0.o
exynos-fimc-is2-y += sensor/flite/fimc-is-hw-flite-v4_20_0.o

exynos-fimc-is2-y += ischain/setup-fimc-is.o
exynos-fimc-is2-y += ischain/setup-fimc-is-sensor.o
exynos-fimc-is2-y += ischain/setup-fimc-is-module.o
exynos-fimc-is2-y += ischain/setup-fimc-is-preprocessor.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-hw-pwr.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-hw-chain.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-hw-dvfs.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-3aa.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-3ac.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-3ap.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-isp.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-ixc.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-ixp.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-dis.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-mcs.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-mcsp.o
exynos-fimc-is2-y += ischain/fimc-is-v4_3_0/fimc-is-subdev-vra.o

exynos-fimc-is2-y += vendor/mcd/fimc-is-vender.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-sec-define.o
exynos-fimc-is2-y += vendor/mcd/crc32.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-sysfs.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-device-from.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-pmic.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-companion_c3.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-device-ois_common.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-device-af.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-device-eeprom.o
exynos-fimc-is2-y += vendor/mcd/fimc-is-device-ois_s4.o

exynos-fimc-is2-y += hardware/api/fimc-is-hw-api-common.o

ccflags-y += -I$(src) -I$(src)/include
ccflags-y += -I$(src)/ischain/fimc-is-v4_3_0
ccflags-y += -I$(src)/vendor -I$(src)/vendor/mcd
ccflags-y += -I$(src)/hardware -I$(src)/hardware/api
ccflags-y += -I$(src)/sensor/csi2 -I$(src)/sensor/flite

# Vendor code written without the bounds sanitizer in mind: reports in a GKI
# kernel must not become traps (UBSAN_TRAP).
UBSAN_SANITIZE := n

# Vendor code: style warnings that say nothing about its function are not
# made errors (CONFIG_WERROR); everything else is fixed in the code.
ccflags-y += -Wno-missing-prototypes -Wno-parentheses-equality
ccflags-y += -Wno-implicit-fallthrough
