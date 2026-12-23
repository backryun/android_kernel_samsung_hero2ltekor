# SPDX-License-Identifier: GPL-2.0
#
# Samsung sensor hub (SSP) in the Broadcom BCM4773, Galaxy S7 / S7 edge.
#

obj-$(CONFIG_SENSORS_SSP_BBD)	+= ssp_bcm4773.o

# Transport: SPI/SSI framing, bridge devices for the location hub daemon
ssp_bcm4773-y	:= bbdpl/bcm_gps_spi.o bbdpl/bbd.o bbdpl/bbd_rpc_lh.o

# Sensor hub protocol and its user space interfaces
ssp_bcm4773-y	+= sensors_core.o ssp_dev.o ssp_i2c.o ssp_data.o ssp_sysfs.o \
		   ssp_firmware.o ssp_debug.o ssp_bbd.o ssp_iio.o \
		   ssp_iio_buffer.o ssp_dump.o ssp_sensorhub.o ssp_misc.o \
		   ssp_factory_cal.o

# Per-sensor attributes under /sys/class/sensors and calibration
ssp_bcm4773-y	+= factory/mcu_bcm4774.o \
		   factory/accel_k6ds3tr.o factory/gyro_k6ds3tr.o \
		   factory/magnetic_yas537.o factory/pressure_lps25h.o \
		   factory/light_tmg399x.o factory/prox_tmg399x.o

# The MCU's own messages are pr_debug().  To see them:
#   echo 'module ssp_bcm4773 +p' > /proc/dynamic_debug/control
ccflags-y += -DDYNAMIC_DEBUG_MODULE

# Imported vendor code: array bound slips that were harmless in the vendor
# kernel must not become boot-time traps (UBSAN_TRAP).
UBSAN_SANITIZE := n
