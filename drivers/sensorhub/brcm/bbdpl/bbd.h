/*
 * Copyright 2015 Broadcom Corporation
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2, as
 * published by the Free Software Foundation (the "GPL").
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *  
 * A copy of the GPL is available at 
 * http://www.broadcom.com/licenses/GPLv2.php, or by writing to the Free
 * Software Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA
 * 02111-1307, USA.
 *
 * The BBD (Broadcom Bridge Driver)
 *
 * tabstop = 8
 */

#ifndef __BBD_H__
#define __BBD_H__


#include <linux/types.h>

struct device;
struct spi_device;

enum {
	BBD_MINOR_SHMD	    = 0,
	BBD_MINOR_SENSOR    = 1,
	BBD_MINOR_CONTROL   = 2,
	BBD_MINOR_PATCH     = 3,
	//BBD_MINOR_SSI_SPI_DEBUG = 5,	//NOT supported yet
	BBD_DEVICE_INDEX
};

#define BBD_MAX_DATA_SIZE	 4096  /* max data size for transition  */

#define BBD_CTRL_RESET_REQ	"BBD:RESET_REQ"
#define ESW_CTRL_READY		"ESW:READY"
#define ESW_CTRL_NOTREADY	"ESW:NOTREADY"
#define ESW_CTRL_CRASHED	"ESW:CRASHED"
#define BBD_CTRL_DEBUG_ON       "BBD:DEBUG=1"
#define BBD_CTRL_DEBUG_OFF      "BBD:DEBUG=0"
#define BBD_CTRL_PASSTHRU_ON    "BBD:PassThru=1"
#define BBD_CTRL_PASSTHRU_OFF   "BBD:PassThru=0"
#define SSP_DEBUG_ON		"SSP:DEBUG=1"
#define SSP_DEBUG_OFF		"SSP:DEBUG=0"
#define SSI_DEBUG_ON		"SSI:DEBUG=1"
#define SSI_DEBUG_OFF		"SSI:DEBUG=0"
#define BBD_CTRL_SSI_PATCH_BEGIN	"SSI:PassThru=1"
#define BBD_CTRL_SSI_PATCH_END		"SSI:PassThru=0"
#define GPSD_SENSOR_ON		"GPSD:SENSOR_ON"
#define GPSD_SENSOR_OFF		"GPSD:SENSOR_OFF"
#define BBD_CTRL_GPS_ON		"GPSD:CORE_ON"
#define BBD_CTRL_GPS_OFF		"GPSD:CORE_OFF"
#define BBD_CTRL_LHD_STOP		"LHD:STOP"
//#define DEBUG_1HZ_STAT



/** callback for incoming data from 477x to senser hub driver **/
typedef struct {
	int (*on_packet)(void *ssh_data, const char *buf, size_t size);
	int (*on_packet_alarm)(void *ssh_data);
	int (*on_control)(void *ssh_data, const char *str_ctrl);
	int (*on_mcu_ready)(void *ssh_data, bool ready);
	int (*on_mcu_reset)(void *ssh_data);
} bbd_callbacks;

void	bbd_register(void* ext_data, bbd_callbacks *pcallbacks);
ssize_t	bbd_send_packet(unsigned char *buf, size_t size);
ssize_t	bbd_pull_packet(unsigned char *buf, size_t size, unsigned int timeout_ms);
int	bbd_mcu_reset(void);
ssize_t	bbd_request_mcu(bool on);
int	bbd_init(struct device* dev);
void	bbd_exit(void);

/* bbd.c: sensor packets from the chip, and the time since the last one */
ssize_t	bbd_sensor_write(const char *buf, size_t size);
s64	get_sensor_time_delta_us(void);

/* bbd_rpc_lh.c: split what the chip sent into sensor and GNSS packets */
void	bbd_parse_asic_data(unsigned char *pucData, unsigned short usLen,
			    void (*to_gpsd)(unsigned char *packet, unsigned short len, void *priv),
			    void *priv);

/* bcm_gps_spi.c */
void	bcm_on_packet_recieved(void *_priv, unsigned char *data, size_t size);
void	bcm4773_debug_info(void);

/* The sensor hub driver on top (ssp_dev.c, ssp_bbd.c) */
int	ssp_probe(struct spi_device *spi);
void	ssp_shutdown(void);
/* sensors_core.c: /sys/class/sensors */
int	sensors_class_init(void);
void	sensors_class_exit(void);
void	ssp_suspend(void);
void	ssp_resume(void);
extern bool ssp_dbg;
extern bool ssp_pkt_dbg;
extern bool ssi_dbg;
#endif /* __BBD_H__ */
