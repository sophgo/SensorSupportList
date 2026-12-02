#ifndef __SENSOR_I2C_H_
#define __SENSOR_I2C_H_

#if defined(CONFIG_DUAL_OS)
#include <drv/iic.h>
#elif defined(__RTTHREAD__)
#include <stdio.h>
#include <drivers/dev_i2c.h>
#include <rtdevice.h>
#else
#include <stdio.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#endif
#include "cvi_type.h"
#include "cvi_debug.h"

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#define IIC_MAX 20

/* longest run of data bytes sensor_i2c_write_burst() accepts */
#define SENSOR_I2C_BURST_MAX 32

#define UNUSED(x) ((void)(x))

int sensor_i2c_init(CVI_S32 ViPipe, CVI_U8 i2c_id, CVI_U8 snsr_i2c_addr);

int sensor_i2c_exit(CVI_S32 ViPipe, CVI_U8 i2c_id);

int sensor_i2c_read(CVI_S32 ViPipe, CVI_U8 i2c_id, CVI_U8 snsr_i2c_addr,
			CVI_U32 addr,CVI_U32 snsr_addr_byte,
			CVI_U32 snsr_data_byte);

int sensor_i2c_write(CVI_S32 ViPipe, CVI_U8 i2c_id, CVI_U8 snsr_i2c_addr,
			CVI_U32 addr, CVI_U32 snsr_addr_byte,
			CVI_U32 data, CVI_U32 snsr_data_byte);

/* write len data bytes to consecutive registers starting at addr in one transfer (1 byte registers) */
int sensor_i2c_write_burst(CVI_S32 ViPipe, CVI_U8 i2c_id, CVI_U8 snsr_i2c_addr,
			CVI_U32 addr, CVI_U32 snsr_addr_byte,
			const CVI_U8 *data, CVI_U32 len);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */


#endif /* __SENSOR_I2C_H_ */