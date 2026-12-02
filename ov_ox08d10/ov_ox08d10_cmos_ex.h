#ifndef __OX08D10_CMOS_EX_H_
#define __OX08D10_CMOS_EX_H_

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#ifdef ARCH_CV182X
#include <linux/cvi_vip_cif.h>
#include <linux/cvi_vip_snsr.h>
#include "cvi_type.h"
#else
#include <cvi_comm_cif.h>
#include <cvi_type.h>
#endif
#include "cvi_sns_ctrl.h"

#define OX08D10_I2C_ADDR_1 0x36
#define OX08D10_I2C_ADDR_2 0x7f
#define OX08D10_ID 0x5808

#define OX08D10_MIN_EXP			1
#define OX08D10_LINEAR_MAX_EXP		1134

enum ox08d10_linear_regs_e {
	LINEAR_SHR_H = 0,
	LINEAR_SHR_L,
	LINEAR_GAIN_L,
	LINEAR_GAIN_H,
	LINEAR_DGAIN_0,
	LINEAR_DGAIN_1,
	LINEAR_DGAIN_2,
	LINEAR_VMAX_H,
	LINEAR_VMAX_L,
	LINEAR_REGS_NUM
};

typedef enum _OX08D10_MODE_E {
	OX08D10_MODE_8M30_LINEAR = 0,
	OX08D10_MODE_NUM
} OX08D10_MODE_E;

typedef struct _OX08D10_MODE_S {
	ISP_WDR_SIZE_S astImg[2];
	CVI_FLOAT f32MaxFps;
	CVI_FLOAT f32MinFps;
	CVI_U32 u32HtsDef;
	CVI_U32 u32VtsDef;
	SNS_ATTR_S stExp[2];
	SNS_ATTR_LARGE_S stAgain[2];
	SNS_ATTR_LARGE_S stDgain[2];
	CVI_U16 u16RHS1;
	CVI_U16 u16BRL;
	CVI_U16 u16OpbSize;
	CVI_U16 u16MarginVtop;
	CVI_U16 u16MarginVbot;
	CVI_U8 u8RawDataType;
	char name[64];
} OX08D10_MODE_S;



extern ISP_SNS_STATE_S *g_pastOx08d10[VI_MAX_PIPE_NUM];
extern ISP_SNS_COMMBUS_U g_aunOx08d10_BusInfo[];
extern ISP_SNS_COMMADDR_U g_aunOx08d10_AddrInfo[];
extern CVI_U16 g_au16Ox08d10_GainMode[];
extern CVI_U8 g_ox08d10_ver[];
extern const CVI_U8 ox08d10_i2c_addr;
extern const CVI_U32 ox08d10_addr_byte;
extern const CVI_U32 ox08d10_data_byte;
extern void ox08d10_init(VI_PIPE ViPipe);
extern void ox08d10_exit(VI_PIPE ViPipe);
extern int ox08d10_i2c_exit(VI_PIPE ViPipe);
extern void ox08d10_standby(VI_PIPE ViPipe);
extern void ox08d10_restart(VI_PIPE ViPipe);
extern int  ox08d10_write_register(VI_PIPE ViPipe, int addr, int data);
extern int  ox08d10_read_register(VI_PIPE ViPipe, int addr);
extern void ox08d10_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip);
extern int  ox08d10_probe(VI_PIPE ViPipe);
extern ISP_SNS_OBJ_S stSnsOx08d10_Obj;
#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif

#endif
