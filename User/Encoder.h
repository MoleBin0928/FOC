#ifndef __ENCODER_H
#define __ENCODER_H
#include "main.h"

#define ENCODER_READ_ERROR  0xFFFFU
extern float AnglePu;

typedef struct 
{
    u16   RawAngle;
    u16   RawOffest;
    u16   ElecRaw;
    float MechAngle;
	  float ElecAngle;
    float ElecAnglePu;
	
	  u16   AlignTime;     //对齐时间
    u8    AlignEndFlag;    // 0：未对齐，1：对齐完成
    // u16 AlignCnt;  // 原两点定位计数
    u32 AlignCnt;       // 两点定位累计计数，默认 80000
    u16 AlignRaw90;     // 90 度定位均值
    u16 AlignOrigin;    // 本窗口第一帧
    u32 AlignStartMs;   // 定位的超时基准
    s32 AlignSum;       // 末段采样相对首帧的偏移和
    s8    Enc_Dir;
    u8    Status;    
    u8    Crc_Status;  
	  u8    Enc_tx[3];
	  u8    Enc_rx[3];
	  volatile u8 DmaReady;    // DMA接收完成标志
	  volatile u8 DmaBusy;     // DMA传输进行中标志
} Encoder_Struct;


void Encoder_Init(void);
void Encoder_Read(Encoder_Struct *p);
void Electrical_Angle_Generator(void);
void Encoder_Align(Encoder_Struct *p);

#endif
