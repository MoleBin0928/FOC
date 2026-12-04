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


typedef struct
{
    u8    InitFlag;           // 初始化标志

    u16   RawAngleLast;       // 上次编码器原始值
    s32   RawAngleChange;     // 编码器计数变化量

    float MechanicalSpeed;    // 机械转速 RPM
    float ElectricalSpeed;    // 电角转速 ERPM

} Speed_Struct;

typedef struct
{
    u8    InitFlag;             // PLL初始化标志

    float Kp;                   // PLL比例系数
    float Ki;                   // PLL积分系数
    float Ts;                   // PLL采样周期（s）

    float PosFbk;               // 实际机械位置（pu）
    float PosEst;               // 估算机械位置（pu）
    float PosErr;               // 位置跟踪误差（pu）

    float SpeedEst;             // 估算机械速度（圈/s）

    float MechanicalSpeed;      // 机械转速（RPM）
    float ElectricalSpeed;      // 电角转速（eRPM）

} Speed_PLL_Struct;

void Encoder_Init(void);
void Encoder_Read(Encoder_Struct *p);

void Speed_Calculate(Encoder_Struct *p, Speed_Struct *s);
void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s);
void Electrical_Angle_Generator(void);
void Encoder_Align(Encoder_Struct *p);

#endif
