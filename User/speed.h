#ifndef __SPEED_H
#define __SPEED_H

#include "main.h"
#include "Encoder.h"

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

typedef struct
{
    float Target;     // 用户设定目标转速 (RPM)
    float Out;        // 规划后的当前转速指令 (RPM)，送给 Speed_Pid.Ref
    float Accel;      // 加速度 (RPM/s)
    float Decel;      // 减速度 (RPM/s)
    float MaxSpeed;   // 最大允许转速幅值 (RPM)
    float Ts;         // 调用周期 (s)，5 kHz 为 SPEED_TS
} Speed_Ramp_Struct;

void Speed_Ramp_Init(Speed_Ramp_Struct *p);
float Speed_Ramp_Calc(Speed_Ramp_Struct *p);

void Speed_Calculate(Encoder_Struct *p, Speed_Struct *s);
void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s);

#endif
