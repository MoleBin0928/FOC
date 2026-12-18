#ifndef __SPEED_H
#define __SPEED_H

#include "main.h"
#include "Encoder.h"

typedef struct
{
    u8    InitFlag;             // PLL初始化标志

    float Kp;                   // PLL比例系数
    float Ki;                   // PLL积分系数
    float Ts;                   // PLL采样周期（s）

    /* 预计算离散增益缓存，减少 5 kHz 测速中的浮点乘法 */
    float KpApplied;
    float KiApplied;
    float TsApplied;
    float KpTs;                 // Kp * Ts
    float KiTs;                 // Ki * Ts
    u8    GainValid;

    float PosFbk;               // 实际机械位置（pu）
    float PosEst;               // 估算机械位置（pu）
    float PosErr;               // 位置跟踪误差（pu）

    float SpeedEst;             // 估算机械速度（圈/s）
    float Speedlpf;             // 速度PI输出电流指令滤波状态（mA）
    float Speedlpf_factor;      // 滤波系数，0<系数<=1，1为直通
    float MechanicalSpeed;      // 机械转速（RPM）
    float ElectricalSpeed;      // 电角转速（eRPM），由后台任务换算

} Speed_PLL_Struct;

typedef struct
{
    float Target;     // 用户设定目标转速 (RPM)
    float Out;        // 规划后的当前转速指令 (RPM)，送给 Speed_Pid.Ref
    float Accel;      // 加速度 (RPM/s)
    float Decel;      // 减速度 (RPM/s)
    float MaxSpeed;   // 最大允许转速幅值 (RPM)
    float Ts;         // 调用周期 (s)，5 kHz 为 SPEED_TS

    /* 预计算每拍斜坡步长缓存 */
    float AccelApplied;
    float DecelApplied;
    float TsApplied;
    float AccelStep;  // Accel * Ts
    float DecelStep;  // Decel * Ts
    u8    StepValid;
} Speed_Ramp_Struct;

void Speed_Ramp_Init(Speed_Ramp_Struct *p);
float Speed_Ramp_Calc(Speed_Ramp_Struct *p);

/* PLL 测速 */
void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s);

#endif
