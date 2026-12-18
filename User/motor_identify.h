#ifndef __MOTOR_IDENTIFY_H
#define __MOTOR_IDENTIFY_H

#include "main.h"
typedef enum
{
    RS_INIT = 0,
    RS_RAMP_I2,       // 升压到 400 mA 并吸附到 d 轴
    RS_SAMPLE_T2,     // 保持、等待转子停稳、采高电流点
    RS_RAMP_I1,       // 降压到 200 mA
    RS_SAMPLE_T1,     // 保持、等待稳定、采低电流点
    RS_CALC,          // 计算电阻
    LS_SETTLE,        // 施加直流偏置 + 2 kHz 正弦电压并等待稳定
    LS_SAMPLE,        // 采 200 个整周期做正交解调
    LS_CALC,          // 由阻抗和 Rs 计算电感
    RS_DONE,
    RS_ERROR
} Identify_Step;

typedef struct
{
    volatile Identify_Step Step;
    volatile u8    EndFlag;
    volatile u8    ErrFlag;

    u16   WaitCnt;       // 连续稳定等待和采样计数
    u32   TotalCnt;      // 本次辨识总计数，用于超时和升压分频

    s32   Ud_mV;
    s32   U1_mV, U2_mV;
    s32   I1_mA, I2_mA;
    s32   CurSum;

    u8    LsPhaseIdx;    // 2 kHz 正弦表索引 0~9
    s32   LsUamp_mV;     // 注入正弦电压幅值 mV
    int64_t LsSinSum;    // 正交解调正弦累加
    int64_t LsCosSum;    // 正交解调余弦累加
    s32   LsSqSum[4];    // 5 kHz 方波四相位电流累加
    float LsIamp_mA;     // 解调电流幅值或方波单拍电流变化量 mA

    float Rs;            // 相电阻 Ω
    float Ls;            // 相电感 H
} Identify_Struct;

typedef enum
{
    FLUX_IDLE = 0,
    FLUX_WAIT_RUN,       // 等待无故障的速度闭环
    FLUX_WAIT_SPEED,     // 低速、斜坡未结束或跟踪误差过大
    FLUX_WAIT_CURRENT,   // 电流偏离稳态
    FLUX_VOLT_LIMIT,     // 电压裕量不足
    FLUX_SETTLING,       // 连续稳态计时
    FLUX_SAMPLING,
    FLUX_DONE,
    FLUX_INVALID         // 电机参数或估算结果异常
} Flux_Identify_Status;

typedef struct
{
    volatile u8 Enable;  // Watch 置 1 启动一次，完成后自动清零
    volatile u8 EndFlag; // 完成后保持，下一轮启动时清零
    Flux_Identify_Status Status;
    u32 LastTick;        // 上次后台采样时间 ms
    float WindowRPM;     // 窗口开始时的目标转速
    float LastSpeedErrorRPM; // 斜坡结束后最近一次超差的给定减反馈，RPM
    u32 SpeedRejects;        // 本轮因转速超差被拒绝的采样点数
    float WindowIq;      // 窗口开始时的 q 轴电流 A

    u16 WaitCnt;        // 等待稳定计数
    u16 SampleCnt;      // 采样计数

    float Ud, Uq;       // 施加限幅前的 dq 电压指令 V
    float VoltageLimit; // 留出裕量后的辨识电压上限 V
    float Iq;           // q轴电流 A
    float Id;           // d轴电流 A
    float Omega_e;      // 电角速度 rad/s

    float Flux;         // 瞬时磁链 Wb
    float FluxSum;      // 磁链累加值
    float FluxAvg;      // 平均磁链 Wb

} Flux_Identify_Struct;

void Motor_Identify_Reset(void);
void Motor_Identify(void);
void Motor_Identify_Task(void);
void Flux_Identify_Reset(void);
void Flux_Identify_Task(void);

#endif

