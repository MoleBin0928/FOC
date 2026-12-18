#ifndef _SMO_H
#define _SMO_H
#include "main.h"

/* 状态采用mA或mV乘32768，保留积分和滤波的小数部分。 */
typedef struct
{
    s32 F, G, Gain, Limit, Filter;       // Q15系数、mV乘32768限幅
    s32 AlphaGain, BetaGain;            // PWM计数转mV的Q15系数
    s32 Ialpha, Ibeta;                  // 实际电流mA
    s32 IalphaFore, IbetaFore;          // 预测电流mA乘32768
    s32 Ualpha, Ubeta;                  // 上一拍电压mV乘32768
    s32 Ealpha, Ebeta;                  // 滑模修正mV乘32768
    s32 EalphaLPF, EbetaLPF;            // 反电动势mV乘32768
    u8 Ready, InitFlag;
} SMO_Q15_STRUCT;

typedef struct
{
    float Ts, Rs, Ld, Gain;
    float EabForeLPFFactor;
    float Ialpha, Ibeta, IalphaFore, IbetaFore;
    float Ualpha, Ubeta, EalphaFore, EbetaFore;
    float EalphaForeLPF, EbetaForeLPF, EMag; // 后台换算，只用于Watch
    float UbusApplied;
    s32 HalfCycleApplied;
    volatile u8 Enable, Valid;
    u8 DisplayValid; // 与后台显示角度、速度同一快照
    volatile SMO_Q15_STRUCT Q15;
} SMO_STRUCT;

typedef struct
{
    s32 Kp, Ki, Filter, AngleGain;       // Kp、Ki按每mV换算
    s32 Err, IPart, WeFore, WeForeLPF;   // 误差mV乘32768，角速度rad/s乘32768
    u32 Phase;                         // 0..2^32-1表示一圈，溢出自动回绕
    u16 Angle, EncoderAngle;            // 0..16383表示一圈
    s16 AngleError;                    // -8192..8191
    float EncoderRPM;                  // 仅复制编码器速度，不在中断中运算
} PLL_Q15_STRUCT;

typedef struct
{
    s8 Dir;                            // 原工程正转-1，反转+1
    float Ts, Kp, Ki, WeForeLPFFactor;
    float ThetaErr, ThetaFore, ETheta, EThetaPU;
    float SinVal, CosVal, PPart, IPart;
    float WeFore, WeForeLPF, SpeedFactor;
    float RawRPM, FilteredRPM, EncoderRPM;
    float EncoderAngle, AngleError;    // 同一拍电角度和误差，度
    volatile PLL_Q15_STRUCT Q15;
} PLL_STRUCT;

void SMO_UpdateGains(void);            // 初始化、辨识更新时调用，浮点预计算
void SMO_Observe_Q15(void);            // Clarke后，定点SMO和PLL
void SMO_SaveVoltage_Q15(void);        // SVPWM后，保存下一拍使用的电压
void SMO_Calculate_Q15(SMO_STRUCT *p);
void PLL_Calculate_Q15(PLL_STRUCT *p, s32 Ealpha, s32 Ebeta);
void SMO_Stop(void);                   // 只清运行状态，全部整数操作
void SMO_Task(void);                   // 后台换算Watch和VOFA物理单位
#endif
