#ifndef __PID_DRV_H
#define __PID_DRV_H

#include "main.h"

typedef struct 
{
    float Kp;                   //比例系数
    float Ki;                   //积分系数    
    float Kd;           //微分系数
    float Ref;                //目标值
    float Fbk;                 //反馈值
    float Out;               //输出值
    float Err;              //本次误差
    float ErrLast;      //上次误差
    float AllowErr;     //允许误差
    float Integrate;      //积分项
    float OutMax;           //输出上限
    float OutMin;            //输出下限
    float KpMax;          //比例系数上限（适用于分段式或模糊PID）
    float KpMin;          //比例系数下限（适用于分段式或模糊PID）
}PID_STRUCT;

static inline void PID_Clear(PID_STRUCT *p);
static inline void PID_Control(PID_STRUCT *p);



/**
 * 函数功能: PID控制（抗积分饱和）
 * 输入参数: p - PID_STRUCT结构体指针，包含比例系数Kp、积分系数Ki、微分系数Kd，
 *          目标值Ref、反馈值Fbk、输出上下限OutMax/OutMin、积分累加Integrate等
 * 返回参数: 无（计算结果存入p->Out）
 * 说    明: 
 *         1. 采用位置式PID算法，计算公式：
 *            Out = Kp * Err + Integral + Kd * (Err - ErrLast)
 *         2. 抗积分饱和策略：
 *            只有当输出未达到限幅值（OutMin < Out < OutMax）时，才累加积分项。
 *            如果输出已经饱和，则停止积分累加，防止积分过深导致退出饱和时响应滞后。
 *         3. 误差计算：Err = Ref - Fbk（可适应正反向调节）
 *         4. 微分项使用当前误差与上次误差之差，实现不完全微分（未滤波）。
 *         5. 输出限幅：最终Out被限制在[OutMin, OutMax]范围内，确保控制量不超限。
 *         6. 该PID适用于电机控制中的电流环、速度环、位置环等。
 */
static inline void PID_Control(PID_STRUCT *p)
{
    p->Err = p->Ref - p->Fbk;                           // 计算当前误差

    // 抗积分饱和：只有输出未饱和时才累加积分项
    if (p->Out < p->OutMax && p->Out > p->OutMin)
    {
        p->Integrate = p->Integrate + p->Ki * p->Err;   // 积分累加（Ki已包含采样时间）
    }

    // 计算PID输出（比例+积分+微分）
    p->Out = p->Kp * p->Err                            // 比例项
             + p->Integrate;                              // 积分项
            // + p->Kd * (p->Err - p->ErrLast);             // 微分项

    // 输出上限幅
    if (p->Out >= p->OutMax)
    {
        p->Out = p->OutMax;
    }
    // 输出下限幅
    if (p->Out <= p->OutMin)
    {
        p->Out = p->OutMin;
    }

    p->ErrLast = p->Err;                                // 保存本次误差供下次微分使用
}

/**
 * 函数功能: 重置PID所有相关变量为零
 * 输入参数: p - PID_STRUCT结构体指针
 * 返回参数: 无
 * 说    明: 
 *         将PID控制器的目标值、反馈值、输出值、误差值、上次误差、积分项全部清零。
 *         通常在电机启动前、模式切换时或参数重新整定前调用，避免历史数据干扰新的控制过程。
 *         注意：该函数不改变PID的Kp、Ki、Kd、输出限幅等配置参数，仅重置运行状态变量。
 */
static inline void PID_Clear(PID_STRUCT *p)
{
    p->Ref = 0;       // 重置目标值
    p->Fbk = 0;       // 重置反馈值
    p->Out = 0;       // 重置输出值
    p->Err = 0;       // 重置误差值
    p->ErrLast = 0;   // 重置上次误差值
    p->Integrate = 0; // 重置积分累加项
}
/* Ref/Fbk: mA; Out: mV. Limits must fit signed Q15 (-65536..65535 mV). */
typedef struct
{
    s32 KpQ15, KiQ15;
    s32 Ref, Fbk, Out, Err;
    s32 IntegrateQ15;
    s32 OutMax, OutMin;
} PID_Q15_STRUCT;

static inline void PID_Clear_Q15(PID_Q15_STRUCT *p)
{
    p->Ref = p->Fbk = p->Out = p->Err = p->IntegrateQ15 = 0;
}

static inline void PID_Control_Q15(PID_Q15_STRUCT *p)
{
    int64_t err = (int64_t)p->Ref - p->Fbk;
    int64_t integral, proportional, out;
    int64_t upper = (int64_t)p->OutMax * 32768;
    int64_t lower = (int64_t)p->OutMin * 32768;

    if (err > INT32_MAX) err = INT32_MAX;
    if (err < INT32_MIN) err = INT32_MIN;
    p->Err = (s32)err;
    proportional = (int64_t)p->KpQ15 * p->Err;
    integral = (int64_t)p->IntegrateQ15 + (int64_t)p->KiQ15 * p->Err;
    if (integral > upper) integral = upper;
    if (integral < lower) integral = lower;

    /* Stop integration into saturation, but allow the opposite error to unwind. */
    out = proportional + integral;
    if (!((out > upper && p->Err > 0) || (out < lower && p->Err < 0)))
        p->IntegrateQ15 = (s32)integral;

    out = (proportional + p->IntegrateQ15) >> 15;
    if (out > p->OutMax) out = p->OutMax;
    if (out < p->OutMin) out = p->OutMin;
    p->Out = (s32)out;
}

#endif


