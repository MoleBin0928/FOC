#include "speed.h"
#include "param.h"
#include <string.h>

static inline u32 Speed_FloatBits(float v)
{
    u32 bits;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

static void Speed_PLL_UpdateGains(Speed_PLL_Struct *s)
{
    const float kp = s->Kp;
    const float ki = s->Ki;
    const float ts = s->Ts;

    s->KpTs = kp * ts;
    s->KiTs = ki * ts;
    s->KpApplied = kp;
    s->KiApplied = ki;
    s->TsApplied = ts;
    s->GainValid = 1U;
}

static void Speed_Ramp_UpdateSteps(Speed_Ramp_Struct *p)
{
    const float accel = p->Accel;
    const float decel = p->Decel;
    const float ts = p->Ts;

    p->AccelStep = accel * ts;
    p->DecelStep = decel * ts;
    p->AccelApplied = accel;
    p->DecelApplied = decel;
    p->TsApplied = ts;
    p->StepValid = 1U;
}

void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s)
{
    u32 mech_raw;
    float posFbk;
    float posEst;
    float posErr;
    float speedEst;

    mech_raw = (u32)(((s32)p->RawAngle - (s32)p->RawOffest) * p->Enc_Dir) & ENCODER_MASK;
    posFbk = (float)mech_raw * (1.0f / (float)ENCODER_MAX);
    s->PosFbk = posFbk;

    /* PLL首次初始化 */
    if (s->InitFlag == 0U)
    {
        Speed_PLL_UpdateGains(s);
        s->PosEst = posFbk;
        s->PosErr = 0.0f;
        s->SpeedEst = 0.0f;

        s->MechanicalSpeed = 0.0f;
        s->ElectricalSpeed = 0.0f;

        s->InitFlag = 1U;
        return;
    }

    if (s->GainValid == 0U ||
        Speed_FloatBits(s->Kp) != Speed_FloatBits(s->KpApplied) ||
        Speed_FloatBits(s->Ki) != Speed_FloatBits(s->KiApplied) ||
        Speed_FloatBits(s->Ts) != Speed_FloatBits(s->TsApplied))
    {
        Speed_PLL_UpdateGains(s);
    }

    speedEst = s->SpeedEst;

    /* PLL位置预测 */
    posEst = s->PosEst + speedEst * s->Ts;
    /* 计算位置跟踪误差 */
    posErr = posFbk - posEst;
    /* 位置误差跨零处理 */
    if (posErr > 0.5f)
    {
        posErr -= 1.0f;
    }
    else if (posErr < -0.5f)
    {
        posErr += 1.0f;
    }
    /* 比例修正估算位置、积分修正估算速度（使用预计算 KpTs / KiTs） */
    posEst += s->KpTs * posErr;
    speedEst += s->KiTs * posErr;

    /* 估算位置回绕处理 */
    if (posEst >= 1.0f)
    {
        posEst -= 1.0f;
    }
    else if (posEst < 0.0f)
    {
        posEst += 1.0f;
    }

    s->PosErr = posErr;
    s->PosEst = posEst;
    s->SpeedEst = speedEst;

    /* 机械转速 RPM（电角转速 ElectricalSpeed 非控制用途，改由后台 Motor_Task 换算） */
    s->MechanicalSpeed = speedEst * 60.0f;
}

void Speed_Ramp_Init(Speed_Ramp_Struct *p)
{
    p->Target   = 0.0f;
    p->Out      = 0.0f;
    p->Accel    = (p->Accel > 0.0f) ? p->Accel : 1000.0f;
    p->Decel    = (p->Decel > 0.0f) ? p->Decel : p->Accel;
    p->MaxSpeed = (p->MaxSpeed > 0.0f) ? p->MaxSpeed : 1000.0f;
    p->Ts       = (p->Ts > 0.0f) ? p->Ts : SPEED_TS;
    Speed_Ramp_UpdateSteps(p);
}

float Speed_Ramp_Calc(Speed_Ramp_Struct *p)
{
    float target = p->Target;
    const float out = p->Out;
    const float maxSpeed = p->MaxSpeed;
    u32 targetBits = Speed_FloatBits(target);
    const u32 maxBits = Speed_FloatBits(maxSpeed);
    float delta;
    float step;   // 变化步长
    u32 deltaBits;
    u32 stepBits;

    if (maxBits >= 0x00800000U && maxBits < 0x7F800000U)
    {
        if ((targetBits & 0x7FFFFFFFU) > maxBits)
        {
            target = ((targetBits & 0x80000000U) == 0U) ? maxSpeed : -maxSpeed;
            targetBits = Speed_FloatBits(target);
        }
    }
    else
    {
        if (target > maxSpeed)       target = maxSpeed;
        else if (target < -maxSpeed) target = -maxSpeed;
        targetBits = Speed_FloatBits(target);
    }

    /* 稳态直接返回，零浮点运算 */
    if (targetBits == Speed_FloatBits(out))
    {
        return out;
    }

    delta = target - out;
    if (delta == 0.0f)
    {
        p->Out = target;
        return target;
    }

    if (p->StepValid == 0U ||
        Speed_FloatBits(p->Accel) != Speed_FloatBits(p->AccelApplied) ||
        Speed_FloatBits(p->Decel) != Speed_FloatBits(p->DecelApplied) ||
        Speed_FloatBits(p->Ts) != Speed_FloatBits(p->TsApplied))
    {
        Speed_Ramp_UpdateSteps(p);
    }

    /* 只有向 0 靠近才是减速，其余都是加速 */
    if ((out > 0.0f && delta < 0.0f) || (out < 0.0f && delta > 0.0f))
        step = p->DecelStep;
    else
        step = p->AccelStep;

    deltaBits = Speed_FloatBits(delta);
    stepBits = Speed_FloatBits(step);
    if (stepBits >= 0x00800000U && stepBits < 0x7F800000U)
    {
        if ((deltaBits & 0x7FFFFFFFU) > stepBits)
            p->Out = ((deltaBits & 0x80000000U) == 0U) ? (out + step) : (out - step);
        else
            p->Out = target;
    }
    else
    {
        if (delta > step)       p->Out = out + step;
        else if (delta < -step) p->Out = out - step;
        else                    p->Out = target;
    }

    return p->Out;
}




