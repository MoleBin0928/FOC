#include "speed.h"
#include "param.h"

void Speed_Calculate(Encoder_Struct *p, Speed_Struct *s)
{
    /* 首次采样初始化 */
    if (s->InitFlag == 0U)
    {
        s->RawAngleLast = p->RawAngle;
        s->InitFlag = 1U;
        return;
    }

    /* 计算编码器位置变化量 */
    s->RawAngleChange = (s32)p->RawAngle - (s32)s->RawAngleLast;

    /* 编码器跨零处理 */
    if (s->RawAngleChange > (s32)(ENCODER_MAX / 2U))
    {
        s->RawAngleChange -= (s32)ENCODER_MAX;
    }
    else if (s->RawAngleChange < -(s32)(ENCODER_MAX / 2U))
    {
        s->RawAngleChange += (s32)ENCODER_MAX;
    }

    /* 更新上次编码器位置 */
    s->RawAngleLast = p->RawAngle;

    /* 计算机械转速 */
    s->MechanicalSpeed = s->RawAngleChange * SPEED_FACTOR;

    /* 计算电角转速 */
    s->ElectricalSpeed = s->MechanicalSpeed * Pole_Pairs;
}

void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s)
{
	    u32 mech_raw;

    mech_raw = (u32)(((s32)p->RawAngle - (s32)p->RawOffest) * p->Enc_Dir) & ENCODER_MASK;
    s->PosFbk = (float)mech_raw * (1.0f / (float)ENCODER_MAX);
    /* PLL首次初始化 */
    if (s->InitFlag == 0U)
    {
        s->PosEst = s->PosFbk;
        s->PosErr = 0.0f;
        s->SpeedEst = 0.0f;

        s->MechanicalSpeed = 0.0f;
        s->ElectricalSpeed = 0.0f;

        s->InitFlag = 1U;
        return;
    }

    /* PLL位置预测 */
    s->PosEst = s->PosEst + s->SpeedEst * s->Ts;
    /* 计算位置跟踪误差 */
    s->PosErr = s->PosFbk - s->PosEst;
    /* 位置误差跨零处理 */
    if (s->PosErr > 0.5f)
    {
        s->PosErr -= 1.0f;
    }
    else if (s->PosErr < -0.5f)
    {
        s->PosErr += 1.0f;
    }
    /* 比例修正估算位置 */
    s->PosEst += s->Kp * s->PosErr * s->Ts;
    /* 积分修正估算速度 */
    s->SpeedEst += s->Ki * s->PosErr * s->Ts;

    /* 估算位置回绕处理 */
    if (s->PosEst >= 1.0f)
    {
        s->PosEst -= 1.0f;
    }
    else if (s->PosEst < 0.0f)
    {
        s->PosEst += 1.0f;
    }

    /* 机械转速 RPM */
    s->MechanicalSpeed = s->SpeedEst * 60.0f;

    /* 电角转速 eRPM */
    s->ElectricalSpeed = s->MechanicalSpeed * Pole_Pairs;
}

void Speed_Ramp_Init(Speed_Ramp_Struct *p)
{
    p->Target   = 0.0f;
    p->Out      = 0.0f;
    p->Accel    = (p->Accel > 0.0f) ? p->Accel : 1000.0f;
    p->Decel    = (p->Decel > 0.0f) ? p->Decel : p->Accel;
    p->MaxSpeed = (p->MaxSpeed > 0.0f) ? p->MaxSpeed : 1000.0f;
    p->Ts       = (p->Ts > 0.0f) ? p->Ts : SPEED_TS;
}

float Speed_Ramp_Calc(Speed_Ramp_Struct *p)
{
    float target = p->Target;
    float delta;
    float step;   //变化步长

    if (target > p->MaxSpeed)       target = p->MaxSpeed;
    else if (target < -p->MaxSpeed) target = -p->MaxSpeed;

    delta = target - p->Out;

    /* 只有向 0 靠近才是减速，其余都是加速 */
    if ((p->Out > 0.0f && delta < 0.0f) || (p->Out < 0.0f && delta > 0.0f))
        step = p->Decel * p->Ts;
    else
        step = p->Accel * p->Ts;

    if (delta > step)       p->Out += step;
    else if (delta < -step) p->Out -= step;
    else                    p->Out = target;

    return p->Out;
}




