#include "Sensoruse.h"
#include "math_drv.h"
#include "Usart_can.h"
#include "param.h"

/* Keep fractional mA in the feedback state. Shift avoids 64-bit software div. */
static inline s32 Current_Filter_Q15(s32 sample_mA, s32 *state)
{
    int64_t delta = (int64_t)sample_mA * 32768 - *state;
    /* 正负方向均按最近值舍入，半格远离零。 */
    int64_t next = *state + ((delta * 3277 + 16384 - (delta < 0)) >> 15);
    if (next > INT32_MAX) next = INT32_MAX;
    if (next < INT32_MIN) next = INT32_MIN;
    *state = (s32)next;
    return (s32)((next + 16384 - (next < 0)) >> 15);
}


/* 电压开环控制 */
void Current_Open_Loop(void)
{
    Electrical_Angle_Generator();
    Calculate_Sin_Cos(AnglePu,&sys.Foc.SinVal,&sys.Foc.CosVal);
    IPark_Transform(&sys.Foc);
    Calculate_SVPWM(&sys.Foc);
}


void Current_Close_Loop(void)
{
    sys.Foc.Q15.Iu = sys.Adc.Iu_mA;
    sys.Foc.Q15.Iv = sys.Adc.Iv_mA;
    sys.Foc.Q15.Iw = sys.Adc.Iw_mA;
    Calculate_Sin_Cos_Q15(sys.Encoder.ElecRaw >> 2,
                          &sys.Foc.Q15.SinVal, &sys.Foc.Q15.CosVal);
    Clark_Transform_Q15(&sys.Foc);
    Park_Transform_Q15(&sys.Foc);
    sys.Foc.Q15.IdLPF = Current_Filter_Q15(sys.Foc.Q15.Id, &sys.Foc.Q15.IdFilterQ15);
    sys.Foc.Q15.IqLPF = Current_Filter_Q15(sys.Foc.Q15.Iq, &sys.Foc.Q15.IqFilterQ15);
    sys.D_Pid_Q15.Fbk = sys.Foc.Q15.IdLPF;
    sys.Q_Pid_Q15.Fbk = sys.Foc.Q15.IqLPF;
    PID_Control_Q15(&sys.D_Pid_Q15);
    PID_Control_Q15(&sys.Q_Pid_Q15);
    sys.Foc.Q15.Ud = sys.D_Pid_Q15.Out;
    sys.Foc.Q15.Uq = sys.Q_Pid_Q15.Out;
    IPark_Transform_Q15(&sys.Foc);
    Calculate_SVPWM_Q15(&sys.Foc);


}

/* 初始试验值。Ki 已包含 5 kHz 采样周期，不重复乘 Ts。 */
void Speed_Gains_Init(SpeedGainSchedule *g)
{
    g->Enable = 1U;
    g->KpLow  = 0.60f; g->KiLow  = 0.00150f;
    g->KpMid  = 0.70f; g->KiMid  = 0.00175f;
    g->KpHigh = 0.80f; g->KiHigh = 0.00200f;
}

static void Speed_SelectGains(float ref)
{
    const SpeedGainSchedule *g = &sys.Speed_Gains;
    PID_STRUCT *pi = &sys.Speed_Pid;
    float rpm = ref < 0.0f ? -ref : ref;
    float t;

    /* 不按带波动的反馈切换参数。位置模式保留原固定 PI。 */
    if (!g->Enable || sys.Motor.Mode != MOTOR_SPEED || rpm >= 200.0f)
    {
        pi->Kp = g->KpHigh;
        pi->Ki = g->KiHigh;
    }
    else if (rpm <= 50.0f)
    {
        pi->Kp = g->KpLow;
        pi->Ki = g->KiLow;
    }
    else if (rpm < 100.0f)
    {
        t = (rpm - 50.0f) * 0.02f;
        pi->Kp = g->KpLow + t * (g->KpMid - g->KpLow);
        pi->Ki = g->KiLow + t * (g->KiMid - g->KiLow);
    }
    else
    {
        t = (rpm - 100.0f) * 0.01f;
        pi->Kp = g->KpMid + t * (g->KpHigh - g->KpMid);
        pi->Ki = g->KiMid + t * (g->KiHigh - g->KiMid);
    }
}

/* 退出后需在稳速点手动重新使能。保留幅值、阶次与相位供对照。 */
void SpeedComp_Reset(void)
{
    SpeedComp *c = &sys.Speed_Comp;
    c->Enable = 0U;
    c->Active_mA = c->Applied_mA = c->LockedRPM = 0.0f;
    c->ActiveOrder = 0U;
    c->ActivePhase = 0;
}

/* 单阶机械角前馈。使用本拍编码器角度。 */
static float SpeedComp_Add(float ref, float prevIntegral)
{
    SpeedComp *c = &sys.Speed_Comp;
    PID_STRUCT *pi = &sys.Speed_Pid;
    const u8 order = c->Order;
    const s32 phase = c->PhaseDeg;
    const float amp = c->Amp_mA;
    const float step = 20.0f * SPEED_TS;  /* 幅值斜坡 20 mA/s */
    float total;
    u32 idx;
    s16 sn, cs;

    if (c->Enable != 1U || sys.Motor.Mode != MOTOR_SPEED ||
        sys.Motor.State != MOTOR_RUN || !sys.Motor.Enable || sys.Motor.Error != MOTOR_ERR_NONE ||
        ref != sys.Speed_Ramp.Target || !((ref >= 20.0f && ref <= 400.0f) ||
                                          (ref <= -20.0f && ref >= -400.0f)) ||
        (c->ActiveOrder && ref != c->LockedRPM) ||
        (order != 7U && order != 12U) || phase < -360 || phase > 360 ||
        !(amp >= 0.0f && amp <= 10.0f))
    {
        SpeedComp_Reset();
        return pi->Out;
    }

    /* 改相位或阶次时先退至零，再以新参数升幅，避免直接反向。 */
    if (c->Active_mA <= step && (phase != c->ActivePhase || order != c->ActiveOrder))
    {
        c->Active_mA = 0.0f;
        c->ActivePhase = phase;
        c->ActiveOrder = order;
        c->LockedRPM = ref;
    }
    if (phase != c->ActivePhase || order != c->ActiveOrder)
        c->Active_mA -= step;
    else if (amp != c->Active_mA)
    {
        /* 到达目标后不再做浮点斜坡运算。 */
        float diff = amp - c->Active_mA;
        if (diff > step) c->Active_mA += step;
        else if (diff < -step) c->Active_mA -= step;
        else c->Active_mA = amp;
    }

    /* 编码器每圈 16384 计数，现有正弦表每圈 4096 点。 */
    idx = (((u32)sys.Encoder.TotalCount & (ENCODER_MAX - 1U)) * c->ActiveOrder) >> 2;
    idx += ((u32)(c->ActivePhase + 360) * 4096U + 180U) / 360U;
    Calculate_Sin_Cos_Q15((u16)(idx & 4095U), &sn, &cs);
    total = pi->Out + c->Active_mA * ((float)sn * (1.0f / 32768.0f));
    if (total > pi->OutMax)
    {
        total = pi->OutMax;
        if (pi->Integrate > prevIntegral) pi->Integrate = prevIntegral;
    }
    else if (total < pi->OutMin)
    {
        total = pi->OutMin;
        if (pi->Integrate < prevIntegral) pi->Integrate = prevIntegral;
    }
    c->Applied_mA = total - pi->Out;
    return total;
}

/* 单个浮点 PI，跨段保留积分，只有交给电流环时才量化为整 mA。 */
void Speed_Ctrl_PI(float ref_rpm)
{
    const float prevIntegral = sys.Speed_Pid.Integrate;
    float out;
    sys.D_Pid_Q15.Ref = 0;
    Speed_SelectGains(ref_rpm);
    sys.Speed_Pid.Ref = ref_rpm;
    sys.Speed_Pid.Fbk = sys.Speed_PLL.MechanicalSpeed;
    PID_Control(&sys.Speed_Pid);
    out = sys.Speed_Pid.Out;
    if (sys.Speed_Comp.Enable || sys.Speed_Comp.ActiveOrder)
        out = SpeedComp_Add(ref_rpm, prevIntegral);
    /* 速度PI输出是电流指令mA，先滤波，最后量化为整数mA。 */
    if (sys.Speed_PLL.Speedlpf_factor < 1.0f)
        sys.Speed_PLL.Speedlpf = out * sys.Speed_PLL.Speedlpf_factor +
                                (1.0f - sys.Speed_PLL.Speedlpf_factor) * sys.Speed_PLL.Speedlpf;
    else
        sys.Speed_PLL.Speedlpf = out;
    out = sys.Speed_PLL.Speedlpf;
    sys.Q_Pid_Q15.Ref = (s32)(out + (out < 0.0f ? -0.5f : 0.5f));
}

static inline void Speed_Controller(float ref_rpm)
{
    Speed_Ctrl_PI(ref_rpm);
}


void Speed_Closed_Loop(void)
{

    sys.Motor.SpeedCnt++;
    if (sys.Motor.SpeedCnt == 1U)
    {
        Speed_Calc_PLL(&sys.Encoder, &sys.Speed_PLL);
    }
    else if (sys.Motor.SpeedCnt == 2U)
    {

        float speedRef = Speed_Ramp_Calc(&sys.Speed_Ramp);
        Speed_Controller(speedRef);
    }
    else if (sys.Motor.SpeedCnt >= SPEED_DIV)
    {
        sys.Motor.SpeedCnt = 0U;
    }
    Current_Close_Loop();
    if (sys.Motor.SpeedCnt == 0U && VOFA_Bemf.Active)
        VOFA_Bemf_Sample();

}


void Position_Closed_Loop(void)
{

    /* 1. 外环：1 kHz 位置环（满 20 拍跑一次） */
    sys.Motor.PosCnt++;
    if (sys.Motor.PosCnt >= POS_DIV)
    {
        sys.Motor.PosCnt = 0U;
        sys.Encoder.TotalAngleDeg = (float)sys.Encoder.TotalCount * ENCODER_DEG_PER_COUNT;

        if (sys.Motor.PosRefReady == 0U)
        {
            sys.POS_Pid.Ref = sys.Encoder.TotalAngleDeg;
            sys.Motor.PosRefReady = 1U;
        }

        sys.POS_Pid.Fbk = sys.Encoder.TotalAngleDeg;
        PID_Control(&sys.POS_Pid);
    }

    /* 2. 中环：5 kHz 速度环（第 1 拍测速，第 2 拍计算电流指令） */
    sys.Motor.SpeedCnt++;
    if (sys.Motor.SpeedCnt == 1U)
    {
        Speed_Calc_PLL(&sys.Encoder, &sys.Speed_PLL);
    }
    else if (sys.Motor.SpeedCnt == 2U)
    {
        sys.Speed_Pid.Fbk = sys.Speed_PLL.MechanicalSpeed;
        sys.Speed_Pid.Ref = sys.POS_Pid.Out;
        PID_Control(&sys.Speed_Pid);

        sys.D_Pid_Q15.Ref = 0;
        sys.Q_Pid_Q15.Ref = (s32)sys.Speed_Pid.Out;
    }
    else if (sys.Motor.SpeedCnt >= SPEED_DIV)
    {
        sys.Motor.SpeedCnt = 0U;
    }

    /* 3. 内环：20 kHz 电流环 */
    Current_Close_Loop();
}


