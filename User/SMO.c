#include "SMO.h"
#include "param.h"
#include "math_drv.h"
#include <limits.h>
#include <math.h>
#include <string.h>

#define SMO_Q15_ONE   32768
static volatile u32 SmoSequence; // 回调更新完成后递增，后台据此读取一致快照
#define SMO_WE_LIMIT  (4096L * 32768L)  // 数值保护，rad/s乘32768

#if defined(__CC_ARM) || defined(_MSC_VER)
#define SMO_INLINE static __forceinline
#else
#define SMO_INLINE static inline
#endif

SMO_INLINE s32 SMO_Clamp(int64_t value)
{
    s32 result = (s32)value;
    if ((s32)(value >> 32) == (result >> 31)) return result;
    return value < 0 ? INT32_MIN : INT32_MAX;
}

SMO_INLINE s32 SMO_Round_Q15(int64_t value)
{
    s32 high;
    value += 16384 + (value >> 63);
    high = (s32)(value >> 32);
    if (high >= 16384) return INT32_MAX;
    if (high < -16384) return INT32_MIN;
    return (s32)(value >> 15);
}

SMO_INLINE s32 PLL_Limit(int64_t value)
{
    s32 result = SMO_Clamp(value);
    if (result > SMO_WE_LIMIT) return SMO_WE_LIMIT;
    if (result < -SMO_WE_LIMIT) return -SMO_WE_LIMIT;
    return result;
}

/* 32位状态转整mA/mV，舍入规则与上面的64位版本一致。 */
SMO_INLINE s32 SMO_StateToMilli(s32 value)
{
    return (value >> 15) +
           (((u32)value & 32767U) >= (16384U + (value < 0)));
}

static void PLL_Clear_Q15(PLL_STRUCT *p)
{
    p->Q15.Err = p->Q15.IPart = 0;
    p->Q15.WeFore = p->Q15.WeForeLPF = 0;
    p->Q15.Phase = 0U;
    p->Q15.Angle = 0U;
}

/* 回调可调用，只清状态，保留预计算系数与使能。 */
void SMO_Stop(void)
{
    volatile SMO_Q15_STRUCT *q = &sys.Smo.Q15;
    sys.Smo.Valid = 0U;
    q->InitFlag = 0U;
    q->Ialpha = q->Ibeta = q->IalphaFore = q->IbetaFore = 0;
    q->Ualpha = q->Ubeta = q->Ealpha = q->Ebeta = 0;
    q->EalphaLPF = q->EbetaLPF = 0;
    PLL_Clear_Q15(&sys.Smo_PLL);
    sys.Smo_PLL.Q15.EncoderAngle = 0;
    sys.Smo_PLL.Q15.AngleError = 0;
    sys.Smo_PLL.Q15.EncoderRPM = 0.0f;
    SmoSequence++;
}

/* 仅在后台执行浮点参数换算，运行中20 kHz计算不做浮点运算。 */
void SMO_UpdateGains(void)
{
    SMO_STRUCT *s = &sys.Smo;
    PLL_STRUCT *p = &sys.Smo_PLL;
    float F, G, gain;
    s->Q15.Ready = 0U;
    SMO_Stop();
    if (!(s->Rs > 0.0f && s->Ld > 0.0f && s->Ts > 0.0f &&
          sys.Foc.Ubus > 0.0f && sys.Foc.Ubus <= 60.0f) ||
        !sys.Motor.PolePairs || sys.Foc.Q15.HalfCycle <= 0 ||
        !(s->EabForeLPFFactor > 0.0f && s->EabForeLPFFactor <= 1.0f) ||
        !(p->WeForeLPFFactor > 0.0f && p->WeForeLPFFactor <= 1.0f) ||
        !(p->Ts > 0.0f && p->Ts <= 0.00005f) ||
        !(p->Kp >= 0.0f && p->Kp <= 2000.0f && p->Ki >= 0.0f && p->Ki <= 2000.0f))
        return;

    G = s->Ts / s->Ld;
    F = 1.0f - s->Rs * G;
    if (!(F > -1.0f && F < 1.0f && G < 64.0f)) return;
    s->Gain = sys.Foc.Ubus * INV_SQRT3;
    s->Q15.F = (s32)(F * 32768.0f + (F < 0.0f ? -0.5f : 0.5f));
    s->Q15.G = (s32)(G * 32768.0f + 0.5f);
    s->Q15.Gain = (s32)(s->Gain * 32768.0f + 0.5f); // V/A等于mV/mA
    s->Q15.Limit = (s32)(s->Gain * 1000.0f * 32768.0f + 0.5f);
    s->Q15.Filter = (s32)(s->EabForeLPFFactor * 32768.0f + 0.5f);
    gain = sys.Foc.Ubus * 1000.0f * 32768.0f / sys.Foc.Q15.HalfCycle;
    s->Q15.AlphaGain = (s32)(gain / 3.0f + 0.5f);
    s->Q15.BetaGain = (s32)(gain * INV_SQRT3 + 0.5f);

    p->Q15.Kp = (s32)(p->Kp * (32768.0f / 1000.0f) + 0.5f);
    p->Q15.Ki = (s32)(p->Ki * (32768.0f / 1000.0f) + 0.5f);
    p->Q15.Filter = (s32)(p->WeForeLPFFactor * 32768.0f + 0.5f);
    p->Q15.AngleGain = (s32)(p->Ts * (4294967296.0f / Two_PI) + 0.5f);
    p->SpeedFactor = 60.0f / (Two_PI * sys.Motor.PolePairs);
    s->UbusApplied = sys.Foc.Ubus;
    s->HalfCycleApplied = sys.Foc.Q15.HalfCycle;
    s->Q15.Ready = 1U;
}

/* mA、mV均保留15位小数，避免滤波小信号和预测误差被截掉。 */
void SMO_Calculate_Q15(SMO_STRUCT *p)
{
    volatile SMO_Q15_STRUCT *q = &p->Q15;
    const s32 f = q->F, g = q->G, gain = q->Gain;
    const s32 limit = q->Limit, filter = q->Filter;
    const s32 oldEa = q->EalphaLPF, oldEb = q->EbetaLPF;
    s32 ia, ib, Za, Zb;

    /* 同一回调内参数不变，用局部值避免反复读取volatile状态。 */
    ia = SMO_Round_Q15((int64_t)f * q->IalphaFore +
                       (int64_t)g * ((int64_t)q->Ualpha - oldEa));
    ib = SMO_Round_Q15((int64_t)f * q->IbetaFore +
                       (int64_t)g * ((int64_t)q->Ubeta - oldEb));
    Za = SMO_Round_Q15((int64_t)SMO_Clamp((int64_t)ia - (int64_t)q->Ialpha * 32768) * gain);
    Zb = SMO_Round_Q15((int64_t)SMO_Clamp((int64_t)ib - (int64_t)q->Ibeta * 32768) * gain);
    if (Za > limit) Za = limit;
    if (Za < -limit) Za = -limit;
    if (Zb > limit) Zb = limit;
    if (Zb < -limit) Zb = -limit;

    q->IalphaFore = ia;
    q->IbetaFore = ib;
    q->Ealpha = Za;
    q->Ebeta = Zb;
    q->EalphaLPF = oldEa + SMO_Round_Q15(((int64_t)Za - oldEa) * filter);
    q->EbetaLPF = oldEb + SMO_Round_Q15(((int64_t)Zb - oldEb) * filter);
}

void PLL_Calculate_Q15(PLL_STRUCT *p, s32 Ealpha, s32 Ebeta)
{
    s16 SinVal, CosVal;
    volatile PLL_Q15_STRUCT *q = &p->Q15;
    const u32 phase = q->Phase;
    s32 err, integral, speed, filtered;
    Calculate_Sin_Cos_Q15((u16)(phase >> 20), &SinVal, &CosVal);

    err = SMO_Round_Q15(((int64_t)Ealpha * CosVal +
                         (int64_t)Ebeta * SinVal) * p->Dir);
    integral = PLL_Limit((int64_t)q->IPart +
                         SMO_Round_Q15((int64_t)q->Ki * err));
    speed = PLL_Limit((int64_t)integral +
                      SMO_Round_Q15((int64_t)q->Kp * err));
    filtered = q->WeForeLPF;
    filtered += SMO_Round_Q15(((int64_t)speed - filtered) * q->Filter);

    q->Err = err;
    q->IPart = integral;
    q->WeFore = speed;
    q->WeForeLPF = filtered;
    q->Angle = (u16)(phase >> 18);
    q->Phase = phase + (u32)SMO_Round_Q15((int64_t)speed * q->AngleGain);
}

/* Clarke后执行。方向读取IEEE754符号位，避免回调内浮点比较。 */
void SMO_Observe_Q15(void)
{
    SMO_STRUCT *s = &sys.Smo;
    PLL_STRUCT *p = &sys.Smo_PLL;
    s32 Ea, Eb, error;
    u32 refBits;
    s8 dir = p->Dir;
    if (!s->Enable || !s->Q15.Ready)
    {
        if (s->Q15.InitFlag) SMO_Stop();
        return;
    }

    s->Q15.Ialpha = sys.Foc.Q15.Ialpha;
    s->Q15.Ibeta = sys.Foc.Q15.Ibeta;
    if (!s->Q15.InitFlag)
    {
        s->Q15.IalphaFore = SMO_Clamp((int64_t)s->Q15.Ialpha * 32768);
        s->Q15.IbetaFore = SMO_Clamp((int64_t)s->Q15.Ibeta * 32768);
        s->Q15.InitFlag = 1U;
    }
    SMO_Calculate_Q15(s);

    memcpy(&refBits, &sys.Speed_Pid.Ref, sizeof(refBits));
    if (refBits & 0x7FFFFFFFU) dir = (refBits >> 31) ? 1 : -1;
    Ea = SMO_StateToMilli(s->Q15.EalphaLPF);
    Eb = SMO_StateToMilli(s->Q15.EbetaLPF);
    /* 任一轴达到门限即可通过，其余情况两轴都小于120，32位平方安全。 */
    s->Valid = (Ea >= 120 || Ea <= -120 || Eb >= 120 || Eb <= -120 ||
                Ea * Ea + Eb * Eb >= 120L * 120L);
    if (!s->Valid || dir != p->Dir)
    {
        PLL_Clear_Q15(p);
        s->Valid = 0U;
    }
    else PLL_Calculate_Q15(p, s->Q15.EalphaLPF, s->Q15.EbetaLPF);
    p->Dir = dir;

    p->Q15.EncoderAngle = sys.Encoder.ElecRaw;
    error = (s32)p->Q15.Angle - p->Q15.EncoderAngle;
    if (error >= 8192) error -= 16384;
    if (error < -8192) error += 16384;
    p->Q15.AngleError = (s16)error;
    p->Q15.EncoderRPM = sys.Speed_PLL.MechanicalSpeed; // 只复制，不做浮点运算
}

/* 限幅后的PWM2比较值转换为mV乘32768，留给下一拍。 */
void SMO_SaveVoltage_Q15(void)
{
    if (!sys.Smo.Enable || !sys.Smo.Q15.Ready) return;
    sys.Smo.Q15.Ualpha = SMO_Clamp((int64_t)(sys.Foc.DutyCycleB + sys.Foc.DutyCycleC -
                                  2 * sys.Foc.DutyCycleA) * sys.Smo.Q15.AlphaGain);
    sys.Smo.Q15.Ubeta = SMO_Clamp((int64_t)((s32)sys.Foc.DutyCycleC - sys.Foc.DutyCycleB) *
                                 sys.Smo.Q15.BetaGain);
    SmoSequence++;
}

/* 后台只换算显示单位，SMO和PLL计算已在回调中同拍完成。 */
void SMO_Task(void)
{
    SMO_Q15_STRUCT s;
    PLL_Q15_STRUCT p;
    u32 sequence;
    u8 valid;

    if (sys.Smo.UbusApplied != sys.Foc.Ubus ||
        sys.Smo.HalfCycleApplied != sys.Foc.Q15.HalfCycle)
        SMO_UpdateGains();
    /* 回调可能在复制中途更新状态，版本变化时重读，不屏蔽电流中断。 */
    do
    {
        sequence = SmoSequence;
        s = sys.Smo.Q15;
        p = sys.Smo_PLL.Q15;
        valid = sys.Smo.Valid;
    } while (sequence != SmoSequence);
    sys.Smo.DisplayValid = valid;

    sys.Smo.Ialpha = s.Ialpha * 0.001f;
    sys.Smo.Ibeta = s.Ibeta * 0.001f;
    sys.Smo.IalphaFore = s.IalphaFore * (0.001f / 32768.0f);
    sys.Smo.IbetaFore = s.IbetaFore * (0.001f / 32768.0f);
    sys.Smo.Ualpha = s.Ualpha * (0.001f / 32768.0f);
    sys.Smo.Ubeta = s.Ubeta * (0.001f / 32768.0f);
    sys.Smo.EalphaFore = s.Ealpha * (0.001f / 32768.0f);
    sys.Smo.EbetaFore = s.Ebeta * (0.001f / 32768.0f);
    sys.Smo.EalphaForeLPF = s.EalphaLPF * (0.001f / 32768.0f);
    sys.Smo.EbetaForeLPF = s.EbetaLPF * (0.001f / 32768.0f);
    sys.Smo.EMag = sqrtf(sys.Smo.EalphaForeLPF * sys.Smo.EalphaForeLPF +
                        sys.Smo.EbetaForeLPF * sys.Smo.EbetaForeLPF);
    sys.Smo_PLL.ThetaErr = p.Err * (0.001f / 32768.0f);
    sys.Smo_PLL.IPart = p.IPart * (1.0f / 32768.0f);
    sys.Smo_PLL.WeFore = p.WeFore * (1.0f / 32768.0f);
    sys.Smo_PLL.WeForeLPF = p.WeForeLPF * (1.0f / 32768.0f);
    sys.Smo_PLL.EThetaPU = p.Angle * (1.0f / 16384.0f);
    sys.Smo_PLL.ETheta = sys.Smo_PLL.EThetaPU * Two_PI;
    sys.Smo_PLL.ThetaFore = p.Phase * (Two_PI / 4294967296.0f);
    sys.Smo_PLL.EncoderAngle = p.EncoderAngle * ENCODER_DEG_PER_COUNT;
    sys.Smo_PLL.AngleError = p.AngleError * ENCODER_DEG_PER_COUNT;
    sys.Smo_PLL.RawRPM = sys.Smo_PLL.WeFore * sys.Smo_PLL.SpeedFactor;
    sys.Smo_PLL.FilteredRPM = sys.Smo_PLL.WeForeLPF * sys.Smo_PLL.SpeedFactor;
    sys.Smo_PLL.EncoderRPM = p.EncoderRPM;
}
