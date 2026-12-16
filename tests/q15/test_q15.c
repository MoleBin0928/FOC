#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "Current.h"
#include "foc_drv.h"
#include "pid_drv.h"
#include "math_drv.h"

/* Compile the real loop against a minimal hardware-free system context. */
static struct
{
    Current_Struct Adc;
    FOC_STRUCT Foc;
    PID_Q15_STRUCT D_Pid_Q15, Q_Pid_Q15;
    struct { u16 ElecRaw; } Encoder;
    struct { u16 SpeedCnt; } Motor;
    struct { float MechanicalSpeed; } Speed_PLL;
    PID_STRUCT Speed_Pid;
    float Speed_Ramp;
} sys;
#define SPEED_DIV 4U
static void Speed_Calc_PLL(void *encoder, void *pll) { (void)encoder; (void)pll; }
static float Speed_Ramp_Calc(float *target) { return *target; }
static float AnglePu;
static void Electrical_Angle_Generator(void) { }
#include "../../User/Sensoruse.c"

static void test_current_filter(void)
{
    s32 pos = 0, neg = 0;
    int i, level;
    for (level = 0; level <= 45; ++level)
    {
        for (i = 0; i < 100; ++i)
        {
            s32 a = Current_Filter_Q15(level, &pos);
            s32 b = Current_Filter_Q15(-level, &neg);
            assert(a == -b && pos == -neg);
            if (i == 99) assert(a == level);
        }
    }
    for (i = 0; i < 100; ++i) Current_Filter_Q15(-1, &pos);
    assert(Current_Filter_Q15(-1, &pos) == -1);
    for (i = 0; i < 100; ++i) Current_Filter_Q15(0, &pos);
    assert(Current_Filter_Q15(0, &pos) == 0);
}

static void test_pi(void)
{
    PID_Q15_STRUCT p = {0};
    int i;
    p.KiQ15 = 32768;
    p.OutMax = 2;
    p.OutMin = -2;
    p.Ref = 1;
    for (i = 0; i < 100000; ++i) PID_Control_Q15(&p);
    assert(p.Out == 2 && p.IntegrateQ15 == 65536);
    p.Ref = -1;
    PID_Control_Q15(&p);
    assert(p.Out == 1); /* Must recover immediately from positive saturation. */
    for (i = 0; i < 100000; ++i) PID_Control_Q15(&p);
    assert(p.Out == -2 && p.IntegrateQ15 == -65536);
    p.Ref = 1;
    PID_Control_Q15(&p);
    assert(p.Out == -1);
    p.KpQ15 = 17500;
    p.Ref = INT32_MAX;
    p.Fbk = INT32_MIN;
    PID_Control_Q15(&p);
    assert(p.Err == INT32_MAX && p.Out == p.OutMax);
    p.Ref = INT32_MIN;
    p.Fbk = INT32_MAX;
    PID_Control_Q15(&p);
    assert(p.Err == INT32_MIN && p.Out == p.OutMin);
    PID_Clear_Q15(&p);
    assert(!p.Ref && !p.Fbk && !p.Out && !p.Err && !p.IntegrateQ15);
    assert(p.KpQ15 == 17500 && p.OutMax == 2);
}

static void test_sampling(void)
{
    Current_Struct p = {0};
    int raw, dir;
    p.CurrentFactorQ15 = 26400; /* 3.3/4096 A/count -> mA Q15, exact. */
    p.IuOffset = p.IvOffset = 2048;
    for (dir = -1; dir <= 1; dir += 2)
        for (raw = 0; raw < 4096; ++raw)
        {
            p.CurrentDir = (s8)dir;
            p.IuRaw = raw;
            p.IvRaw = 4095 - raw;
            Calculate_Phase_Current_mA(&p);
            assert(fabs(p.Iu_mA - dir * (raw - 2048) * 3300.0 / 4096.0) < 1.0);
            assert(p.Iu_mA + p.Iv_mA + p.Iw_mA == 0);
        }
}

static void test_transforms(void)
{
    FOC_STRUCT p = {0};
    int angle;
    p.Q15.Iu = 800;
    p.Q15.Iv = -300;
    p.Q15.Ud = 7000;
    p.Q15.Uq = -7000;
    for (angle = 0; angle < 4096; ++angle)
    {
        double a = angle * 6.283185307179586 / 4096.0;
        double ia = 800.0, ib = 200.0 / sqrt(3.0);
        Calculate_Sin_Cos_Q15((u16)angle, &p.Q15.SinVal, &p.Q15.CosVal);
        assert(fabs(p.Q15.SinVal / 32768.0 - sin(a)) < 0.0001);
        assert(fabs(p.Q15.CosVal / 32768.0 - cos(a)) < 0.0001);
        Clark_Transform_Q15(&p);
        Park_Transform_Q15(&p);
        IPark_Transform_Q15(&p);
        assert(fabs(p.Q15.Id - (ia*cos(a) + ib*sin(a))) < 3.0);
        assert(fabs(p.Q15.Iq - (-ia*sin(a) + ib*cos(a))) < 3.0);
        assert(fabs(p.Q15.Ualpha - (7000*cos(a) + 7000*sin(a))) < 3.0);
        assert(fabs(p.Q15.Ubeta - (-7000*cos(a) + 7000*sin(a))) < 3.0);
    }
}

static void test_svpwm(void)
{
    FOC_STRUCT p = {0}, ref = {0};
    int angle, amplitude, max_error = 0;
    p.PwmCycle = ref.PwmCycle = 3598;
    ref.PwmLimit = 3058;
    ref.Ubus = 12.0f;
    SVPWM_UpdateGains(&ref);
    p.Q15.HalfCycle = 1799;
    p.Q15.HalfLimit = 1529;
    p.Q15.AlphaGainQ15 = 7369;
    p.Q15.BetaGainQ15 = 4254;
    for (amplitude = 0; amplitude <= 9800; amplitude += 100)
        for (angle = 0; angle < 4096; angle += 7)
        {
            u16 lo, hi;
            int errors[3], i;
            double a = angle * 6.283185307179586 / 4096.0;
            p.Q15.Ualpha = (s32)(amplitude * cos(a));
            p.Q15.Ubeta = (s32)(amplitude * sin(a));
            ref.Ualpha = p.Q15.Ualpha * 0.001f;
            ref.Ubeta = p.Q15.Ubeta * 0.001f;
            Calculate_SVPWM_Q15(&p);
            Calculate_SVPWM(&ref);
            lo = hi = p.DutyCycleA;
            if (p.DutyCycleB < lo) lo = p.DutyCycleB;
            if (p.DutyCycleC < lo) lo = p.DutyCycleC;
            if (p.DutyCycleB > hi) hi = p.DutyCycleB;
            if (p.DutyCycleC > hi) hi = p.DutyCycleC;
            assert(hi <= 1799 && hi - lo <= 1529);
            assert(lo + hi >= 1798 && lo + hi <= 1799);
            errors[0] = (int)p.DutyCycleA - ref.DutyCycleA;
            errors[1] = (int)p.DutyCycleB - ref.DutyCycleB;
            errors[2] = (int)p.DutyCycleC - ref.DutyCycleC;
            for (i = 0; i < 3; ++i)
            {
                int e = errors[i] < 0 ? -errors[i] : errors[i];
                if (e > max_error) max_error = e;
                assert(e <= 4);
            }
        }
    p.Q15.AlphaGainQ15 = 0;
    Calculate_SVPWM_Q15(&p);
    assert(p.DutyCycleA == 899 && p.DutyCycleB == 899 && p.DutyCycleC == 899);
    printf("SVPWM: 58014 vectors, maximum difference from float = %d ticks\n", max_error);
}

static void test_current_loop(void)
{
    int i;
    memset(&sys, 0, sizeof(sys));
    sys.Foc.PwmCycle = 3598;
    sys.Foc.Q15.HalfCycle = 1799;
    sys.Foc.Q15.HalfLimit = 1529;
    sys.Foc.Q15.AlphaGainQ15 = 7369;
    sys.Foc.Q15.BetaGainQ15 = 4254;
    sys.D_Pid_Q15.KpQ15 = sys.Q_Pid_Q15.KpQ15 = 17501;
    sys.D_Pid_Q15.KiQ15 = sys.Q_Pid_Q15.KiQ15 = 6022;
    sys.D_Pid_Q15.OutMax = sys.Q_Pid_Q15.OutMax = 7000;
    sys.D_Pid_Q15.OutMin = sys.Q_Pid_Q15.OutMin = -7000;
    for (i = 0; i < 4096; ++i)
    {
        sys.Encoder.ElecRaw = (u16)(i * 4);
        Current_Close_Loop();
        assert(sys.Foc.Q15.Id == 0 && sys.Foc.Q15.Iq == 0);
        assert(sys.Foc.DutyCycleA == 899 && sys.Foc.DutyCycleB == 899 && sys.Foc.DutyCycleC == 899);
    }
    sys.Encoder.ElecRaw = 0;
    sys.Q_Pid_Q15.Ref = 100;
    Current_Close_Loop();
    assert(sys.Foc.Q15.Ud == 0 && sys.Foc.Q15.Uq > 0);
    for (i = 0; i < 2000; ++i) Current_Close_Loop();
    assert(sys.Foc.Q15.Uq > 6900 && sys.Foc.Q15.Uq <= 7000);
    sys.Q_Pid_Q15.Ref = -100;
    for (i = 0; i < 2000; ++i) Current_Close_Loop();
    assert(sys.Foc.Q15.Uq < -6900 && sys.Foc.Q15.Uq >= -7000);
}

int main(void)
{
    test_pi();
    test_current_filter();
    test_sampling();
    test_transforms();
    test_svpwm();
    test_current_loop();
    puts("Q15 tests passed: PI saturation/recovery, ADC units, all angles, SVPWM limits.");
    return 0;
}
