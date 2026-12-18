#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "Current.h"
#include "foc_drv.h"
#include "pid_drv.h"
#include "math_drv.h"
#include "Sensoruse.h"
#include "SMO.h"
#include "motor_identify.h"
#include "usart.h"
#define MOTOR_CURRENT 1U
#define MOTOR_SPEED 2U
#define MOTOR_POSITION 3U
#define MOTOR_RUN 4U
#define MOTOR_ERR_NONE 0U
typedef struct { float Target, Out; } MockRamp;

/* Compile the real loop against a minimal hardware-free system context. */
static struct
{
    Current_Struct Adc;
    FOC_STRUCT Foc;
    PID_Q15_STRUCT D_Pid_Q15, Q_Pid_Q15;
    struct { u16 ElecRaw; s32 TotalCount; float TotalAngleDeg; } Encoder;
    struct {
        u16 SpeedCnt, PosCnt;
        u8 PosRefReady, Mode, State, Enable, Error, PolePairs;
        float Rs, Ls, Flux;
    } Motor;
    Identify_Struct Identify;
    Flux_Identify_Struct Flux_Identify;
    SpeedGainSchedule Speed_Gains;
    SpeedComp Speed_Comp;
    SMO_STRUCT Smo;
    PLL_STRUCT Smo_PLL;
    struct { float MechanicalSpeed, Speedlpf, Speedlpf_factor; } Speed_PLL;
    PID_STRUCT Speed_Pid, POS_Pid;
    MockRamp Speed_Ramp;
} sys;
#define Two_PI 6.28318530718f
#define INV_SQRT3 0.577350269f
#define POS_DIV 20U
#define ENCODER_DEG_PER_COUNT (360.0f / 16384.0f)
static void Speed_Calc_PLL(void *encoder, void *pll) { (void)encoder; (void)pll; }
static float Speed_Ramp_Calc(MockRamp *ramp) { return ramp->Target; }
static float AnglePu;
static void Electrical_Angle_Generator(void) { }
#include "../../User/Sensoruse.c"
#include "../../User/Usart_can.c"
#define CURRENT_TS (1.0f / 20000.0f)
static void Motor_CurrentPid_Update(float rs, float ls) { (void)rs; (void)ls; }
#include "../../User/motor_identify.c"
#define CURRENT_FREQ_HZ 20000U
#define PI 3.14159265359f
#include "../../User/SMO.c"
#include "reference_smo_q15.h"

static void flux_step(void)
{
    mockTick += FLUX_PERIOD_MS;
    Flux_Identify_Task();
}

static void test_flux(void)
{
    Flux_Identify_Struct *f = &sys.Flux_Identify;
    unsigned i;
    float expected;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    Flux_Identify_Reset();
    sys.Motor.Rs = 5.5f;
    sys.Motor.Ls = 0.00062f;
    sys.Motor.Flux = 0.001f;
    sys.Motor.PolePairs = 7;
    sys.Motor.Mode = MOTOR_SPEED;
    sys.Motor.Enable = 1;
    sys.Foc.Ubus = 12.0f;
    sys.Foc.Q15.HalfCycle = 1799;
    sys.Foc.Q15.HalfLimit = 1529;
    sys.D_Pid_Q15.OutMax = sys.Q_Pid_Q15.OutMax = 7000;
    sys.D_Pid_Q15.OutMin = sys.Q_Pid_Q15.OutMin = -7000;
    sys.Foc.Q15.Uq = 2450;
    sys.Foc.Q15.IqLPF = 100;
    sys.Foc.Q15.IdLPF = 20;
    flux_step();
    assert(f->Status == FLUX_IDLE);
    mockTick = UINT32_MAX - 1U;
    f->Enable = 1;
    Flux_Identify_Task();
    flux_step();
    assert(f->Status == FLUX_WAIT_RUN && mockTick == 0U);
    sys.Motor.State = MOTOR_RUN;
    flux_step();
    assert(f->Status == FLUX_WAIT_SPEED && f->SampleCnt == 0);
    sys.Speed_PLL.MechanicalSpeed = sys.Speed_Pid.Ref = sys.Speed_Ramp.Out = 1000.0f;
    sys.Speed_Ramp.Target = 1200.0f;
    flux_step();
    assert(f->Status == FLUX_WAIT_SPEED);
    sys.Speed_Ramp.Target = 1000.0f;
    sys.Speed_PLL.MechanicalSpeed = 1011.0f;
    flux_step();
    assert(f->Status == FLUX_WAIT_SPEED);
    sys.Speed_PLL.MechanicalSpeed = 1000.0f;
    mockIrq = 1;
    flux_step();
    assert(mockIrq == 1 && f->WaitCnt == 1 && f->Status == FLUX_SETTLING);
    mockIrq = 0;
    Flux_Identify_Task();
    assert(f->WaitCnt == 1);
    for (i = 1; i < FLUX_SETTLE_TICKS; ++i) flux_step();
    assert(f->SampleCnt == 0);
    flux_step();
    assert(f->SampleCnt == 1 && f->Status == FLUX_SAMPLING);
    assert(f->VoltageLimit > 5.58f && f->VoltageLimit < 5.60f);
    sys.Foc.Q15.Ud = 5100; /* Each axis is inside the limit, vector is outside. */
    flux_step();
    assert(f->Status == FLUX_VOLT_LIMIT && f->WaitCnt == 0 &&
           f->SampleCnt == 0 && f->FluxSum == 0.0f);
    sys.Foc.Q15.Ud = 0;
    sys.Q_Pid_Q15.OutMax = 2450;
    flux_step();
    assert(f->Status == FLUX_VOLT_LIMIT);
    sys.Q_Pid_Q15.OutMax = 7000;
    flux_step();
    sys.Foc.Q15.IqLPF = 200;
    flux_step();
    assert(f->Status == FLUX_WAIT_CURRENT);
    sys.Foc.Q15.IqLPF = 100;
    flux_step();
    flux_step();
    mockTick += FLUX_PERIOD_MS;
    flux_step();
    assert(f->WaitCnt == 1);
    sys.Motor.Mode = MOTOR_POSITION;
    flux_step();
    assert(f->Status == FLUX_WAIT_RUN && f->WaitCnt == 0);
    sys.Motor.Mode = MOTOR_SPEED;
    flux_step();
    f->Enable = 0;
    Flux_Identify_Task();
    assert(f->Status == FLUX_IDLE && !f->WaitCnt);

    expected = (2.45f - 5.5f * 0.1f) / 733.038286f - 0.00062f * 0.02f;
    for (int sign = 1; sign >= -1; sign -= 2)
    {
        sys.Speed_Ramp.Target = sys.Speed_Ramp.Out = sys.Speed_Pid.Ref =
            sys.Speed_PLL.MechanicalSpeed = 1000.0f * (float)sign;
        sys.Foc.Q15.Uq = 2450 * sign;
        sys.Foc.Q15.IqLPF = 100 * sign;
        f->Enable = 1;
        Flux_Identify_Task();
        assert(!f->EndFlag && !f->SampleCnt);
        for (i = 0; i < FLUX_SETTLE_TICKS + FLUX_SAMPLE_TICKS; ++i) flux_step();
        assert(f->EndFlag && !f->Enable && f->Status == FLUX_DONE);
        assert(fabsf(f->FluxAvg - expected) < 1e-7f && sys.Motor.Flux == 0.001f);
        flux_step();
        assert(f->SampleCnt == FLUX_SAMPLE_TICKS && f->EndFlag && !mockIrq);
    }
    /* At the minimum command, cross 500 every few samples for the entire
     * settling and acquisition window. Scale Uq-Rs*Iq with the actual rpm. */
    expected = 1.0f / 366.519143f - 0.00062f * 0.02f;
    for (int sign = 1; sign >= -1; sign -= 2)
    {
        static const int rpm[] = {490, 498, 510, 502};
        f->Enable = 1U;
        Flux_Identify_Task();
        assert(!f->SpeedRejects && f->LastSpeedErrorRPM == 0.0f);
        sys.Speed_Ramp.Target = sys.Speed_Ramp.Out = sys.Speed_Pid.Ref = 499.0f * (float)sign;
        sys.Speed_PLL.MechanicalSpeed = 501.0f * (float)sign;
        flux_step();
        assert(f->Status == FLUX_WAIT_SPEED && !f->SpeedRejects);
        sys.Speed_Ramp.Target = sys.Speed_Ramp.Out = sys.Speed_Pid.Ref = 500.0f * (float)sign;
        sys.Foc.Q15.IqLPF = 100 * sign;
        sys.Foc.Q15.Uq = 1500 * sign;
        for (i = 0; i <= FLUX_SETTLE_TICKS; ++i) flux_step();
        assert(f->SampleCnt == 1U && f->Status == FLUX_SAMPLING);
        sys.Speed_PLL.MechanicalSpeed = 489.0f * (float)sign;
        flux_step();
        assert(f->Status == FLUX_WAIT_SPEED && !f->WaitCnt && !f->SampleCnt);
        assert(f->SpeedRejects == 1U && f->LastSpeedErrorRPM == 11.0f * (float)sign);
        sys.Speed_PLL.MechanicalSpeed = 511.0f * (float)sign;
        flux_step();
        assert(f->SpeedRejects == 2U && f->LastSpeedErrorRPM == -11.0f * (float)sign);
        for (i = 0; i < FLUX_SETTLE_TICKS + FLUX_SAMPLE_TICKS; ++i)
        {
            int n = rpm[i % 4U];
            sys.Speed_PLL.MechanicalSpeed = (float)(sign * n);
            sys.Foc.Q15.Uq = sign * (550 + n * 2);
            flux_step();
        }
        assert(f->Status == FLUX_DONE && f->EndFlag && !f->Enable);
        assert(f->SpeedRejects == 2U && f->SampleCnt == 256U);
        assert(fabsf(f->FluxAvg - expected) < 1e-7f && sys.Motor.Flux == 0.001f);
    }
    puts("PASS: flux +/-500 RPM, 490..510 accepted, 489/511 reset, 499 command rejected.");
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    mockTick = 0;
    puts("PASS: flux timing, settling, voltage limits, cancellation and both directions.");
}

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
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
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

static void test_speed_pi(void)
{
    PID_STRUCT *pi = &sys.Speed_Pid;
    PID_STRUCT baseline;
    int i;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    pi->Kp = 0.8f;
    sys.Motor.Mode = MOTOR_SPEED;
    Speed_Gains_Init(&sys.Speed_Gains);
    sys.Speed_Gains.Enable = 0U;
    pi->Ki = 0.002f;
    pi->OutMax = 600.0f;
    pi->OutMin = -600.0f;
    baseline = *pi;
    for (i = 0; i < 20000; ++i)
    {
        baseline.Ref = (float)((i / 250) % 3 - 1) * 800.0f;
        baseline.Fbk = sys.Speed_PLL.MechanicalSpeed = (float)(i % 317 - 158);
        PID_Control(&baseline);
        Speed_Controller(baseline.Ref);
        assert(sys.D_Pid_Q15.Ref == 0);
        assert(sys.Q_Pid_Q15.Ref == (s32)roundf(baseline.Out));
        assert(pi->Integrate == baseline.Integrate);
    }
    puts("PASS: speed PI controller equivalence and limits.");
}

static void test_schedule(void)
{
    static const float rpm[] = {0, 50, 75, 100, 150, 200, 400};
    static const float kp[] = {0.6f, 0.6f, 0.65f, 0.7f, 0.75f, 0.8f, 0.8f};
    int sign, i;
    PID_STRUCT *pi = &sys.Speed_Pid;
    Speed_Gains_Init(&sys.Speed_Gains);
    PID_Clear(pi);
    pi->Integrate = 10.6f;
    for (sign = -1; sign <= 1; sign += 2)
        for (i = 0; i < 7; ++i)
        {
            sys.Speed_PLL.MechanicalSpeed = sign * rpm[i];
            Speed_Controller(sys.Speed_PLL.MechanicalSpeed);
            assert(fabsf(pi->Kp - kp[i]) < 1e-6f);
            assert(fabsf(pi->Ki - kp[i] * 0.0025f) < 1e-7f);
            assert(pi->Integrate == 10.6f && sys.Q_Pid_Q15.Ref == 11);
        }
    sys.Motor.Mode = MOTOR_POSITION;
    sys.Speed_PLL.MechanicalSpeed = 0.0f;
    pi->Integrate = -0.5f;
    Speed_Controller(0.0f);
    assert(pi->Kp == 0.8f && sys.Q_Pid_Q15.Ref == -1);
    sys.Motor.Mode = MOTOR_SPEED;
    puts("PASS: continuous gain schedule, reversal, rounding and fixed position PI.");
}

static void observer_init(void);
static void observe_readonly(void);

static void test_isolation(void)
{
    int i;
    PID_STRUCT expected;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.Mode = MOTOR_SPEED;
    sys.Speed_Ramp.Target = 50.0f;
    Speed_Gains_Init(&sys.Speed_Gains);
    sys.Speed_Pid.OutMax = 600.0f;
    sys.Speed_Pid.OutMin = -600.0f;
    expected = sys.Speed_Pid;
    expected.Ref = 50.0f;
    expected.Kp = 0.6f;
    expected.Ki = 0.0015f;
    sys.Motor.State = MOTOR_RUN;
    sys.Motor.Enable = 1U;
    sys.Motor.PolePairs = 7U;
    sys.Motor.Rs = 5.5f;
    sys.Motor.Ls = 0.00062f;
    sys.Foc.Ubus = 12.0f;
    sys.Foc.Q15.HalfCycle = 1799;
    observer_init();
    assert(sys.Smo.Q15.Ready);
    for (i = 0; i < 20000; ++i)
    {
        int j;
        expected.Fbk = sys.Speed_PLL.MechanicalSpeed = (float)(i % 301 - 100);
        PID_Control(&expected);
        sys.Encoder.TotalCount = i * 3;
        sys.Encoder.ElecRaw = (u16)(i & 16383);
        for (j = 0; j < 4; ++j)
        {
            Speed_Closed_Loop();
            observe_readonly(); // 模拟PWM更新后的回调伴跑
            SMO_SaveVoltage_Q15();
        }
        SMO_Task();
        assert(sys.Speed_Pid.Out == expected.Out);
        assert(sys.Q_Pid_Q15.Ref == (s32)roundf(expected.Out));
    }
    assert(sys.Smo.Enable && sys.Smo.Q15.Ready);
    assert(sys.Smo.Q15.InitFlag);
    sys.Smo.Enable = 0;
    SMO_Observe_Q15();
    SMO_Task();
    assert(!sys.Smo.Q15.InitFlag && !sys.Smo.Valid);
    puts("PASS: 20000 PI ticks unchanged with callback SMO/PLL shadow execution.");
}

static void test_vofa(void)
{
    float data[9];
    sys.Motor.State = MOTOR_RUN;
    mockTick = 4U;
    Usart_Task();
    assert(mockLength == 40U && mockIrq == 0U);
    assert(memcmp(mockFrame + 36, "\x00\x00\x80\x7f", 4) == 0);
    memcpy(data, mockFrame, sizeof(data));
    assert(data[0] == sys.Speed_PLL.MechanicalSpeed && data[1] == 50.0f);
    assert(data[2] == 50.0f - data[0]);
    assert(!data[3] && !data[4] && !data[5] && !data[6] && !data[7] && !data[8]);
    mockTick = 7U;
    Usart_Task();
    assert(mockFrames == 1U);
    sys.Motor.State = 0U;
    mockTick = 8U;
    Usart_Task();
    assert(mockFrames == 2U);
    memcpy(data, mockFrame, sizeof(data));
    assert(!data[3] && !data[7] && !data[8]);
    puts("PASS: VOFA 9 channels, 4 ms, reserved channels zero and stop.");
}

/* Feed the actual Q15 modulator with known U=E+RI+L*dI/dt; check the DMA bytes. */
static void test_bemf(void)
{
    const double dt = 1.0 / SPEED_FREQ_HZ;
    const double omega = 6.283185307179586 * 175.0;
    u32 before = mockFrames;
    int sign, k;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.State = MOTOR_RUN;
    sys.Motor.Mode = MOTOR_SPEED;
    sys.Motor.Enable = 1U;
    sys.Motor.Rs = 5.5f;
    sys.Motor.Ls = 0.00062f;
    sys.Foc.Ubus = 12.0f;
    sys.Foc.Q15.HalfCycle = 1799;
    sys.Foc.Q15.HalfLimit = 1529;
    sys.Foc.Q15.AlphaGainQ15 = 7369;
    sys.Foc.Q15.BetaGainQ15 = 4254;
    VOFA_Bemf.Enable = 1U;
    huart2.gState = 1U;
    Usart_Task();
    assert(!VOFA_Bemf.Active && huart2.Init.BaudRate == 115200U);
    huart2.gState = HAL_UART_STATE_READY;
    Usart_Task();
    assert(VOFA_Bemf.Active && huart2.Init.BaudRate == 115200U);
    for (sign = 1; sign >= -1; sign -= 2)
    {
        Usart_Task();
        for (k = 0; k <= 554; ++k)
        {
            double a = sign * omega * k * dt;
            double v = a + sign * omega * 0.00005;
            double xl = sign * omega * 0.00062 * 200.0;
            sys.Foc.Q15.Ialpha = (s32)lround(200.0 * cos(a));
            sys.Foc.Q15.Ibeta = (s32)lround(200.0 * sin(a));
            sys.Foc.Q15.Ualpha = (s32)lround(3300.0 * cos(v) - xl * sin(v));
            sys.Foc.Q15.Ubeta = (s32)lround(3300.0 * sin(v) + xl * cos(v));
            Calculate_SVPWM_Q15(&sys.Foc);
            VOFA_Bemf_Sample();
            Usart_Task();
            if (k >= 170 && (k - 170) % 128 == 0)
            {
                int j;
                ++before;
                assert(mockFrames == before && mockLength == 256U);
                for (j = 0; j < 16; ++j)
                {
                    float e[3];
                    double t = sign * omega * (k - 25 - 15 * 8 + 8 * j) * dt;
                    memcpy(e, mockFrame + 16 * j, sizeof(e));
                    assert(memcmp(mockFrame + 16 * j + 12, "\x00\x00\x80\x7f", 4) == 0);
                    assert(fabs(e[0] - 2.2 * cos(t)) < 0.08);
                    assert(fabs(e[1] - 2.2 * sin(t)) < 0.08);
                    assert(fabs(e[2] - 2.2 * (1.5 * cos(t) - 0.8660254 * sin(t))) < 0.14);
                }
            }
        }
        VOFA_Bemf_Stop();
        sys.Motor.State = 0;
        Usart_Task();
        assert(!collecting && VOFA_Bemf.Ealpha == 0.0f && !VOFA_Bemf.Dropped);
        sys.Motor.State = MOTOR_RUN;
    }
    /* A 500 Hz component aliases to 125 Hz at 625 frames/s without the FIR. */
    Usart_Task();
    sys.Foc.Q15.Ialpha = sys.Foc.Q15.Ibeta = 0;
    for (k = 0; k < 171; ++k)
    {
        double a = 6.283185307179586 * 500.0 * k * dt;
        sys.Foc.Q15.Ualpha = (s32)lround(2200.0 * cos(a));
        sys.Foc.Q15.Ubeta = (s32)lround(2200.0 * sin(a));
        Calculate_SVPWM_Q15(&sys.Foc);
        VOFA_Bemf_Sample();
        Usart_Task();
    }
    ++before;
    assert(mockFrames == before);
    for (k = 0; k < 16; ++k)
    {
        float e[3];
        memcpy(e, mockFrame + 16 * k, sizeof(e));
        assert(fabsf(e[0]) < 0.04f && fabsf(e[1]) < 0.04f);
    }
    puts("PASS: VOFA 500 Hz, 2.2 V interference suppressed below 40 mV per axis.");
    VOFA_Bemf_Stop();
    Usart_Task();
    for (k = 0; k < 129; ++k) VOFA_Bemf_Sample();
    assert(VOFA_Bemf.Dropped == 1U);
    Usart_Task();
    assert(collecting && !frames && head == tail);
    /* A slow transfer must not overwrite the block still owned by DMA. */
    {
        u8 saved[256];
        u8 owned = block;
        for (k = 0; k < 171; ++k)
        {
            VOFA_Bemf_Sample();
            Usart_Task();
        }
        ++before;
        assert(block != owned && mockFrames == before);
        memcpy(saved, blocks[owned], sizeof(saved));
        huart2.gState = 1U;
        sys.Foc.Q15.Ialpha = -50;
        for (k = 0; k < 130; ++k)
        {
            VOFA_Bemf_Sample();
            Usart_Task();
        }
        assert(frames == BEMF_BATCH && !memcmp(saved, blocks[owned], sizeof(saved)));
        assert(mockFrames == before && VOFA_Bemf.Dropped == 1U);
        huart2.gState = HAL_UART_STATE_READY;
        Usart_Task();
        ++before;
        assert(!frames && mockFrames == before);
    }
    VOFA_Bemf.Enable = 0;
    Usart_Task();
    assert(!VOFA_Bemf.Active && !collecting && huart2.Init.BaudRate == 115200U);
    mockTick += 4U;
    Usart_Task();
    assert(mockLength == 40 && mockFrames == before + 1U);
    puts("PASS: VOFA BEMF forward/reverse 175 Hz, line voltage, DMA framing, overflow and fixed baud.");
}

/* 60 simulated seconds. Hold each DMA busy for actual 8N1 wire time plus
 * 0.4 ms service latency. Periodically stall the foreground for 8 ms. */
static void test_bemf_115200(void)
{
    u32 tick, busyUntil = 0U, sent = mockFrames;
    const u32 duration = 60U * SPEED_FREQ_HZ;
    VOFA_Bemf.Enable = 1U;
    Usart_Task();
    head = tail = UINT32_MAX - 300U;
    Usart_Task();
    for (tick = 0U; tick < duration; ++tick)
    {
        assert(huart2.Init.BaudRate == 115200U);
        huart2.gState = tick < busyUntil ? 1U : HAL_UART_STATE_READY;
        VOFA_Bemf_Sample();
        /* Foreground runs only once per 3 samples, except for 8 ms stalls. */
        if (tick % 3U == 0U && tick % 2000U >= 40U) Usart_Task();
        if (mockFrames != sent)
        {
            u32 bits = (u32)mockLength * 10U;
            assert(mockFrames == sent + 1U && mockLength == 256U && tick >= busyUntil);
            busyUntil = tick + (bits * SPEED_FREQ_HZ + 115199U) / 115200U + 2U;
            ++sent;
        }
    }
    assert(VOFA_Bemf.TxBlocks >= 2342U && VOFA_Bemf.TxBlocks <= 2343U);
    assert(VOFA_Bemf.Dropped == 0U && VOFA_Bemf.TxErrors == 0U);
    printf("PASS: VOFA 115200 / 60 s, blocks=%u, peak queue=%u, dropped=%u.\n",
           VOFA_Bemf.TxBlocks, VOFA_Bemf.PeakQueued, VOFA_Bemf.Dropped);
    VOFA_Bemf.Enable = 0U;
    huart2.gState = HAL_UART_STATE_READY;
    Usart_Task();
}

static void test_speed_comp(void)
{
    SpeedComp *c = &sys.Speed_Comp;
    PID_STRUCT *p = &sys.Speed_Pid;
    int i, n, sign;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.State = MOTOR_RUN;
    sys.Motor.Enable = 1U;
    sys.Motor.Mode = MOTOR_SPEED;
    p->OutMax = 600.0f;
    p->OutMin = -600.0f;
    Speed_Gains_Init(&sys.Speed_Gains);
    for (sign = -1; sign <= 1; sign += 2)
    {
        float ref = sign * 100.0f;
        sys.Speed_Ramp.Target = sys.Speed_PLL.MechanicalSpeed = ref;
        for (n = 7; n <= 12; n += 5)
        {
            SpeedComp_Reset();
            sys.Encoder.TotalCount = 0;
            c->Order = (u8)n;
            c->PhaseDeg = 90;
            c->Amp_mA = 2.0f;
            c->Enable = 1U;
            Speed_Controller(ref);
            assert(c->Active_mA > 0.0f && c->Active_mA < 0.005f);
            for (i = 0; i < 510; ++i) Speed_Controller(ref);
            assert(sys.Q_Pid_Q15.Ref == 2);
            for (i = -16384; i <= 16384; i += 5)
            {
                double expected = 2.0 * cos(6.283185307179586 * i * n / ENCODER_MAX);
                sys.Encoder.TotalCount = i;
                Speed_Controller(ref);
                assert(fabs(c->Applied_mA - expected) < 0.004);
                assert(fabs(sys.Q_Pid_Q15.Ref - expected) < 0.504);
            }
            sys.Encoder.TotalCount = 0;
            c->PhaseDeg = -90;
            Speed_Controller(ref);
            assert(c->Applied_mA > 1.9f);
            for (i = 0; i < 1010; ++i) Speed_Controller(ref);
            assert(sys.Q_Pid_Q15.Ref == -2);
            c->Enable = 0U;
            Speed_Controller(ref);
            assert(sys.Q_Pid_Q15.Ref == 0 && !c->ActiveOrder && c->Applied_mA == 0);
        }
    }
    for (sign = -1; sign <= 1; sign += 2)
    {
        c->PhaseDeg = 90 * sign;
        c->Amp_mA = 10.0f;
        c->Enable = 1U;
        for (i = 0; i < 2600; ++i) Speed_Controller(100.0f);
        p->Integrate = sign * 595.0f;
        sys.Speed_PLL.MechanicalSpeed = 100.0f - sign * 2.0f;
        Speed_Controller(100.0f);
        assert(sys.Q_Pid_Q15.Ref == sign * 600 && p->Integrate == sign * 595.0f);
        PID_Clear(p);
        sys.Speed_PLL.MechanicalSpeed = 100.0f;
        SpeedComp_Reset();
    }
    for (i = 0; i < 10; ++i)
    {
        float ref = 100.0f;
        sys.Motor.Mode = MOTOR_SPEED;
        sys.Motor.Error = 0U;
        sys.Motor.Enable = 1U;
        sys.Speed_Ramp.Target = ref;
        c->Enable = 1U;
        c->Order = 12U;
        c->Amp_mA = 2.0f;
        c->PhaseDeg = 0;
        Speed_Controller(ref);
        assert(c->ActiveOrder == 12U);
        switch (i)
        {
            case 0: sys.Motor.Error = 3U; break;
            case 1: sys.Motor.Enable = 0U; break;
            case 2: sys.Motor.Mode = MOTOR_POSITION; break;
            case 3: sys.Speed_Ramp.Target = 150.0f; break;
            case 4: sys.Speed_Ramp.Target = ref = 150.0f; break;
            case 5: sys.Speed_Ramp.Target = ref = 0.0f; break;
            case 6: c->Order = 0U; break;
            case 7: c->Amp_mA = 11.0f; break;
            case 8: c->Amp_mA = NAN; break;
            case 9: c->PhaseDeg = 361; break;
        }
        sys.Speed_PLL.MechanicalSpeed = ref;
        Speed_Controller(ref);
        assert(!c->Enable && !c->ActiveOrder && c->Applied_mA == 0);
    }
    puts("PASS: 7/12 order feedforward, phase reversal, current limits, reset and lockout.");
}

static void test_position_loop(void)
{
    int i;
    PID_STRUCT expected_speed;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.Mode = MOTOR_POSITION;
    sys.Motor.State = MOTOR_RUN;
    sys.Motor.Enable = 1U;
    Speed_Gains_Init(&sys.Speed_Gains);
    sys.Speed_Comp.Enable = 1U;
    sys.Speed_Comp.Order = 12U;
    sys.Speed_Comp.Amp_mA = 5.0f;
    sys.POS_Pid.Kp = 3.0f;
    sys.POS_Pid.OutMax = 100.0f;
    sys.POS_Pid.OutMin = -100.0f;
    sys.Speed_Pid.Kp = 0.42f;
    sys.Speed_Pid.Ki = 0.001f;
    sys.Speed_Pid.OutMax = 600.0f;
    sys.Speed_Pid.OutMin = -600.0f;
    sys.Encoder.TotalCount = 4096; /* 90 deg */
    for (i = 0; i < 20; ++i) Position_Closed_Loop();
    assert(sys.Motor.PosRefReady == 1U);
    assert(fabsf(sys.POS_Pid.Ref - 90.0f) < 1e-4f);
    assert(fabsf(sys.POS_Pid.Out) < 1e-4f);

    /* Step target to 100 deg: 1 kHz update runs at tick 20, then 5 kHz speed loop uses 30 RPM on tick 22 */
    sys.POS_Pid.Ref = 100.0f;
    sys.Speed_PLL.MechanicalSpeed = 10.0f;
    for (i = 0; i < 20; ++i) Position_Closed_Loop();
    assert(fabsf(sys.POS_Pid.Out - 30.0f) < 1e-4f);
    expected_speed = sys.Speed_Pid;
    expected_speed.Ref = 30.0f;
    expected_speed.Fbk = 10.0f;
    PID_Control(&expected_speed);
    for (i = 0; i < 4; ++i) Position_Closed_Loop();
    assert(sys.Speed_Pid.Kp == 0.42f && sys.Speed_Pid.Ki == 0.001f);
    assert(sys.D_Pid_Q15.Ref == 0);
    assert(sys.Q_Pid_Q15.Ref == (s32)expected_speed.Out);
    puts("PASS: position loop uses direct Speed_Pid without gain schedule or speed comp.");
}

static void observer_init(void)
{
    SMO_Stop();
    sys.Smo.Enable = 1U;
    sys.Smo.Ts = CURRENT_TS;
    sys.Smo.Rs = 5.5f;
    sys.Smo.Ld = 0.00062f;
    sys.Smo.EabForeLPFFactor = 0.1f;
    sys.Smo_PLL.Ts = CURRENT_TS;
    sys.Smo_PLL.Kp = 1200;
    sys.Smo_PLL.Ki = 100;
    sys.Smo_PLL.WeForeLPFFactor = 0.01f;
    sys.Smo_PLL.Dir = -1;
    sys.Smo_PLL.SpeedFactor = 60.0f / (Two_PI * 7);
    SMO_UpdateGains();
}

/* Verify every observer call leaves all controller states and PWM values untouched. */
static void observe_readonly(void)
{
    FOC_STRUCT foc;
    PID_STRUCT speed;
    PID_Q15_STRUCT d, q;
    memcpy(&foc, &sys.Foc, sizeof(foc));
    memcpy(&speed, &sys.Speed_Pid, sizeof(speed));
    memcpy(&d, &sys.D_Pid_Q15, sizeof(d));
    memcpy(&q, &sys.Q_Pid_Q15, sizeof(q));
    SMO_Observe_Q15();
    assert(memcmp(&foc, &sys.Foc, sizeof(foc)) == 0);
    assert(memcmp(&speed, &sys.Speed_Pid, sizeof(speed)) == 0);
    assert(memcmp(&d, &sys.D_Pid_Q15, sizeof(d)) == 0);
    assert(memcmp(&q, &sys.Q_Pid_Q15, sizeof(q)) == 0);
}

/* Feed U=R*I+L*dI/dt+E through the real Q15 modulator and observer glue. */
static void test_observer(double rpm, int encOffset)
{
    double theta = 1.13, speedError = 0, angleError = 0, rawNoise = 0, filteredNoise = 0;
    const double omega = rpm * 7 * 6.283185307179586 / 60.0;
    int i, count = 0;
    float frame[9];
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.State = MOTOR_RUN;
    sys.Motor.Mode = MOTOR_SPEED;
    sys.Motor.Enable = 1;
    sys.Motor.PolePairs = 7;
    sys.Foc.Ubus = 12;
    sys.Foc.Q15.HalfCycle = 1799;
    sys.Foc.Q15.HalfLimit = 1529;
    sys.Foc.Q15.AlphaGainQ15 = 7369;
    sys.Foc.Q15.BetaGainQ15 = 4254;
    sys.Speed_Pid.Ref = (float)rpm;
    observer_init();
    SMO_Task();
    for (i = 0; i < 12000; ++i)
    {
        double c = cos(theta), s = sin(theta);
        double noise = 2 * sin(6.283185307179586 * 900 * i * CURRENT_TS);
        sys.Foc.Q15.Ialpha = (s32)lround(-150 * s + noise);
        sys.Foc.Q15.Ibeta = (s32)lround(150 * c - noise);
        sys.Encoder.ElecRaw = (u16)((lround(theta * ENCODER_MAX / 6.283185307179586) + encOffset) & 16383);
        sys.Speed_PLL.MechanicalSpeed = (float)rpm;
        observe_readonly();
        sys.Foc.Q15.Ualpha = (s32)lround(-(omega * 2.57 + 825) * s - omega * 0.00062 * 150 * c);
        sys.Foc.Q15.Ubeta = (s32)lround((omega * 2.57 + 825) * c - omega * 0.00062 * 150 * s);
        Calculate_SVPWM_Q15(&sys.Foc);
        SMO_SaveVoltage_Q15();
        if ((i & 3) == 3)
        {
            u16 sampledAngle = sys.Encoder.ElecRaw;
            sys.Encoder.ElecRaw ^= 2048U; /* Live angle advances before background execution. */
            SMO_Task();
            assert(sys.Smo_PLL.EncoderAngle == sampledAngle * ENCODER_DEG_PER_COUNT);
            sys.Encoder.ElecRaw = sampledAngle;
        }
        if (i > 8000 && (i & 3) == 3)
        {
            assert(isfinite(sys.Smo_PLL.RawRPM));
            assert(sys.Smo_PLL.AngleError >= -180 && sys.Smo_PLL.AngleError < 180);
            if (fabs(rpm) < 50) assert(!sys.Smo.Valid && !sys.Smo_PLL.FilteredRPM);
            else
            {
                assert(sys.Smo.Valid);
                speedError += sys.Smo_PLL.FilteredRPM - rpm;
                angleError += sys.Smo_PLL.AngleError + encOffset * 360.0/ENCODER_MAX;
                rawNoise += pow(sys.Smo_PLL.RawRPM-rpm,2);
                filteredNoise += pow(sys.Smo_PLL.FilteredRPM-rpm,2);
                ++count;
            }
        }
        theta += omega * CURRENT_TS;
    }
    if (count)
    {
        printf("SMO %.0f RPM offset %d: mean speed error %.2f RPM, raw angle error %.2f deg\n",
               rpm, encOffset, speedError/count, angleError/count);
        assert(fabs(speedError/count) < 3);
        assert(fabs(angleError/count) < 22); /* Uncompensated LPF lag is visible. */
        assert(filteredNoise < rawNoise);
    }
    VOFA_Bemf.Enable = VOFA_Bemf.Active = 0;
    sys.Smo_PLL.RawRPM = 123;
    sys.Smo_PLL.FilteredRPM = 120;
    mockTick += 10;
    Usart_Task();
    assert(mockLength == 40);
    memcpy(frame, mockFrame, sizeof(frame));
    assert(frame[0] == (float)rpm);
    assert(frame[3] == sys.Smo_PLL.EncoderAngle);
    assert(frame[4] == sys.Smo_PLL.EThetaPU*360);
    assert(frame[5] == sys.Smo_PLL.AngleError);
    assert(frame[6] == 123 && frame[7] == 120 && frame[8] == sys.Smo.DisplayValid);
    /* A direction change clears PLL integration, without changing the encoder. */
    sys.Speed_Pid.Ref = (float)-rpm;
    SMO_Observe_Q15();
    SMO_SaveVoltage_Q15();
    SMO_Task();
    assert(!sys.Smo.Valid && !sys.Smo_PLL.IPart);
    SMO_Stop();
    SMO_Task();
    assert(sys.Smo.Enable && !sys.Smo.Valid && sys.Smo.Q15.Ready);
    assert(!sys.Smo.Q15.InitFlag && !sys.Smo_PLL.Q15.IPart);
    sys.Smo.Enable = 0;
    SMO_Observe_Q15();
    assert(!sys.Smo.Valid);

}

static void test_observer_fixed_math(void)
{
    int dir, i;
    memset(&sys, 0, sizeof(sys));
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // Baseline tests use pass-through filtering.
    sys.Motor.PolePairs = 7;
    sys.Foc.Ubus = 12;
    sys.Foc.Q15.HalfCycle = 1799;
    observer_init();
    assert(sys.Smo.Q15.Ready);
    assert(sys.Smo.Q15.Filter == 3277 && sys.Smo_PLL.Q15.Filter == 328);
    assert(sys.Smo_PLL.Q15.Kp == 39322 && sys.Smo_PLL.Q15.Ki == 3277);
    for (dir = -1; dir <= 1; dir += 2)
    {
        SMO_Stop();
        sys.Smo_PLL.Dir = (s8)dir;
        PLL_Calculate_Q15(&sys.Smo_PLL, -1000 * 32768, 0);
        assert(fabs(sys.Smo_PLL.Q15.WeFore / 32768.0 + dir * 1300.0) < 0.1);
        assert(fabs(sys.Smo_PLL.Q15.WeForeLPF / 32768.0 + dir * 13.0) < 0.1);
    }
    /* Integrator keeps sub-rad/s increments. */
    SMO_Stop();
    sys.Smo_PLL.Dir = -1;
    PLL_Calculate_Q15(&sys.Smo_PLL, -32768, 0); /* 1mV -> about 0.1rad/s integral */
    assert(sys.Smo_PLL.Q15.IPart > 3200 && sys.Smo_PLL.Q15.IPart < 3350);
    for (dir = -1; dir <= 1; dir += 2)
    {
        u32 previous, expected;
        SMO_Stop();
        sys.Smo_PLL.Q15.Kp = sys.Smo_PLL.Q15.Ki = 0;
        sys.Smo_PLL.Q15.IPart = dir * 100 * 32768;
        previous = sys.Smo_PLL.Q15.Phase = dir > 0 ? UINT32_MAX - 100U : 100U;
        expected = previous + (u32)(dir * 100 * sys.Smo_PLL.Q15.AngleGain);
        PLL_Calculate_Q15(&sys.Smo_PLL, 0, 0);
        assert(sys.Smo_PLL.Q15.Phase == expected);
    }
    observer_init();
    sys.Smo_PLL.Dir = -1;
    for (i = 0; i < 1000; ++i)
    {
        PLL_Calculate_Q15(&sys.Smo_PLL, INT32_MAX, INT32_MIN);
        assert(sys.Smo_PLL.Q15.IPart >= -SMO_WE_LIMIT && sys.Smo_PLL.Q15.IPart <= SMO_WE_LIMIT);
        assert(sys.Smo_PLL.Q15.WeFore >= -SMO_WE_LIMIT && sys.Smo_PLL.Q15.WeFore <= SMO_WE_LIMIT);
    }
    /* Extreme inputs exercise widening before multiplication. */
    sys.Smo.Q15.Ialpha = INT32_MIN;
    sys.Smo.Q15.Ibeta = INT32_MAX;
    sys.Smo.Q15.Ualpha = INT32_MAX;
    sys.Smo.Q15.Ubeta = INT32_MIN;
    SMO_Calculate_Q15(&sys.Smo);
    assert(sys.Smo.Q15.Ealpha >= -sys.Smo.Q15.Limit && sys.Smo.Q15.Ealpha <= sys.Smo.Q15.Limit);
    assert(sys.Smo.Q15.Ebeta >= -sys.Smo.Q15.Limit && sys.Smo.Q15.Ebeta <= sys.Smo.Q15.Limit);
    sys.Smo.Ld = 0;
    SMO_UpdateGains();
    assert(!sys.Smo.Q15.Ready && !sys.Smo.Valid);
    puts("PASS: fixed SMO/PLL units, sub-unit integration, speed limits, both angle wraps, extreme inputs.");
}

static void test_current_command_filter(void)
{
    int i, sign;
    memset(&sys, 0, sizeof(sys));
    sys.Motor.Mode = MOTOR_SPEED;
    sys.Speed_Gains.KpHigh = 1.0f;
    sys.Speed_Pid.OutMax = 600;
    sys.Speed_Pid.OutMin = -600;
    sys.Speed_PLL.Speedlpf_factor = 0.1f;
    Speed_Controller(100);
    assert(fabsf(sys.Speed_PLL.Speedlpf - 10) < 0.0001f && sys.Q_Pid_Q15.Ref == 10);
    Speed_Controller(100);
    assert(fabsf(sys.Speed_PLL.Speedlpf - 19) < 0.0001f && sys.Q_Pid_Q15.Ref == 19);
    Speed_Controller(-100);
    assert(fabsf(sys.Speed_PLL.Speedlpf - 7.1f) < 0.0001f && sys.Q_Pid_Q15.Ref == 7);
    for (i = 0; i < 200; ++i) Speed_Controller(-100);
    assert(fabsf(sys.Speed_PLL.Speedlpf + 100) < 0.001f && sys.Q_Pid_Q15.Ref == -100);
    sys.Speed_PLL.Speedlpf = 0;
    for (i = 0; i < 30; ++i) Speed_Controller(0.8f);
    assert(sys.Speed_PLL.Speedlpf > 0.7f && sys.Speed_PLL.Speedlpf < 0.8f);
    assert(sys.Q_Pid_Q15.Ref == 1); /* Small float increments survive until output rounding. */
    sys.Speed_PLL.Speedlpf_factor = 1;
    Speed_Controller(-12.6f);
    assert(sys.Speed_PLL.Speedlpf == -12.6f && sys.Q_Pid_Q15.Ref == -13);
    sys.Speed_PLL.Speedlpf_factor = 0.1f;
    for (sign = -1; sign <= 1; sign += 2)
    {
        sys.Speed_PLL.Speedlpf = 0;
        for (i = 0; i < 200; ++i)
        {
            Speed_Controller(sign * 100000.0f);
            assert(fabsf(sys.Speed_PLL.Speedlpf) <= 600);
            assert(sys.Q_Pid_Q15.Ref >= -600 && sys.Q_Pid_Q15.Ref <= 600);
        }
    }
    puts("PASS: current-command LPF step, reversal, fractional accumulation, bypass and limits.");
}

static u32 optimization_random(void)
{
    static u32 state = 0x63781235U;
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
}

/* Compare against the frozen pre-optimization implementation, including saturation. */
static void test_observer_optimization_exact(void)
{
    SMO_STRUCT a, b;
    PLL_STRUCT x, y;
    int i, j, ea, eb;
    memset(&sys, 0, sizeof(sys));
    sys.Motor.PolePairs = 7;
    sys.Foc.Ubus = 12;
    sys.Foc.Q15.HalfCycle = 1799;
    observer_init();
    memcpy(&a, &sys.Smo, sizeof(a));
    memcpy(&b, &sys.Smo, sizeof(b));
    memcpy(&x, &sys.Smo_PLL, sizeof(x));
    memcpy(&y, &sys.Smo_PLL, sizeof(y));

    for (i = 0; i < 200000; ++i)
    {
        u32 hi = optimization_random(), lo = optimization_random();
        int64_t wide = (int64_t)(((uint64_t)(hi & 0x1FFFFFFFU) << 32) | lo);
        s32 state = (s32)optimization_random();
        if (hi & 0x80000000U) wide = -wide;
        assert(SMO_Clamp(wide) == Ref_SMO_Clamp(wide));
        assert(SMO_Round_Q15(wide) == Ref_SMO_Round_Q15(wide));
        assert(PLL_Limit(wide) == Ref_PLL_Limit(wide));
        assert(SMO_StateToMilli(state) == Ref_SMO_Round_Q15(state));

        a.Q15.Ialpha = b.Q15.Ialpha = (s32)optimization_random();
        a.Q15.Ibeta = b.Q15.Ibeta = (s32)optimization_random();
        a.Q15.Ualpha = b.Q15.Ualpha = (s32)optimization_random();
        a.Q15.Ubeta = b.Q15.Ubeta = (s32)optimization_random();
        if ((i & 31) == 0)
        {
            a.Q15.IalphaFore = b.Q15.IalphaFore = (s32)optimization_random();
            a.Q15.IbetaFore = b.Q15.IbetaFore = (s32)optimization_random();
            a.Q15.EalphaLPF = b.Q15.EalphaLPF = (s32)optimization_random();
            a.Q15.EbetaLPF = b.Q15.EbetaLPF = (s32)optimization_random();
        }
        SMO_Calculate_Q15(&a);
        Ref_SMO_Calculate_Q15(&b);
        assert(a.Q15.IalphaFore == b.Q15.IalphaFore && a.Q15.IbetaFore == b.Q15.IbetaFore);
        assert(a.Q15.Ealpha == b.Q15.Ealpha && a.Q15.Ebeta == b.Q15.Ebeta);
        assert(a.Q15.EalphaLPF == b.Q15.EalphaLPF && a.Q15.EbetaLPF == b.Q15.EbetaLPF);

        x.Dir = y.Dir = (s8)optimization_random();
        ea = (s32)optimization_random();
        eb = (s32)optimization_random();
        if ((i & 31) == 0)
        {
            x.Q15.IPart = y.Q15.IPart = (s32)optimization_random();
            x.Q15.WeForeLPF = y.Q15.WeForeLPF = (s32)optimization_random();
            x.Q15.Phase = y.Q15.Phase = optimization_random();
        }
        PLL_Calculate_Q15(&x, ea, eb);
        Ref_PLL_Calculate_Q15(&y, ea, eb);
        assert(x.Q15.Err == y.Q15.Err && x.Q15.IPart == y.Q15.IPart);
        assert(x.Q15.WeFore == y.Q15.WeFore && x.Q15.WeForeLPF == y.Q15.WeForeLPF);
        assert(x.Q15.Phase == y.Q15.Phase && x.Q15.Angle == y.Q15.Angle);
    }
    for (j = -3; j <= 3; ++j)
    {
        int64_t edges[] = {INT32_MIN, INT32_MAX, -(1LL << 46), (1LL << 46),
                           16384, -16384, SMO_WE_LIMIT, -SMO_WE_LIMIT};
        for (i = 0; i < (int)(sizeof(edges)/sizeof(edges[0])); ++i)
        {
            int64_t v = edges[i] + j;
            assert(SMO_Clamp(v) == Ref_SMO_Clamp(v));
            assert(SMO_Round_Q15(v) == Ref_SMO_Round_Q15(v));
            assert(PLL_Limit(v) == Ref_PLL_Limit(v));
        }
    }
    /* Freeze EMF solely to exercise the optimized weak-signal threshold. */
    sys.Smo.Q15.F = sys.Smo.Q15.G = sys.Smo.Q15.Filter = 0;
    sys.Smo.Q15.InitFlag = 1;
    sys.Speed_Pid.Ref = 0;
    sys.Smo_PLL.Dir = -1;
    for (ea = -125; ea <= 125; ++ea)
        for (eb = -125; eb <= 125; ++eb)
        {
            sys.Smo.Q15.EalphaLPF = ea * 32768;
            sys.Smo.Q15.EbetaLPF = eb * 32768;
            SMO_Observe_Q15();
            assert(sys.Smo.Valid == ((int64_t)ea*ea+(int64_t)eb*eb >= 14400));
        }
    puts("PASS: optimized arithmetic bit-exact over 200000 states, rounding boundaries and weak-EMF threshold.");
}

int main(int argc, char **argv)
{
    test_flux();
    test_speed_pi();
    test_schedule();
    test_isolation();
    test_vofa();
    test_bemf();
    test_bemf_115200();
    test_speed_comp();
    test_position_loop();
    test_observer(0,0);
    test_observer(30,0);
    test_observer(-30,0);
    test_observer(500,0);
    test_observer(-500,0);
    test_observer(1500,0);
    test_observer(-1500,0);
    test_observer(500,2048);
    test_observer_fixed_math();
    test_current_command_filter();
    test_observer_optimization_exact();
    if (argc == 2 && strcmp(argv[1], "--speed") == 0) return 0;
    test_pi();
    test_current_filter();
    test_sampling();
    test_transforms();
    test_svpwm();
    test_current_loop();
    puts("Q15 tests passed: PI saturation/recovery, ADC units, all angles, SVPWM limits.");
    return 0;
}
