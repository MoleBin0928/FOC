#include "motor_identify.h"
#include "param.h"
#include <math.h>

#define FLUX_PERIOD_MS        2U      // 主循环调度，不在 ADC 中断内计算
#define FLUX_SETTLE_TICKS     (200U / FLUX_PERIOD_MS)
#define FLUX_MIN_TARGET_RPM   500.0f  // 仅限制给定，实测转速按跟踪误差判断
#define FLUX_SPEED_ERR        10.0f
#define FLUX_CURRENT_ERR_A    0.05f   // Id 偏差及窗口内 Iq 变化的初始阈值
#define FLUX_VOLT_MARGIN      0.95f   // 在线性调制圆内再预留 5%
#define FLUX_SAMPLE_TICKS     256U

#define RS_I1_TARGET_MA       200     // 低电流点目标 200 mA
#define RS_I2_TARGET_MA       400     // 高电流点目标 400 mA（兼做 d 轴吸附）
#define RS_UD_MAX_MV          5000    // 最大允许电压 5 V（防开路）
#define RS_ALIGN_SETTLE_TICKS 8000U   // 20 kHz 下等待 400 ms，让转子吸稳不晃
#define RS_SETTLE_TICKS       4000U   // 20 kHz 下等待 200 ms 稳定
#define RS_SAMPLE_TICKS       256U    // 取 256 帧平均

#define RS_RAMP_TICKS         20U     // 20 kHz 下，每 1 ms 调压一次

/* 电感辨识方法选择：1 = 2 kHz 正弦注入正交解调，0 = 5 kHz 方波注入（每 2 拍翻转） */
#define LS_IDENTIFY_METHOD    0

#define LS_UAMP_MAX_MV        1500    // 注入交流电压幅值上限 1.5 V

#if LS_IDENTIFY_METHOD
/* 正弦注入：20 kHz 下 10 点一周期 = 2 kHz */
#define LS_FREQ_HZ            2000.0f
#define LS_PERIOD_TICKS       10U
#define LS_SETTLE_TICKS       2000U   // 等待 100 ms（200 个周期）进入稳态
#define LS_SAMPLE_TICKS       2000U   // 采集 100 ms（200 个整周期）做正交解调
#define LS_ZOH_ATTEN          0.9836316f  // sinc(2000 / 20000)，补偿 PWM 零阶保持幅值衰减

static const s16 LsSinQ15[LS_PERIOD_TICKS] =
{
    0, 19260, 31163, 31163, 19260, 0, -19260, -31163, -31163, -19260
};

static const s16 LsCosQ15[LS_PERIOD_TICKS] =
{
    32767, 26509, 10126, -10126, -26509, -32767, -26509, -10126, 10126, 26509
};
#else
/* 方波注入：20 kHz 下每 2 拍翻转 = 5 kHz 方波 (+U, +U, -U, -U) */
#define LS_SQ_PERIOD_TICKS    4U
#define LS_SQ_SETTLE_TICKS    1000U   // 等待 50 ms（250 个整周期）进入稳态
#define LS_SQ_SAMPLE_TICKS    2000U   // 采集 100 ms（500 个整周期，每相位 500 拍）
#endif

void Motor_Identify_Reset(void)
{
    sys.Identify.EndFlag    = 0U;
    sys.Identify.ErrFlag    = 0U;
    sys.Identify.WaitCnt    = 0U;
    sys.Identify.Ud_mV      = 0;
    sys.Identify.U1_mV      = 0;
    sys.Identify.U2_mV      = 0;
    sys.Identify.I1_mA      = 0;
    sys.Identify.I2_mA      = 0;
    sys.Identify.CurSum     = 0;
    sys.Identify.LsPhaseIdx = 0U;
    sys.Identify.LsUamp_mV  = 0;
    sys.Identify.LsSinSum   = 0;
    sys.Identify.LsCosSum   = 0;
    sys.Identify.LsSqSum[0] = 0;
    sys.Identify.LsSqSum[1] = 0;
    sys.Identify.LsSqSum[2] = 0;
    sys.Identify.LsSqSum[3] = 0;
    sys.Identify.LsIamp_mA  = 0.0f;
    sys.Identify.Rs         = 0.0f;
    sys.Identify.Ls         = 0.0f;
    sys.Identify.TotalCnt   = 0U;
    sys.Identify.Step       = RS_INIT;
}

void Flux_Identify_Reset(void)
{
    const Flux_Identify_Struct cleared = {0};
    sys.Flux_Identify = cleared;
}

/* 失稳时仅丢弃当前窗口，保持辨识请求，等待条件恢复。 */
static void Flux_RestartWindow(Flux_Identify_Status reason)
{
    Flux_Identify_Struct *f = &sys.Flux_Identify;
    f->WaitCnt = 0U;
    f->SampleCnt = 0U;
    f->Flux = 0.0f;
    f->FluxSum = 0.0f;
    f->Status = reason;
}

static void Flux_Identify_Calculate(void)
{
    Flux_Identify_Struct *f = &sys.Flux_Identify;
    float rpm, target, ramp, ref;
    s32 ud, uq, id, iq;
    u32 mask = __get_PRIMASK();

    /* 只在复制中断共享数据时关中断，所有换算和判断均在临界区外。 */
    __disable_irq();
    if (sys.Motor.State != MOTOR_RUN || sys.Motor.Mode != MOTOR_SPEED ||
        !sys.Motor.Enable || sys.Motor.Error != MOTOR_ERR_NONE)
    {
        __set_PRIMASK(mask);
        Flux_RestartWindow(FLUX_WAIT_RUN);
        return;
    }
    rpm = sys.Speed_PLL.MechanicalSpeed;
    target = sys.Speed_Ramp.Target;
    ramp = sys.Speed_Ramp.Out;
    ref = sys.Speed_Pid.Ref;
    ud = sys.Foc.Q15.Ud;
    uq = sys.Foc.Q15.Uq;
    id = sys.Foc.Q15.IdLPF;
    iq = sys.Foc.Q15.IqLPF;
    __set_PRIMASK(mask);

    f->Ud = (float)ud * 0.001f;
    f->Uq = (float)uq * 0.001f;
    f->Id = (float)id * 0.001f;
    f->Iq = (float)iq * 0.001f;
    f->Omega_e = Two_PI * rpm * sys.Motor.PolePairs / 60.0f;
    if (!sys.Motor.PolePairs || !(sys.Motor.Rs > 0.0f) || !(sys.Motor.Ls > 0.0f) ||
        !(sys.Foc.Ubus > 0.0f) || sys.Foc.Q15.HalfCycle <= 0 ||
        sys.Foc.Q15.HalfLimit <= 0 || sys.Foc.Q15.HalfLimit > sys.Foc.Q15.HalfCycle)
    {
        Flux_RestartWindow(FLUX_INVALID);
        return;
    }

    /* 斜坡结束时 Out 精确等于目标。给定 500 RPM 时允许实测 490~510 RPM。 */
    if (target != ramp || ramp != ref || !(fabsf(target) >= FLUX_MIN_TARGET_RPM) ||
        (f->WaitCnt && target != f->WindowRPM))
    {
        Flux_RestartWindow(FLUX_WAIT_SPEED);
        return;
    }
    if (!(fabsf(ref - rpm) <= FLUX_SPEED_ERR))
    {
        f->LastSpeedErrorRPM = ref - rpm;
        ++f->SpeedRejects;
        Flux_RestartWindow(FLUX_WAIT_SPEED);
        return;
    }

    /* SVPWM 线性圆半径由实际 Q15 时间上限决定。比较平方避免开方。 */
    f->VoltageLimit = sys.Foc.Ubus * INV_SQRT3 * FLUX_VOLT_MARGIN *
                      (float)sys.Foc.Q15.HalfLimit / (float)sys.Foc.Q15.HalfCycle;
    if (f->Ud * f->Ud + f->Uq * f->Uq >= f->VoltageLimit * f->VoltageLimit ||
        ud >= sys.D_Pid_Q15.OutMax || ud <= sys.D_Pid_Q15.OutMin ||
        uq >= sys.Q_Pid_Q15.OutMax || uq <= sys.Q_Pid_Q15.OutMin)
    {
        Flux_RestartWindow(FLUX_VOLT_LIMIT);
        return;
    }

    if (fabsf(f->Id) > FLUX_CURRENT_ERR_A ||
        (f->WaitCnt && fabsf(f->Iq - f->WindowIq) > FLUX_CURRENT_ERR_A))
    {
        Flux_RestartWindow(FLUX_WAIT_CURRENT);
        return;
    }
    if (!f->WaitCnt)
    {
        f->WindowRPM = target;
        f->WindowIq = f->Iq;
    }
    if (f->WaitCnt < FLUX_SETTLE_TICKS)
    {
        f->Status = FLUX_SETTLING;
        ++f->WaitCnt;
        return;
    }

    /* 稳态近似 Ld = Ls，反转保留 Uq、Iq 和电角速度的符号。 */
    f->Flux = (f->Uq - sys.Motor.Rs * f->Iq) / f->Omega_e - sys.Motor.Ls * f->Id;
    f->Status = FLUX_SAMPLING;
    f->FluxSum += f->Flux;
    if (++f->SampleCnt >= FLUX_SAMPLE_TICKS)
    {
        float avg = f->FluxSum / (float)f->SampleCnt;
        if (!(avg > 0.0f) || !isfinite(avg))
        {
            Flux_RestartWindow(FLUX_INVALID);
            f->Enable = 0U;
            return;
        }
        f->FluxAvg = avg;  // 仅用于观察，不回写控制参数
        f->Status = FLUX_DONE;
        f->EndFlag = 1U;
        f->Enable = 0U;
    }
}

void Flux_Identify_Task(void)
{
    Flux_Identify_Struct *f = &sys.Flux_Identify;
    u32 now, elapsed;
    if (!f->Enable)
    {
        if (f->Status != FLUX_IDLE && f->Status != FLUX_DONE && f->Status != FLUX_INVALID)
            Flux_Identify_Reset();
        return;
    }
    now = HAL_GetTick();
    if (f->Status == FLUX_IDLE || f->EndFlag)
    {
        Flux_Identify_Reset();
        f->Enable = 1U;
        f->Status = FLUX_WAIT_RUN;
        f->LastTick = now;
        return;
    }
    elapsed = now - f->LastTick; // 无符号差值允许毫秒计数回绕
    if (elapsed < FLUX_PERIOD_MS) return;
    f->LastTick = now;
    if (elapsed >= 2U * FLUX_PERIOD_MS)
        Flux_RestartWindow(FLUX_SETTLING); // 漏采后重新等待，不重复采同一帧
    Flux_Identify_Calculate();
}

static void Identify_Fail(void)
{
    sys.Identify.Ud_mV = 0;
    sys.Identify.Step = RS_ERROR;
    sys.Identify.ErrFlag = 1U;
}
void Motor_Identify(void)
{
    /* 固定电角度为 0°，q 轴不施加电压 */
    sys.Foc.Q15.SinVal = 0;
    sys.Foc.Q15.CosVal = 32767;
    sys.Foc.Q15.Uq = 0;

    switch (sys.Identify.Step)
    {
        case RS_INIT:
            Motor_Identify_Reset();
            sys.Identify.Step = RS_RAMP_I2;
            break;

        /* 1. 先升压到 400 mA，同时把转子吸附到 d 轴 */
        case RS_RAMP_I2:
            if (sys.Adc.Iu_mA >= RS_I2_TARGET_MA)
            {
                sys.Identify.WaitCnt = 0U;
                sys.Identify.CurSum = 0;
                sys.Identify.Step = RS_SAMPLE_T2;
            }
            else
            {
                sys.Identify.TotalCnt++;
                if ((sys.Identify.TotalCnt % RS_RAMP_TICKS) == 0U)
                {
                    if (sys.Identify.Ud_mV >= RS_UD_MAX_MV)
                    {
                        Identify_Fail();
                    }
                    else
                    {
                        sys.Identify.Ud_mV += 1;  // 每次增加 1 mV
                    }
                }
            }
            break;

        /* 2. 保持 400 ms 等转子停稳，再采高电流点 (U2, I2) */
        case RS_SAMPLE_T2:
            sys.Identify.WaitCnt++;

            if (sys.Identify.WaitCnt <= RS_ALIGN_SETTLE_TICKS)
            {
                break;
            }

            sys.Identify.CurSum += sys.Adc.Iu_mA;

            if (sys.Identify.WaitCnt >= RS_ALIGN_SETTLE_TICKS + RS_SAMPLE_TICKS)
            {
                sys.Identify.I2_mA =
                    sys.Identify.CurSum / (s32)RS_SAMPLE_TICKS;
                sys.Identify.U2_mV = sys.Foc.Q15.Ualpha;

                sys.Identify.WaitCnt = 0U;
                sys.Identify.TotalCnt = 0U;
                sys.Identify.CurSum = 0;
                sys.Identify.Step = RS_RAMP_I1;
            }
            break;

        /* 3. 转子已吸在 d 轴，再缓降到 200 mA */
        case RS_RAMP_I1:
            if (sys.Adc.Iu_mA <= RS_I1_TARGET_MA)
            {
                sys.Identify.WaitCnt = 0U;
                sys.Identify.CurSum = 0;
                sys.Identify.Step = RS_SAMPLE_T1;
            }
            else
            {
                sys.Identify.TotalCnt++;
                if ((sys.Identify.TotalCnt % RS_RAMP_TICKS) == 0U)
                {
                    if (sys.Identify.Ud_mV <= 0)
                    {
                        Identify_Fail();
                    }
                    else
                    {
                        sys.Identify.Ud_mV -= 1;  // 每次减少 1 mV
                    }
                }
            }
            break;

        /* 4. 保持 200 ms 稳定后，采低电流点 (U1, I1) 并撤压 */
        case RS_SAMPLE_T1:
            sys.Identify.WaitCnt++;

            if (sys.Identify.WaitCnt <= RS_SETTLE_TICKS)
            {
                break;
            }

            sys.Identify.CurSum += sys.Adc.Iu_mA;

            if (sys.Identify.WaitCnt >= RS_SETTLE_TICKS + RS_SAMPLE_TICKS)
            {
                sys.Identify.I1_mA =
                    sys.Identify.CurSum / (s32)RS_SAMPLE_TICKS;
                sys.Identify.U1_mV = sys.Foc.Q15.Ualpha;

                sys.Identify.WaitCnt = 0U;
                sys.Identify.CurSum = 0;

                /* 数据保存后撤掉注入电压 */
                sys.Identify.Ud_mV = 0;
                sys.Identify.Step = RS_CALC;
            }
            break;
	case RS_CALC:
		{
			s32 deltaU = sys.Identify.U2_mV - sys.Identify.U1_mV;
			s32 deltaI = sys.Identify.I2_mA - sys.Identify.I1_mA;

			sys.Identify.Ud_mV = 0;

			/* 两点电流至少相差 100 mA，电压应随电流增加 */
			if (deltaI < 100 || deltaU <= 0)
			{
				Identify_Fail();
			}
			else
			{
				s32 uAmp = sys.Identify.U2_mV - 200;
				if (uAmp > LS_UAMP_MAX_MV) uAmp = LS_UAMP_MAX_MV;
				if (uAmp < 200)
				{
					Identify_Fail();
					break;
				}
				sys.Identify.Rs = (float)deltaU / (float)deltaI;
				sys.Identify.LsUamp_mV = uAmp;
				sys.Identify.LsPhaseIdx = 0U;
				sys.Identify.LsSinSum = 0;
				sys.Identify.LsCosSum = 0;
				sys.Identify.WaitCnt = 0U;
				sys.Identify.Step = LS_SETTLE;
			}
			break;
		}

		
		
#if LS_IDENTIFY_METHOD
        /* 5. 在直流偏置 U2_mV 上叠加 2 kHz 正弦电压，等待稳态 */
        case LS_SETTLE:
        {
            s32 uAc = (sys.Identify.LsUamp_mV * (s32)LsSinQ15[sys.Identify.LsPhaseIdx]) >> 15;
            sys.Identify.Ud_mV = sys.Identify.U2_mV + uAc;

            sys.Identify.LsPhaseIdx++;
            if (sys.Identify.LsPhaseIdx >= LS_PERIOD_TICKS)
            {
                sys.Identify.LsPhaseIdx = 0U;
            }

            sys.Identify.WaitCnt++;
            if (sys.Identify.WaitCnt >= LS_SETTLE_TICKS)
            {
                sys.Identify.WaitCnt = 0U;
                sys.Identify.LsSinSum = 0;
                sys.Identify.LsCosSum = 0;
                sys.Identify.Step = LS_SAMPLE;
            }
            break;
        }

        /* 6. 采 200 个整周期的 U 相电流，做单频正交解调 */
        case LS_SAMPLE:
        {
            u8 idx = sys.Identify.LsPhaseIdx;
            s32 uAc = (sys.Identify.LsUamp_mV * (s32)LsSinQ15[idx]) >> 15;
            sys.Identify.Ud_mV = sys.Identify.U2_mV + uAc;

            sys.Identify.LsSinSum += (int64_t)sys.Adc.Iu_mA * (int64_t)LsSinQ15[idx];
            sys.Identify.LsCosSum += (int64_t)sys.Adc.Iu_mA * (int64_t)LsCosQ15[idx];

            idx++;
            if (idx >= LS_PERIOD_TICKS)
            {
                idx = 0U;
            }
            sys.Identify.LsPhaseIdx = idx;

            sys.Identify.WaitCnt++;
            if (sys.Identify.WaitCnt >= LS_SAMPLE_TICKS)
            {
                sys.Identify.Ud_mV = 0;
                sys.Identify.Step = LS_CALC;
            }
            break;
        }
#else
        /* 5. 在直流偏置 U2_mV 上施加 5 kHz 方波 (+U, +U, -U, -U)，等待稳态
         *    TIM1 中心对齐模式下 UEV 在波谷、ADC 在波峰采样，采样滞后写 CCR 半拍，
         *    每极性保持 2 拍可保证相内两次采样之间是完整一拍纯恒压，无切换沿抵消。 */
        case LS_SETTLE:
        {
            u8 phase = (u8)(sys.Identify.WaitCnt & 3U);

            if (phase < 2U)
                sys.Identify.Ud_mV = sys.Identify.U2_mV + sys.Identify.LsUamp_mV;
            else
                sys.Identify.Ud_mV = sys.Identify.U2_mV - sys.Identify.LsUamp_mV;

            sys.Identify.WaitCnt++;
            if (sys.Identify.WaitCnt >= LS_SQ_SETTLE_TICKS)
            {
                sys.Identify.WaitCnt = 0U;
                sys.Identify.LsSqSum[0] = 0;
                sys.Identify.LsSqSum[1] = 0;
                sys.Identify.LsSqSum[2] = 0;
                sys.Identify.LsSqSum[3] = 0;
                sys.Identify.Step = LS_SAMPLE;
            }
            break;
        }

        /* 6. 按 4 相位分别累加 U 相电流（各 500 拍）：
         *    phase 1 = +U 0.5Ts，phase 2 = +U 1.5Ts（完整 +U 间隔 Ts）
         *    phase 3 = -U 0.5Ts，phase 0 = -U 1.5Ts（完整 -U 间隔 Ts） */
        case LS_SAMPLE:
        {
            u8 phase = (u8)(sys.Identify.WaitCnt & 3U);

            sys.Identify.LsSqSum[phase] += sys.Adc.Iu_mA;

            if (phase < 2U)
                sys.Identify.Ud_mV = sys.Identify.U2_mV + sys.Identify.LsUamp_mV;
            else
                sys.Identify.Ud_mV = sys.Identify.U2_mV - sys.Identify.LsUamp_mV;

            sys.Identify.WaitCnt++;
            if (sys.Identify.WaitCnt >= LS_SQ_SAMPLE_TICKS)
            {
                sys.Identify.Ud_mV = 0;
                sys.Identify.Step = LS_CALC;
            }
            break;
        }
#endif

        /* LS_CALC 移至主循环 Motor_Identify_Task() 执行，避免在 20 kHz 中断内做 logf/sqrtf */
        case LS_CALC:
		case RS_DONE:
		case RS_ERROR:
			sys.Identify.Ud_mV = 0;
			break;

        default:
            /* 后续分支还没写，暂时保持零电压 */
            sys.Identify.Ud_mV = 0;
            break;

    }

    /* 把辨识电压送入现有 Q15 输出链路 */
    sys.Foc.Q15.Ud = sys.Identify.Ud_mV;
    IPark_Transform_Q15(&sys.Foc);
    Calculate_SVPWM_Q15(&sys.Foc);
}

/* 后台执行电感最终计算并更新电流环 PI（主循环调用，不占用 20 kHz 中断） */
void Motor_Identify_Task(void)
{
    float ls = 0.0f;

    if (sys.Identify.Step != LS_CALC)
    {
        return;
    }

#if LS_IDENTIFY_METHOD
    {
        const float scale = 2.0f / (32768.0f * (float)LS_SAMPLE_TICKS);
        float iSin = (float)sys.Identify.LsSinSum * scale;
        float iCos = (float)sys.Identify.LsCosSum * scale;
        float iAmp = sqrtf(iSin * iSin + iCos * iCos);
        float zOhm;
        float xl2;

        sys.Identify.LsIamp_mA = iAmp;
        if (iAmp < 10.0f)
        {
            Identify_Fail();
            return;
        }

        zOhm = ((float)sys.Identify.LsUamp_mV * LS_ZOH_ATTEN) / iAmp;
        xl2 = zOhm * zOhm - sys.Identify.Rs * sys.Identify.Rs;
        if (xl2 <= 0.0f)
        {
            Identify_Fail();
            return;
        }

        ls = sqrtf(xl2) / (Two_PI * LS_FREQ_HZ);
    }
#else
    {
        const float nPerPhase = (float)(LS_SQ_SAMPLE_TICKS / LS_SQ_PERIOD_TICKS);
        float avg0   = (float)sys.Identify.LsSqSum[0] / nPerPhase;
        float avg1   = (float)sys.Identify.LsSqSum[1] / nPerPhase;
        float avg2   = (float)sys.Identify.LsSqSum[2] / nPerPhase;
        float avg3   = (float)sys.Identify.LsSqSum[3] / nPerPhase;
        float iStart = 0.5f * (avg1 - avg3);
        float iEnd   = 0.5f * (avg2 - avg0);
        float deltaI = iEnd - iStart;
        float iInf;
        float num;
        float den;

        sys.Identify.LsIamp_mA = deltaI;
        if (deltaI < 10.0f || sys.Identify.Rs <= 0.0f)
        {
            Identify_Fail();
            return;
        }

        iInf = (float)sys.Identify.LsUamp_mV / sys.Identify.Rs;
        num  = iInf - iEnd;
        den  = iInf - iStart;
        if (num <= 0.0f || den <= 0.0f || num >= den)
        {
            Identify_Fail();
            return;
        }

        ls = -(sys.Identify.Rs * CURRENT_TS) / logf(num / den);
    }
#endif

    if (sys.Identify.Step != LS_CALC)
    {
        return;
    }

    sys.Identify.Ls = ls;
    Motor_CurrentPid_Update(sys.Identify.Rs, ls);
    sys.Identify.Step = RS_DONE;
    sys.Identify.EndFlag = 1U;
}


