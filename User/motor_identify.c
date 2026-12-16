#include "motor_identify.h"
#include "param.h"
#include <math.h>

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


