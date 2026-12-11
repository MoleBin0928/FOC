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

/* 电感辨识：20 kHz 下 10 点一周期 = 2 kHz 正弦注入 */
#define LS_FREQ_HZ            2000.0f
#define LS_PERIOD_TICKS       10U
#define LS_SETTLE_TICKS       2000U   // 等待 100 ms（200 个周期）进入稳态
#define LS_SAMPLE_TICKS       2000U   // 采集 100 ms（200 个整周期）做正交解调
#define LS_UAMP_MAX_MV        1500    // 注入正弦电压幅值上限 1.5 V
#define LS_ZOH_ATTEN          0.9836316f  // sinc(2000 / 20000)，补偿 PWM 零阶保持幅值衰减

static const s16 LsSinQ15[LS_PERIOD_TICKS] =
{
    0, 19260, 31163, 31163, 19260, 0, -19260, -31163, -31163, -19260
};

static const s16 LsCosQ15[LS_PERIOD_TICKS] =
{
    32767, 26509, 10126, -10126, -26509, -32767, -26509, -10126, 10126, 26509
};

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
    sys.Identify.LsIamp_mA  = 0.0f;
    sys.Identify.Rs         = 0.0f;
    sys.Identify.Ls         = 0.0f;
    sys.Identify.TotalCnt   = 0U;
    sys.Identify.Step       = RS_INIT;
}


static void Identify_Fail(void)
{
    sys.Identify.Ud_mV = 0;
    sys.Identify.ErrFlag = 1U;
    sys.Identify.Step = RS_ERROR;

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

        /* 7. 由正交解调幅值计算阻抗 |Z| 与相电感 Ls */
        case LS_CALC:
        {
            const float scale = 2.0f / (32768.0f * (float)LS_SAMPLE_TICKS);
            float iSin = (float)sys.Identify.LsSinSum * scale;
            float iCos = (float)sys.Identify.LsCosSum * scale;
            float iAmp = sqrtf(iSin * iSin + iCos * iCos);
            float zOhm;
            float xl2;

            sys.Identify.Ud_mV = 0;
            sys.Identify.LsIamp_mA = iAmp;

            if (iAmp < 10.0f)
            {
                Identify_Fail();
                break;
            }

            zOhm = ((float)sys.Identify.LsUamp_mV * LS_ZOH_ATTEN) / iAmp;
            xl2 = zOhm * zOhm - sys.Identify.Rs * sys.Identify.Rs;
            if (xl2 <= 0.0f)
            {
                Identify_Fail();
                break;
            }

            sys.Identify.Ls = sqrtf(xl2) / (Two_PI * LS_FREQ_HZ);
            sys.Identify.EndFlag = 1U;
            sys.Identify.Step = RS_DONE;
            break;
        }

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
//void Motor_Identify(void)
//{
//    float current;
//    float deltaI;
//    float deltaU;
//    float targetVoltage;
//    s32 delta;

//    /* 实际相电流绝对值
//       电角度为0时，Id约等于Iu */
//    current = fabsf(sys.Adc.IuReal);

//    sys.Foc.Uq = 0.0f;

//    switch (sys.Identify.State)
//    {
//        /* ================ 1. 电阻识别 ================ */
//        case RESISTANCE_IDENTIFICATION:
//        {
//            sys.Foc.SinVal = 0.0f;
//            sys.Foc.CosVal = 1.0f;

//            switch (sys.Identify.Flag)
//            {
//                case 0:
//                {
//                    sys.Foc.Ud = 0.0f;

//                    sys.Identify.Count = 0;
//                    sys.Identify.WaitTim = 0;
//                    sys.Identify.CurSum = 0.0f;

//                    sys.Identify.CurAverage[0] = 0.0f;
//                    sys.Identify.CurAverage[1] = 0.0f;

//                    sys.Identify.VoltageSet[0] = 0.0f;
//                    sys.Identify.VoltageSet[1] = 0.0f;

//                    sys.Identify.LsSum = 0.0f;
//                    sys.Identify.EndFlag = 0;

//                    sys.Identify.Flag =
//                        (sys.Identify.CurMax > 0.0f) ? 1U : 6U;
//                }
//                break;

//                /* 第一次电压、电流采集 */
//                case 1:
//                {
//                    if (current >= 0.6f * sys.Identify.CurMax)
//                    {
//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.CurSum = 0.0f;
//                        sys.Identify.Flag = 2;
//                    }
//                    else
//                    {
//                        sys.Foc.Ud += 0.0001f;
//                        sys.Identify.VoltageSet[0] = sys.Foc.Ud;
//                    }
//                }
//                break;

//                /* 第一次稳定等待及电流平均 */
//                case 2:
//                {
//                    sys.Identify.WaitTim++;

//                    if (sys.Identify.WaitTim > 4000U)
//                    {
//                        sys.Identify.CurSum += current;
//                    }

//                    if (sys.Identify.WaitTim >= 4100U)
//                    {
//                        sys.Identify.CurAverage[0] =
//                            sys.Identify.CurSum / 100.0f;

//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.CurSum = 0.0f;
//                        sys.Identify.Flag = 3;
//                    }
//                }
//                break;

//                /* 第二次电压、电流采集 */
//                case 3:
//                {
//                    if (current >= sys.Identify.CurMax)
//                    {
//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.CurSum = 0.0f;
//                        sys.Identify.Flag = 4;
//                    }
//                    else
//                    {
//                        sys.Foc.Ud += 0.0001f;
//                        sys.Identify.VoltageSet[1] = sys.Foc.Ud;
//                    }
//                }
//                break;

//                /* 第二次稳定等待及电流平均 */
//                case 4:
//                {
//                    sys.Identify.WaitTim++;

//                    if (sys.Identify.WaitTim > 4000U)
//                    {
//                        sys.Identify.CurSum += current;
//                    }

//                    if (sys.Identify.WaitTim >= 4100U)
//                    {
//                        sys.Identify.CurAverage[1] =
//                            sys.Identify.CurSum / 100.0f;

//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.CurSum = 0.0f;
//                        sys.Identify.Flag = 5;
//                    }
//                }
//                break;

//                /* 电阻计算 */
//                case 5:
//                {
//                    deltaI = sys.Identify.CurAverage[1]
//                           - sys.Identify.CurAverage[0];

//                    deltaU = sys.Identify.VoltageSet[1]
//                           - sys.Identify.VoltageSet[0];

//                    if (deltaI > 0.000001f && deltaU > 0.0f)
//                    {
//                        sys.Identify.Rs = deltaU / deltaI;

//                        sys.Foc.Ud = 0.0f;

//                        sys.Identify.Flag = 0;
//                        sys.Identify.Count = 0;
//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.CurSum = 0.0f;
//                        sys.Identify.LsSum = 0.0f;

//                        sys.Identify.State =
//                            INDUCTANCE_IDENTIFICATION;
//                    }
//                    else
//                    {
//                        sys.Foc.Ud = 0.0f;
//                        sys.Identify.Flag = 6;
//                    }
//                }
//                break;

//                /* 识别失败，关闭电压 */
//                case 6:
//                {
//                    sys.Foc.Ud = 0.0f;
//                }
//                break;

//                default:
//                {
//                    sys.Foc.Ud = 0.0f;
//                    sys.Identify.Flag = 6;
//                }
//                break;
//            }
//        }
//        break;


//        /* ================ 2. 电感识别 ================ */
//        case INDUCTANCE_IDENTIFICATION:
//        {
//            sys.Foc.SinVal = 0.0f;
//            sys.Foc.CosVal = 1.0f;

//            switch (sys.Identify.Flag)
//            {
//                /* 等待电流归零 */
//                case 0:
//                {
//                    sys.Foc.Ud = 0.0f;

//                    if (current <= 0.05f)
//                    {
//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.Flag = 1;
//                    }
//                    else if (sys.Identify.WaitTim < 60000U)
//                    {
//                        sys.Identify.WaitTim++;
//                    }
//                    else
//                    {
//                        sys.Identify.Flag = 6;
//                    }
//                }
//                break;

//                /* 施加阶跃电压，测量上升时间 */
//                case 1:
//                {
//                    if (sys.Identify.Rs <= 0.0f ||
//                        sys.Identify.CurAverage[1] <= 0.0f)
//                    {
//                        sys.Foc.Ud = 0.0f;
//                        sys.Identify.Flag = 6;
//                        break;
//                    }

//                    sys.Foc.Ud = sys.Identify.VoltageSet[1];

//                    if (sys.Identify.WaitTim < 60000U)
//                    {
//                        sys.Identify.WaitTim++;
//                    }

//                    /* 达到稳态电流的95% */
//                    if (current >=
//                        sys.Identify.CurAverage[1] * 0.95f)
//                    {
//                        sys.Identify.LsSum +=
//                            sys.Identify.Rs *
//                            (sys.Identify.WaitTim * 0.00005f) /
//                            2.995732f;

//                        sys.Identify.Count++;

//                        sys.Identify.WaitTim = 0;
//                        sys.Foc.Ud = 0.0f;
//                        sys.Identify.Flag = 0;

//                        if (sys.Identify.Count >= 100U)
//                        {
//                            sys.Identify.Flag = 2;
//                        }
//                    }
//                    else if (sys.Identify.WaitTim >= 60000U)
//                    {
//                        sys.Foc.Ud = 0.0f;
//                        sys.Identify.Flag = 6;
//                    }
//                }
//                break;

//                /* 电感平均计算 */
//                case 2:
//                {
//                    if (sys.Identify.Count >= 100U)
//                    {
//                        sys.Identify.Ls =
//                            sys.Identify.LsSum / 100.0f;

//                        sys.Identify.Ld = sys.Identify.Ls;
//                        sys.Identify.Lq = sys.Identify.Ls;

//                        sys.Identify.Flag = 0;
//                        sys.Identify.WaitTim = 0;
//                        sys.Identify.Count = 0;
//                        sys.Identify.LsSum = 0.0f;

//                        sys.Foc.Ud = 0.0f;

//                        sys.EAngle.CalibFlag = 0;

//                        sys.Identify.State =
//                            ENCODER_ROTOR_ALIGN;
//                    }
//                    else
//                    {
//                        sys.Foc.Ud = 0.0f;
//                        sys.Identify.Flag = 6;
//                    }
//                }
//                break;

//                /* 识别失败 */
//                case 6:
//                {
//                    sys.Foc.Ud = 0.0f;
//                }
//                break;

//                default:
//                {
//                    sys.Foc.Ud = 0.0f;
//                    sys.Identify.Flag = 6;
//                }
//                break;
//            }
//        }
//        break;


//        /* ================ 3. 编码器转子对齐 ================ */
//        case ENCODER_ROTOR_ALIGN:
//        {
//            targetVoltage = sys.Identify.VoltageSet[1];

//            sys.Foc.Uq = 0.0f;

//            switch (sys.EAngle.CalibFlag)
//            {
//                /* 第一次定位：90°电角度 */
//                case 0:
//                {
//                    sys.Foc.SinVal = 1.0f;
//                    sys.Foc.CosVal = 0.0f;

//                    if (targetVoltage <= 0.0f)
//                    {
//                        sys.Foc.Ud = 0.0f;
//                        sys.EAngle.CalibFlag = 4;
//                        break;
//                    }

//                    /* 缓慢升压 */
//                    if (sys.Foc.Ud < targetVoltage)
//                    {
//                        sys.Foc.Ud += 0.0001f;

//                        if (sys.Foc.Ud > targetVoltage)
//                        {
//                            sys.Foc.Ud = targetVoltage;
//                        }
//                    }

//                    if (sys.Foc.Ud >= targetVoltage)
//                    {
//                        sys.Foc.Ud = targetVoltage;
//                        sys.Identify.WaitTim = 0;
//                        sys.EAngle.CalibFlag = 1;
//                    }
//                }
//                break;

//                /* 第一次定位保持，等待转子稳定 */
//                case 1:
//                {
//                    sys.Foc.SinVal = 1.0f;
//                    sys.Foc.CosVal = 0.0f;
//                    sys.Foc.Ud = targetVoltage;

//                    if (sys.Identify.WaitTim < 4000U)
//                    {
//                        sys.Identify.WaitTim++;
//                    }

//                    if (sys.Identify.WaitTim >= 4000U)
//                    {
//                        /* 保存90°定位值 */
//                        sys.EAngle.EncoderValChange =
//                            (s32)sys.EAngle.EncoderVal;

//                        sys.Identify.WaitTim = 0;
//                        sys.EAngle.CalibFlag = 2;
//                    }
//                }
//                break;

//                /* 第二次定位：0°电角度 */
//                case 2:
//                {
//                    sys.Foc.SinVal = 0.0f;
//                    sys.Foc.CosVal = 1.0f;
//                    sys.Foc.Ud = targetVoltage;

//                    if (sys.Identify.WaitTim < 4000U)
//                    {
//                        sys.Identify.WaitTim++;
//                    }

//                    if (sys.Identify.WaitTim >= 4000U)
//                    {
//                        /* 计算两次定位差值 */
//                        delta = (s32)sys.EAngle.EncoderVal
//                              - sys.EAngle.EncoderValChange;

//                        /* 编码器跨零处理 */
//                        if (delta > (s32)PUL_MAX_HALF)
//                        {
//                            delta -= (s32)PUL_MAX;
//                        }
//                        else if (delta < -(s32)PUL_MAX_HALF)
//                        {
//                            delta += (s32)PUL_MAX;
//                        }

//                        if (delta > 0)
//                        {
//                            sys.EAngle.Dir = 1;

//                            sys.EAngle.CalibOffset =
//                                sys.EAngle.EncoderValMax
//                                - sys.EAngle.EncoderVal;
//                        }
//                        else if (delta < 0)
//                        {
//                            sys.EAngle.Dir = 0;

//                            sys.EAngle.CalibOffset =
//                                sys.EAngle.EncoderVal;
//                        }
//                        else
//                        {
//                            /* 编码器无位移，校准失败 */
//                            sys.Foc.Ud = 0.0f;
//                            sys.EAngle.CalibFlag = 4;
//                            break;
//                        }

//                        sys.EAngle.EncoderValChange = delta;

//                        /* 对齐完成 */
//                        sys.Foc.Ud = 0.0f;
//                        sys.EAngle.CalibFlag = 3;
//                        sys.Identify.EndFlag = 1;
//                    }
//                }
//                break;

//                /* 对齐成功 */
//                case 3:
//                {
//                    sys.Foc.Ud = 0.0f;
//                    sys.Identify.EndFlag = 1;
//                }
//                break;

//                /* 对齐失败 */
//                case 4:
//                {
//                    sys.Foc.Ud = 0.0f;
//                    sys.Identify.EndFlag = 0;
//                }
//                break;

//                default:
//                {
//                    sys.Foc.Ud = 0.0f;
//                    sys.EAngle.CalibFlag = 4;
//                }
//                break;
//            }
//        }
//        break;

//        default:
//        {
//            sys.Foc.Ud = 0.0f;
//            sys.Foc.Uq = 0.0f;
//        }
//        break;
//    }

//    /* ================ 统一FOC输出 ================ */

//    sys.Foc.Ubus = sys.Sample.BusReal;

//    IPark_Transform(&sys.Foc);

//    Calculate_SVPWM(&sys.Foc);
//}


