//#include "motor_identify.h"
//#include <math.h>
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


