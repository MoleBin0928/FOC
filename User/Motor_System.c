#include "Motor_System.h"
#include "param.h"
#include "math_drv.h"
#include "math.h"


#if 1  /* 1 选择状态机，0 选择校准后自动运行的直接开环版 */
/* 电机控制模式选择 */
static void Motor_Mode_Run(void)
{
    switch (sys.Motor.Mode)
    {
        case MOTOR_VOLTAGE_OPEN:
        {
            Current_Open_Loop();
        }
        break;

        case MOTOR_CURRENT:
        {
            Current_Close_Loop();
        }
        break;

        case MOTOR_SPEED:
        {
            Speed_Closed_Loop();
        }
        break;

        case MOTOR_POSITION:
        {
            // Position_Closed_Loop();
        }
        break;

        default:
        {
            sys.Motor.State = MOTOR_STOP;
        }
        break;
    }
}

/* 清除控制状态，保留校准结果、PI参数和ADC实时反馈。 */
static void Motor_ClearControl(void)
{
	  PID_Clear(&sys.Speed_Pid);
    PID_Clear(&sys.D_Pid);
    PID_Clear(&sys.Q_Pid);
    PID_Clear_Q15(&sys.D_Pid_Q15);
    PID_Clear_Q15(&sys.Q_Pid_Q15);
    sys.Foc.Q15.Iu = sys.Foc.Q15.Iv = sys.Foc.Q15.Iw = 0;
    sys.Foc.Q15.Ialpha = sys.Foc.Q15.Ibeta = 0;
    sys.Foc.Q15.Id = sys.Foc.Q15.Iq = 0;
    sys.Foc.Q15.IdLPF = sys.Foc.Q15.IqLPF = 0;
    sys.Foc.Q15.IdFilterQ15 = sys.Foc.Q15.IqFilterQ15 = 0;
    sys.Foc.Q15.Ud = sys.Foc.Q15.Uq = 0;
    sys.Foc.Q15.Ualpha = sys.Foc.Q15.Ubeta = 0;
    sys.Foc.Iu = sys.Foc.Iv = sys.Foc.Iw = 0.0f;
    sys.Foc.Ialpha = sys.Foc.Ibeta = 0.0f;
    sys.Foc.Id = sys.Foc.Iq = 0.0f;
    sys.Foc.IdLPF = sys.Foc.IqLPF = 0.0f;
    sys.Foc.Ud = sys.Foc.Uq = 0.0f;
    sys.Foc.Ualpha = sys.Foc.Ubeta = 0.0f;
	  sys.Motor.SpeedCnt = 0U;
    sys.Speed_PLL.InitFlag = 0U;
    sys.Speed_PLL.MechanicalSpeed = 0.0f;
    sys.Speed_PLL.ElectricalSpeed = 0.0f;
}

/* 电机系统运行 */
void Motor_System_Run(void)
{

    /* 默认三相输出相同 */
    sys.Foc.DutyCycleA = PWM_CALIB_CCR;
    sys.Foc.DutyCycleB = PWM_CALIB_CCR;
    sys.Foc.DutyCycleC = PWM_CALIB_CCR;

    /* 零偏有效后，每周期只换算一次，保护改用整数比较避免 fabsf 开销。 */
    if (sys.Adc.CalibEndFlag == 1U)
    {
        s32 iu = sys.Adc.IuRaw - sys.Adc.IuOffset;
        s32 iv = sys.Adc.IvRaw - sys.Adc.IvOffset;
        s32 iw = -iu - iv;

        Calculate_Phase_Current_mA(&sys.Adc);
        /* Encoder alignment still uses the existing float voltage/measurement path. */
        if (sys.Motor.State == MOTOR_ENCODER_CALIB)
            Calculate_Phase_Current(&sys.Adc);
        if (sys.Motor.State != MOTOR_FAULT &&
            (iu >= CURRENT_LIMIT_RAW || iu <= -CURRENT_LIMIT_RAW ||
             iv >= CURRENT_LIMIT_RAW || iv <= -CURRENT_LIMIT_RAW ||
             iw >= CURRENT_LIMIT_RAW || iw <= -CURRENT_LIMIT_RAW))
        {
            sys.Motor.Error = MOTOR_ERR_OVERCURRENT;
            sys.Motor.State = MOTOR_FAULT;
        }
    }

    switch (sys.Motor.State)
    {
        case MOTOR_INIT:
            sys.Motor.State = MOTOR_ADC_CALIB;
            break;

        case MOTOR_ADC_CALIB:
            Calculate_Adc_Offset(&sys.Adc);
            if (sys.Adc.CalibEndFlag == 1U)
            {
                sys.Motor.Enable = 0U;
                sys.Foc.Ud = sys.Foc.Uq = 0.0f;
                sys.Motor.State = MOTOR_READY;
            }
            break;

        /* 首次使能依次完成：电阻辨识 -> 编码器定位 -> 回到待机；均完成后再使能进入运行。 */
        case MOTOR_READY:
            if (sys.Motor.Error != MOTOR_ERR_NONE)
            {
                break;
            }
            if (sys.Motor.RsIdentify == 1U)
            {
                Motor_Identify_Reset();
                sys.Motor.State = MOTOR_IDENTIFY;
                break;
            }
            if (sys.Motor.Enable == 1U)
            {
                if (sys.Identify.EndFlag != 1U)
                {
                    Motor_Identify_Reset();
                    sys.Motor.RsIdentify = 1U;
                    sys.Motor.State = MOTOR_IDENTIFY;
                    break;
                }
                if (sys.Encoder.AlignEndFlag != 1U)
                {
                    sys.Encoder.AlignCnt = 0U;
                    sys.Encoder.AlignStartMs = HAL_GetTick();
                    sys.Motor.State = MOTOR_ENCODER_CALIB;
                    break;
                }
                sys.Motor.State = MOTOR_RUN;
            }
            break;

        case MOTOR_IDENTIFY:
            if (sys.Motor.RsIdentify == 0U)
            {
                Motor_Identify_Reset();
                sys.Motor.Enable = 0U;
                Motor_ClearControl();
                sys.Motor.State = MOTOR_READY;
                break;
            }
            Motor_Identify();
            if (sys.Identify.EndFlag == 1U)
            {
                sys.Motor.RsIdentify = 0U;
                Motor_ClearControl();
                if (sys.Encoder.AlignEndFlag != 1U)
                {
                    /* 辨识完成且尚未对齐编码器，自动衔接进入编码器定位 */
                    sys.Motor.Enable = 1U;
                    sys.Encoder.AlignCnt = 0U;
                    sys.Encoder.AlignStartMs = HAL_GetTick();
                    sys.Motor.State = MOTOR_ENCODER_CALIB;
                }
                else
                {
                    sys.Motor.Enable = 0U;
                    sys.Motor.State = MOTOR_READY;
                }
            }
            else if (sys.Identify.ErrFlag == 1U)
            {
                sys.Motor.RsIdentify = 0U;
                sys.Motor.Enable = 0U;
                Motor_ClearControl();
                sys.Motor.State = MOTOR_READY;
            }
            break;

        case MOTOR_ENCODER_CALIB:
            Encoder_Align(&sys.Encoder);
            if (sys.Motor.State == MOTOR_READY) 
            {
                Motor_ClearControl();
            }
            break;

        case MOTOR_RUN:
            if (sys.Motor.Enable == 0U)
            {
                sys.Motor.State = MOTOR_STOP;
                break;
            }
            if (sys.Encoder.Status != 1U || sys.Encoder.AlignEndFlag != 1U)
            {
                sys.Motor.Error = MOTOR_ERR_ENCODER;
                sys.Motor.State = MOTOR_FAULT;
                break;
            }
            Motor_Mode_Run();
            break;

        case MOTOR_STOP:
            sys.Motor.Enable = 0U;
            Motor_ClearControl();
            sys.Motor.State = MOTOR_READY;
            break;

        case MOTOR_FAULT:
            if (sys.Motor.State == MOTOR_FAULT)
                {
                    CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
                    sys.Motor.Enable = 0U;
                    sys.Motor.RsIdentify = 0U;
                    Motor_ClearControl();
                }
            break;

        default:
            sys.Motor.Error = MOTOR_ERR_DRIVER;
            sys.Motor.State = MOTOR_FAULT;
            break;
    }

    /* 故障锁存，禁止再次使能，保留首个故障码和实际采样。 */
    if (sys.Motor.State == MOTOR_FAULT)
    {
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
        sys.Motor.Enable = 0U;
        sys.Motor.RsIdentify = 0U;
        Motor_ClearControl();
    }
    else if (sys.Motor.State == MOTOR_STOP)
    {
        sys.Motor.Enable = 0U;
        Motor_ClearControl();
    }
}

/* ADC注入组转换完成中断回调 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{

    u16 start;


    if (hadc->Instance != ADC1) return;
    start = (u16)TIM3->CNT;
    sys.Adc.IuRaw = ADC1->JDR1;
    sys.Adc.IvRaw = ADC2->JDR1;

    Encoder_Read(&sys.Encoder);
    Motor_System_Run();

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sys.Foc.DutyCycleA);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, sys.Foc.DutyCycleB);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, sys.Foc.DutyCycleC);
    __HAL_ADC_ENABLE_IT(hadc, ADC_IT_JEOC);
		
    /* 计算FOC执行耗时：FocTicks 取 16 拍（4 个速度周期）平均，FocTicksMax 保留单拍峰值 */
    {
        static u32 tickSum = 0U;
        static u8  tickCnt = 0U;
        u16 ticks = (u16)(TIM3->CNT - start);

        if (ticks > sys.Motor.FocTicksMax)
        {
            sys.Motor.FocTicksMax = ticks;
        }

        tickSum += ticks;
        tickCnt++;
        if (tickCnt >= 16U)
        {
            sys.Motor.FocTicks = (u16)(tickSum >> 4);
            tickSum = 0U;
            tickCnt = 0U;
        }
    }
}











#else

/* 直接电压开环。校准结束后自动连续输出，不检查 Enable。 */
void Motor_System_Run(void)
{
    if (sys.Adc.CalibEndFlag == 0U)
    {
        Calculate_Adc_Offset(&sys.Adc);
        return;
    }
    Calculate_Phase_Current(&sys.Adc);
    Current_Open_Loop();
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1) return;
    sys.Adc.IuRaw = ADC1->JDR1;
    sys.Adc.IvRaw = ADC2->JDR1;
    Encoder_Read(&sys.Encoder);
    Motor_System_Run();

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sys.Foc.DutyCycleA);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, sys.Foc.DutyCycleB);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, sys.Foc.DutyCycleC);
    __HAL_ADC_ENABLE_IT(hadc, ADC_IT_JEOC);
}
#endif

