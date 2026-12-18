#include "param.h"
#include "Motor_System.h"


 System sys;


/* 电机系统初始化 */
void Motor_Init(void)
{
    Motor_param_Init();
    Encoder_Init();

    /* ADC 硬件校准 */
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2) != HAL_OK)
    {
        Error_Handler();
    }


    /* 启动三相 PWM 和 CH4 采样触发 */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
    {
        Error_Handler();
    }

    /* 三相先以 1800 启动，再让三个预装载值在同一个更新事件生效。 */
    SET_BIT(htim1.Instance->CR1, TIM_CR1_UDIS);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, sys.Foc.DutyCycleA);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, sys.Foc.DutyCycleB);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, sys.Foc.DutyCycleC);
    CLEAR_BIT(htim1.Instance->CR1, TIM_CR1_UDIS);

    /* 等待开关波形稳定，再开始采集 1024 个零偏样本。 */
    HAL_Delay(5U);

    /* 启动双 ADC 注入同步采样 */
    if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK ||
        HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }


}


/* 电机参数初始化 */
void Motor_param_Init(void)
{
    /* ADC电流采样参数 */
    sys.Adc.CurrentDir = 1;
    sys.Adc.CurrentFactor = Adc_Factor;

    /* FOC参数 */
    sys.Foc.PwmCycle = PWM_CYCLE;
    sys.Foc.PwmLimit = PWM_LIMIT;

    /* 母线电压，暂以12V为例 */
    sys.Foc.Ubus = 12.0f;
    SVPWM_UpdateGains(&sys.Foc);

    /* dq轴电压初始化 */
    sys.Foc.Ud = 0.0f;
    sys.Foc.Uq = 0.0f;

		sys.D_Pid.Ref = 0.0f;
	  sys.Q_Pid.Ref = 0.0f;

    /* 正余弦初始化 */
    sys.Foc.SinVal = 0.0f;
    sys.Foc.CosVal = 1.0f;

    /* 零偏校准使用独立比较值，校准结束后由 SVPWM 更新。 */
    sys.Foc.DutyCycleA = PWM_CALIB_CCR;
    sys.Foc.DutyCycleB = PWM_CALIB_CCR;
    sys.Foc.DutyCycleC = PWM_CALIB_CCR;

    sys.Speed_PLL.Kp = 400.0f;
    sys.Speed_PLL.Ki = 40000.0f;
    sys.Speed_PLL.Ts = SPEED_TS;
    sys.Motor.FocCpuLoad = 0U;
    sys.Speed_PLL.Speedlpf = 0.0f;
    sys.Speed_PLL.Speedlpf_factor = 1.0f; // 暂时直通，恢复编码器控制基线

    /* 沿用原工程SMO与PLL参数，当前只与编码器对比 */
    sys.Smo.Enable = 1U; // 回调内定点伴跑，控制仍用编码器
    sys.Smo.Ts = CURRENT_TS;
    sys.Smo.Gain = 14.0f;          // 运行时按母线电压/√3更新
    sys.Smo.EabForeLPFFactor = 0.1f;
    sys.Smo_PLL.Ts = CURRENT_TS;
    sys.Smo_PLL.Kp = 1200.0f;
    sys.Smo_PLL.Ki = 100.0f;       // 已包含采样周期
    sys.Smo_PLL.WeForeLPFFactor = 0.01f;
    sys.Smo_PLL.Dir = -1;          // 原工程正转为-1，反转为+1
    sys.Smo_PLL.SpeedFactor = 60.0f / (Two_PI * Pole_Pairs);


		/* 编码器对齐参数 */
		sys.Encoder.AlignTime = 40000U; // 20 kHz，每点 2 s
		sys.Encoder.AlignCnt = 0U;
		sys.Encoder.AlignEndFlag = 0U;
		sys.Encoder.RawOffest = 0U;
		sys.Encoder.Enc_Dir = 1;
		sys.Encoder.PosInitFlag   = 0U;
		sys.Encoder.TotalCount    = 0;
		sys.Encoder.TotalAngleDeg = 0.0f;

		/* 电机状态机初始化 */
		sys.Motor.State  = MOTOR_INIT;
		sys.Motor.Mode   = MOTOR_SPEED;
		sys.Motor.Error  = MOTOR_ERR_NONE;
		sys.Motor.Enable = 0U;
    sys.Motor.RsIdentify = 0U;
		sys.Motor.PosCnt      = 0U;
		sys.Motor.PosRefReady = 0U;

    /* 电机本体参数初始化 */
    sys.Motor.PolePairs = Pole_Pairs;
    sys.Motor.Rs        = MOTOR_RS;
    sys.Motor.Ls        = MOTOR_LS;
    sys.Motor.Flux      = PSI_F;
    Motor_Identify_Reset();
    Flux_Identify_Reset();
    /* 电流环PID参数初始化 */

		sys.Foc.IdLPFFactor = 0.1f;
		sys.Foc.IqLPFFactor = 0.1f;

		sys.Foc.IdLPF = 0.0f;
		sys.Foc.IqLPF = 0.0f;

    sys.Q_Pid.OutMax = 7;                   
    sys.Q_Pid.OutMin = -7;                  

    sys.D_Pid.OutMax = 7;
    sys.D_Pid.OutMin = -7;

		/* 速度环PID参数初始化（输入 RPM，输出 Iq 目标值 mA） */
    Speed_Gains_Init(&sys.Speed_Gains);
    SpeedComp_Reset();
    sys.Speed_Comp.Order = 12U;
    sys.Speed_Comp.PhaseDeg = 0;
    sys.Speed_Comp.Amp_mA = 2.0f;
    sys.Speed_Pid.Kp = sys.Speed_Gains.KpHigh;
    sys.Speed_Pid.Ki = sys.Speed_Gains.KiHigh;
    sys.Speed_Pid.OutMax = 600.0f;  // q 轴电流指令上限 (mA)
    sys.Speed_Pid.OutMin = -600.0f;
    sys.Speed_Ramp.Accel    = 2500.0f;

		sys.Speed_Ramp.Decel    = 3000.0f;
		sys.Speed_Ramp.MaxSpeed = 1500.0f;
		sys.Speed_Ramp.Ts       = SPEED_TS;
		Speed_Ramp_Init(&sys.Speed_Ramp);

		/* 位置环PID参数初始化（输入 °，输出目标转速 RPM） */
		sys.POS_Pid.Kp     = 3.0f;
		sys.POS_Pid.Ki     = 0.0f;
		sys.POS_Pid.OutMax = 100.0f;
		sys.POS_Pid.OutMin = -100.0f;
		PID_Clear(&sys.POS_Pid);

		/* 清除PI运行状态 */
		PID_Clear(&sys.Speed_Pid);
		PID_Clear(&sys.D_Pid);
		PID_Clear(&sys.Q_Pid);

    /* One-time float-to-fixed conversion; no float conversion in the current ISR. */
    sys.Adc.CurrentFactorQ15 = (s32)(Adc_Factor * 1000.0f * 32768.0f + 0.5f);
    sys.Foc.Q15.HalfCycle = (s32)(PWM_CYCLE / 2U);
    sys.Foc.Q15.HalfLimit = (s32)(PWM_LIMIT * 0.5f);
    sys.Foc.Q15.AlphaGainQ15 = (sys.Foc.Ubus > 0.0f) ?
        (s32)(1.5f * sys.Foc.Q15.HalfCycle / (sys.Foc.Ubus * 1000.0f) * 32768.0f + 0.5f) : 0;
    sys.Foc.Q15.BetaGainQ15 = (sys.Foc.Ubus > 0.0f) ?
        (s32)(0.8660254f * sys.Foc.Q15.HalfCycle / (sys.Foc.Ubus * 1000.0f) * 32768.0f + 0.5f) : 0;
    sys.Foc.Q15.SinVal = 0;
    sys.Foc.Q15.CosVal = 32767;
    sys.Foc.Q15.IdLPF = sys.Foc.Q15.IqLPF = 0;
    sys.Foc.Q15.IdFilterQ15 = sys.Foc.Q15.IqFilterQ15 = 0;
    sys.Foc.Q15.Ud = sys.Foc.Q15.Uq = 0;
    sys.D_Pid_Q15.OutMax = sys.Q_Pid_Q15.OutMax = 7000;
    sys.D_Pid_Q15.OutMin = sys.Q_Pid_Q15.OutMin = -7000;
    Motor_CurrentPid_Update(sys.Motor.Rs, sys.Motor.Ls);
    PID_Clear_Q15(&sys.D_Pid_Q15);
    PID_Clear_Q15(&sys.Q_Pid_Q15);

}

/* 根据相电阻 Rs 和相电感 Ls 更新电机参数及电流环浮点/Q15 PI 增益 */
void Motor_CurrentPid_Update(float rs, float ls)
{
    float kp;
    float ki;
    s32 kpQ15;
    s32 kiQ15;

    if (!(rs > 0.0f) || !(ls > 0.0f))
    {
        return;
    }

    sys.Motor.Rs = rs;
    sys.Motor.Ls = ls;
    sys.Smo.Rs = rs;
    sys.Smo.Ld = ls;
    SMO_UpdateGains();

    kp = ls * CURRENT_WC;
    ki = rs * CURRENT_WC * CURRENT_TS;

    sys.D_Pid.Kp = kp;
    sys.D_Pid.Ki = ki;
    sys.Q_Pid.Kp = kp;
    sys.Q_Pid.Ki = ki;

    kpQ15 = (s32)(kp * 32768.0f + 0.5f);
    kiQ15 = (s32)(ki * 32768.0f + 0.5f);
    sys.D_Pid_Q15.KpQ15 = kpQ15;
    sys.D_Pid_Q15.KiQ15 = kiQ15;
    sys.Q_Pid_Q15.KpQ15 = kpQ15;
    sys.Q_Pid_Q15.KiQ15 = kiQ15;
}


/* 电机后台任务 */
void Motor_Task(void)
{
    Motor_Identify_Task();
    Flux_Identify_Task();
    SMO_Task(); // 只换算显示单位，不计算观测器

    /* 非控制用途的电角转速在后台换算，减少 5 kHz 中断内浮点乘法 */
    sys.Speed_PLL.ElectricalSpeed = sys.Speed_PLL.MechanicalSpeed * Pole_Pairs;


}


