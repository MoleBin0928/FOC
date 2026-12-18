#ifndef __PARAM_H
#define __PARAM_H
#include "Encoder.h"
#include "speed.h"
#include "Current.h"
#include "foc_drv.h"
#include "adc.h"
#include "tim.h"

#include "Usart_can.h"
#include "pid_drv.h"                                  
#include "Sensoruse.h"
#include "Motor_System.h"
#include "motor_identify.h"
#include "SMO.h"

#define PI                      3.14159265358979323846f
#define Two_PI                  (2.0f * PI)

/* PWM参数 */
#define PWM_FREQ          20000U
#define PWM_ARR           1799U
#define PWM_CYCLE         (2U * PWM_ARR)
#define PWM_INIT_CCR      (PWM_ARR + 1U)
#define PWM_CALIB_CCR     899U  // PWM2 三相全高校准，原对照值为 PWM_CYCLE / 4U
#define PWM_LIMIT_FACTOR  0.85f
#define PWM_LIMIT         (PWM_CYCLE * PWM_LIMIT_FACTOR)

/* 控制环频率 */
#define CURRENT_FREQ_HZ      PWM_FREQ
#define SPEED_FREQ_HZ        5000U
#define POS_FREQ_HZ          1000U

/* 控制环周期 */
#define CURRENT_TS        (1.0f / CURRENT_FREQ_HZ)
#define SPEED_TS          (1.0f / SPEED_FREQ_HZ)
#define POS_TS            (1.0f / POS_FREQ_HZ)

/* 控制环分频系数 */
#define SPEED_DIV         (CURRENT_FREQ_HZ / SPEED_FREQ_HZ)
#define POS_DIV           (CURRENT_FREQ_HZ / POS_FREQ_HZ)


/* 编码器参数 */
#define ENCODER_MAX             (1U << 14)
#define ENCODER_MASK            (ENCODER_MAX - 1U)
#define ENCODER_DEG_PER_COUNT   (360.0f / ENCODER_MAX)
#define Encoder_Pu_Factor       (1.0f / 360.0f)

/* 电机参数 */
#define Pole_Pairs              7
#define PSI_F 									0.00257f // 磁链
#define MOTOR_RS 								5.5f // 相电阻，Ω
#define MOTOR_LS 								0.00062f // 相电感，H

/* 电流环PI参数 */
#define CURRENT_BW    300.0f                       // 电流环带宽 Hz
#define CURRENT_WC    (6.2831853f * CURRENT_BW)     // 角频率 rad/s

#define CURRENT_KP    (MOTOR_LS * CURRENT_WC)       // 比例系数
#define CURRENT_KI    (MOTOR_RS * CURRENT_WC * CURRENT_TS) // 离散积分系数

/* 电流采样参数 */
#define Adc_Factor              (3.3f / (4096.0f * 0.020f * 50.0f))  //12位adc就是4096



#if (CURRENT_FREQ_HZ % SPEED_FREQ_HZ != 0U) ||\
    (SPEED_FREQ_HZ % POS_FREQ_HZ != 0U)
#error Invalid motor control frequencies
#endif
/* 数学常量 */
#define SQRT3             1.732050808f
#define SQRT3_DIV2        0.866025404f
#define INV_SQRT3         0.577350269f
#define TWO_INV_SQRT3     1.154700538f

/* 电流保护参数 */
#define CURRENT_LIMIT       1.0f    // 相电流限制值 A
#define CURRENT_SOFT_LIMIT  0.8f   // 开始降压的电流值 A
#define CURRENT_LIMIT_RAW   ((s32)(CURRENT_LIMIT / Adc_Factor))

/* 开环控制参数 */
/* #define OPEN_LOOP_FREQ    2.0f */
#define OPEN_LOOP_FREQ      5.0f                 // 开环电频率 Hz


typedef struct {
	   Motor_Struct		 Motor;
     Encoder_Struct  Encoder;
	   Current_Struct  Adc;
	   FOC_STRUCT			 Foc;
	   PID_STRUCT			 Speed_Pid;
     SpeedGainSchedule Speed_Gains;
	   PID_STRUCT			    Q_Pid;
	   PID_STRUCT			    D_Pid;	   
     PID_Q15_STRUCT     D_Pid_Q15;
     PID_Q15_STRUCT     Q_Pid_Q15;
	   PID_STRUCT			    POS_Pid;	
	   Speed_PLL_Struct	  Speed_PLL;
	   Identify_Struct    Identify;
	   Speed_Ramp_Struct  Speed_Ramp;    
     SpeedComp 					Speed_Comp;
     SMO_STRUCT 				Smo;
	   PLL_STRUCT					Smo_PLL;
	   Flux_Identify_Struct Flux_Identify;
	} System;

extern System sys;
								
void Motor_Init(void);
void Motor_Task(void);
void Motor_param_Init(void);
void Motor_CurrentPid_Update(float rs, float ls);


#endif

