#ifndef __MOTOR_SYSTEM_H
#define __MOTOR_SYSTEM_H


#include "main.h"

/* 电机运行状态 */
typedef enum
{
    MOTOR_INIT = 0,
	MOTOR_ADC_CALIB,
	MOTOR_ENCODER_CALIB,
    MOTOR_READY,
    MOTOR_RUN,
    MOTOR_STOP,
    MOTOR_FAULT,
    MOTOR_IDENTIFY 
} Motor_State;


/* 电机控制模式 */
typedef enum
{
    MOTOR_VOLTAGE_OPEN = 0,
    MOTOR_CURRENT,
    MOTOR_SPEED,
    MOTOR_POSITION

} Motor_Mode;


/* 电机故障类型 */
typedef enum
{
    MOTOR_ERR_NONE = 0,
    MOTOR_ERR_DRIVER,
    MOTOR_ERR_OVERCURRENT,
    MOTOR_ERR_ENCODER,
    MOTOR_ERR_OVERVOLT,
    MOTOR_ERR_ALIGN,
    MOTOR_ERR_TIMEOUT

} Motor_Error;


/* 电机系统管理 */
typedef struct
{
    Motor_State State;       // 当前运行状态
    Motor_Mode  Mode;        // 当前控制模式
    Motor_Error Error;       // 故障类型

    u8 Enable;               // 电机使能命令
    u8 FaultReset;           // 故障复位命令

    u16 SpeedCnt;            // 速度环分频计数
    u16 PosCnt;              // 位置环分频计数
    u8  PosRefReady;         // 位置模式首次目标初始化标志

    u32 RunCnt;              // 调度总计数
    volatile u16 FocCpuLoad;  // 整次FOC回调16拍平均占用率（整数%）

		float UqRef;             // 用户给定Q轴电压
		float CurrentPeak;       // 三相电流绝对值最大值
		float CurrentLimitGain;  // 电流限幅系数 0~1
    u8 RsIdentify;           // 电机识别请求标志

    /* 电机本体参数（初始化填入默认值，离线辨识完成后自动更新 Rs/Ls） */
    u8    PolePairs;         // 极对数
    float Rs;                // 相电阻 Ω
    float Ls;                // 相电感 H
    float Flux;              // 永磁体磁链 Wb
} Motor_Struct;


void Motor_System_Init(void);
void Motor_System_Run(void);


#endif

