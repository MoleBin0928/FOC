#ifndef SENSORUSE_H
#define SENSORUSE_H

#include "pid_drv.h"
#include "foc_drv.h"

/* 速度模式按斜坡给定的绝对值调度。Enable=0 时使用固定 High 参数。 */
typedef struct
{
    u8 Enable;
    float KpLow, KiLow;     /* <= 50 RPM */
    float KpMid, KiMid;     /* 100 RPM */
    float KpHigh, KiHigh;   /* >= 200 RPM */
} SpeedGainSchedule;

void Speed_Gains_Init(SpeedGainSchedule *g);

/* Watch 只调整前四项。相位是谐波自身的角度，单位为度。 */
typedef struct
{
    volatile u8 Enable;
    volatile u8 Order;
    volatile s32 PhaseDeg;
    volatile float Amp_mA;
    float Active_mA;
    float Applied_mA;     /* 合成限幅后、最终整毫安量化前的增量 */
    float LockedRPM;
    u8 ActiveOrder;
    s32 ActivePhase;
} SpeedComp;

void SpeedComp_Reset(void);

///* 有感电流开环控制 */

void Current_Open_Loop(void);
void Current_Close_Loop(void);
void Speed_Closed_Loop(void);
void Position_Closed_Loop(void);
void Speed_Ctrl_PI(float ref_rpm);


#endif



