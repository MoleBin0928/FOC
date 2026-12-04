#ifndef __CURRENT_H
#define __CURRENT_H
#include "main.h"

typedef struct
{
    s8    CurrentDir;       // 电流采样方向
    u8    CalibEndFlag;     // 校准完成标志
    u16   OffsetCnt;        // 基准值计算次数

    s32   IuOffset;         // U相电流偏置值
    s32   IvOffset;         // V相电流偏置值
    s32   IwOffset;         // W相电流偏置值

    s32   IuRaw;            // U相电流原始值
    s32   IvRaw;            // V相电流原始值
    s32   IwRaw;            // W相电流原始值

    float IuReal;           // U相电流真实值
    float IvReal;           // V相电流真实值
    float IwReal;           // W相电流真实值
		float Bus;							// 电压
	
    s32 Iu_mA, Iv_mA, Iw_mA;
    s32 CurrentFactorQ15;       /* mA per ADC count, Q15 */
    float CurrentFactor;    // 相电流计算系数
    u16   AdcBuff[3];       // 用于ADC规则通道接收数据

} Current_Struct;

void Calculate_Adc_Offset(Current_Struct *p);
void Calculate_Phase_Current(Current_Struct *p);
void Calculate_Phase_Current_mA(Current_Struct *p);




#endif
