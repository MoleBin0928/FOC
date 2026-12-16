#ifndef __FOC_DRV_H
#define __FOC_DRV_H

#include "main.h"

typedef struct
{        
    float Iu;            // U相电流  
    float Iv;            // V相电流 
    float Iw;            // W相电流     
    float Ialpha;        // alpha轴电流 
    float Ibeta;           // beta轴电流 
    
    float SinVal;        // 正弦值
    float CosVal;        // 余弦值
    float Id;               // d轴电流 
    float Iq;               // q轴电流 
    
		float IdLPF;            // d轴电流滤波值
		float IqLPF;             // q轴电流滤波值
		float IdLPFFactor;      // d轴电流滤波系数
		float IqLPFFactor;      // q轴电流滤波系数    
    
    float Ud;            // d轴电压 
    float Uq;            // q轴电压     
    float Ualpha;        // alpha轴电压
    float Ubeta;         // beta轴电压        
    float Ubus;          // 母线电压    
    
    u16   PwmCycle;      // PWM周期
    u16   PwmLimit;      // 最大占空比
    u16   DutyCycleA;    // A相占空比
    u16   DutyCycleB;    // B相占空比
    u16   DutyCycleC;    // C相占空比    
    /* SVPWM 半周期计数系数，随电压和定时器配置更新。 */
    struct
    {
        float Ubus, HalfCycle, HalfLimit;
        float AlphaGain, BetaGain;
        u16 Cycle, Limit;
    } Svpwm;
    struct
    {
        s32 Iu, Iv, Iw;          /* mA */
        s32 Ialpha, Ibeta;
        s16 SinVal, CosVal;     /* Q15 */
        s32 Id, Iq, IdLPF, IqLPF;
        s32 IdFilterQ15, IqFilterQ15; /* mA scaled by 32768 */
        s32 Ud, Uq;             /* mV */
        s32 Ualpha, Ubeta;
        s32 HalfCycle, HalfLimit;
        s32 AlphaGainQ15, BetaGainQ15;
    } Q15;
}FOC_STRUCT;

void Clark_Transform_Q15(FOC_STRUCT *p);
void Park_Transform_Q15(FOC_STRUCT *p);
void IPark_Transform_Q15(FOC_STRUCT *p);
void Calculate_SVPWM_Q15(FOC_STRUCT *p);

void Clark_Transform(FOC_STRUCT *p);
void Park_Transform(FOC_STRUCT *p); 
void IPark_Transform(FOC_STRUCT *p);
void SVPWM_UpdateGains(FOC_STRUCT *p);
void Calculate_SVPWM(FOC_STRUCT *p);


#endif 


