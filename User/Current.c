#include "Current.h"
#include "adc.h"
#include "param.h"

void Calculate_Phase_Current_mA(Current_Struct *p)
{
    p->Iu_mA = (s32)(((int64_t)p->CurrentDir * (p->IuRaw - p->IuOffset) *
                     p->CurrentFactorQ15) >> 15);
    p->Iv_mA = (s32)(((int64_t)p->CurrentDir * (p->IvRaw - p->IvOffset) *
                     p->CurrentFactorQ15) >> 15);
    p->Iw_mA = -p->Iu_mA - p->Iv_mA;
}

void Calculate_Adc_Offset(Current_Struct *p)
{
    if (p->OffsetCnt == 0)
    {
        p->CalibEndFlag = 0;         
        p->IuOffset = 0;        
        p->IvOffset = 0;         
        p->OffsetCnt = 0;        
    }
	if (p->OffsetCnt < 1024)
    {
        p->IuOffset += p->IuRaw;      
        p->IvOffset += p->IvRaw;     
        p->OffsetCnt++;               
    }
    else
    {
        p->IuOffset = p->IuOffset >> 10;   
        p->IvOffset = p->IvOffset >> 10;   
        p->OffsetCnt = 0;          
        p->CalibEndFlag = 1;            
    }
}
void Calculate_Phase_Current(Current_Struct *p)
{
    p->IuReal = p->CurrentDir * (p->IuRaw - p->IuOffset) * p->CurrentFactor;
    p->IvReal = p->CurrentDir * (p->IvRaw - p->IvOffset) * p->CurrentFactor;
    p->IwReal = -p->IuReal - p->IvReal;
	

}
