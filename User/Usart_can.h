#ifndef USART_CAN_H
#define USART_CAN_H

#include "main.h"
#include "usart.h"

#define VOFA_MAX_CHANNEL  16U

/* Watch: Enable=1 选择速度模式反电动势波形，0 恢复编码器与SMO对比九通道。 */
typedef struct
{
    volatile u8 Enable;
    volatile u8 Active;      // 波形模式已开启，USART2 保持 115200
    volatile u32 Dropped;    // 本次开启后采样队列溢出的次数
    u32 TxErrors;            // DMA 启动错误次数
    u32 TxBlocks;            // 已交给 DMA 的波形块数，每块 16 帧
    u32 PeakQueued;          // 最大原始队列深度（含滤波历史），上限 128
    float Ealpha, Ebeta, Euv; // 最近一帧估算值，V
} VOFA_BemfState;

extern VOFA_BemfState VOFA_Bemf;
void VOFA_Bemf_Sample(void);
void VOFA_Bemf_Stop(void);

void Usart_Can_Init(void);

HAL_StatusTypeDef VOFA_Send(const float *data, uint8_t num);
void Usart_Task(void);
#endif
