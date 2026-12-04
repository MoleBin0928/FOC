#ifndef USART_CAN_H
#define USART_CAN_H

#include "main.h"
#include "usart.h"

#define VOFA_MAX_CHANNEL  16U

void Usart_Can_Init(void);

HAL_StatusTypeDef VOFA_Send(const float *data,uint8_t num);
void Usart_Task(void);
#endif
