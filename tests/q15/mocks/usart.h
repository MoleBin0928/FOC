#ifndef TEST_USART_H
#define TEST_USART_H
#include <string.h>
#include "main.h"
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
#define HAL_UART_STATE_READY 0U
typedef struct { u32 gState; struct { u32 BaudRate; } Init; } UART_HandleTypeDef;
static UART_HandleTypeDef huart2 = { HAL_UART_STATE_READY, { 115200U } };
static u32 mockTick, mockIrq, mockFrames;
static u16 mockLength;
static u8 mockFrame[256];
static u32 HAL_GetTick(void) { return mockTick; }
static u32 __get_PRIMASK(void) { return mockIrq; }
static void __disable_irq(void) { mockIrq = 1U; }
static void __set_PRIMASK(u32 irq) { mockIrq = irq; }
static HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, u8 *data, u16 len)
{
    if (port != &huart2 || len > sizeof(mockFrame)) return HAL_ERROR;
    memcpy(mockFrame, data, len);
    ++mockFrames;
    mockLength = len;
    return HAL_OK;
}
#endif
