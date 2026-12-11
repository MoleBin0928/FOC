#include "Usart_can.h"
#include <string.h>
#include  "param.h"
/* 串口发送缓冲区 */
static uint8_t TxBuff[VOFA_MAX_CHANNEL * 4U + 4U];

/* JustFloat协议帧尾 */
static const uint8_t VOFA_Tail[4] =
{
    0x00, 0x00, 0x80, 0x7F
};


/**
 * @brief 通信初始化
 */
void Usart_Can_Init(void)
{
    /* USART2已由CubeMX初始化 */
}


/**
 * @brief VOFA JustFloat数据发送
 * @param data 浮点数据数组
 * @param num  数据通道数量
 */
HAL_StatusTypeDef VOFA_Send(const float *data,uint8_t num)
{
    uint16_t len;

    if (num > VOFA_MAX_CHANNEL) return HAL_ERROR;
    len = num * sizeof(float);

    /* 拷贝浮点数据 */
    memcpy(TxBuff, data, len);

    /* 添加帧尾 */
    memcpy(&TxBuff[len], VOFA_Tail, 4U);

    /* 串口发送 */
    return HAL_UART_Transmit(&huart2,TxBuff,len + 4U, 30U);
}


void Usart_Task(void)
{

    static u32 last;
    u32 now = HAL_GetTick();
    u32 mask;

    float data[16];
    s32 sample[16];
    /* 10ms发送一次 */
    if (now - last < 10U) return;
    last = now;
    /* 保存中断状态 */
    mask = __get_PRIMASK();
    __disable_irq();

    /* d轴电流 */
    sample[0] = sys.D_Pid_Q15.Ref;
    sample[1] = sys.Foc.Q15.Id;
    sample[2] = sys.Foc.Q15.IdLPF;

    /* q轴电流 */
    sample[3] = sys.Q_Pid_Q15.Ref;
    sample[4] = sys.Foc.Q15.Iq;
    sample[5] = sys.Foc.Q15.IqLPF;

    /* dq轴输出电压 */
    sample[6] = sys.Foc.Q15.Ud;
    sample[7] = sys.Foc.Q15.Uq;

    /* 参数辨识结果与状态 */
    data[8] = sys.Identify.Rs;
    sample[9] = sys.Identify.Step;

    /* 三相电流 */
    sample[10] = sys.Adc.Iu_mA;
    sample[11] = sys.Adc.Iv_mA;
    sample[12] = sys.Adc.Iw_mA;

    /* 系统运行状态 */
    data[13] = sys.Motor.FocCpuLoad;
    sample[14] = sys.Motor.State;
    sample[15] = sys.Motor.Error;

    /* 恢复中断状态 */
    __set_PRIMASK(mask);

    for (u8 i = 0; i < 8U; ++i) data[i] = sample[i] * 0.001f;
    for (u8 i = 10U; i < 13U; ++i) data[i] = sample[i] * 0.001f;
    data[9] = (float)sample[9];
    data[14] = (float)sample[14];
    data[15] = (float)sample[15];

    /* 串口发送 */
    VOFA_Send(data, 16U);

}


