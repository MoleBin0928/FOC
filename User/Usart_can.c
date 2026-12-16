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
HAL_StatusTypeDef VOFA_Send(const float *data, uint8_t num)
{
    uint16_t len;

    if (num > VOFA_MAX_CHANNEL) return HAL_ERROR;
    if (huart2.gState != HAL_UART_STATE_READY) return HAL_BUSY;

    len = num * sizeof(float);

    /* 拷贝浮点数据 */
    memcpy(TxBuff, data, len);

    /* 添加帧尾 */
    memcpy(&TxBuff[len], VOFA_Tail, 4U);

    /* DMA 发送 */
    return HAL_UART_Transmit_DMA(&huart2, TxBuff, len + 4U);
}

void Usart_Task(void)
{
    static u32 last;
    u32 now = HAL_GetTick();
    u32 mask;

    float data[10];
    s32 sample[10];

    /* 1ms发送一次 */
    if (now - last < 1U) return;
    last = now;

    /* 关中断拷贝同一时刻快照 */
    mask = __get_PRIMASK();
    __disable_irq();

    /* 机械转速：目标 vs 反馈 (RPM) */
    data[0]   = sys.Speed_Pid.Ref;
    data[1]   = sys.Speed_PLL.MechanicalSpeed;

    /* d/q 轴电流与电压 (mA / mV) */
    sample[2] = sys.Foc.Q15.IdLPF;
    sample[3] = sys.Q_Pid_Q15.Ref;
    sample[4] = sys.Foc.Q15.IqLPF;
    sample[5] = sys.Foc.Q15.Uq;

    /* 三相电流 (mA) */
    sample[6] = sys.Adc.Iu_mA;
    sample[7] = sys.Adc.Iv_mA;
    sample[8] = sys.Adc.Iw_mA;

    /* CPU 负载 (%) */
    data[9]   = sys.Motor.FocCpuLoad;

    /* 恢复中断状态 */
    __set_PRIMASK(mask);

    /* 开中断后再换算成 A / V */
    for (u8 i = 2U; i <= 8U; ++i)
    {
        data[i] = sample[i] * 0.001f;
    }

    /* 串口发送 10 通道 */
    VOFA_Send(data, 10U);
}

