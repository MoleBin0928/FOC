#include "Usart_can.h"
#include <string.h>
#include  "param.h"

#define BEMF_BAUD       115200U
#define BEMF_QUEUE      128U    // 5 kHz 原始样本，含 FIR 历史
#define BEMF_DECIM      8U      // 625 帧/s，8N1 占 100000 bit/s
#define BEMF_TAPS       49U
#define BEMF_WINDOW     (BEMF_TAPS + 2U) // 中心差分需要左右各 1 点
#define BEMF_BATCH      16U     // 一次 DMA 发送 16 个完整 JustFloat 帧
#define BEMF_FRAME      16U     // Ealpha、Ebeta、Euv、帧尾
#if SPEED_FREQ_HZ != 5000U || SPEED_DIV != 4U
#error "Review BEMF sampling slot, voltage delay and serial bandwidth"
#endif
#if SPEED_FREQ_HZ * BEMF_FRAME * 10U > BEMF_BAUD * BEMF_DECIM
#error "BEMF stream exceeds UART capacity"
#endif

VOFA_BemfState VOFA_Bemf;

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

/* TIM1 为 PWM2，比较值越小高电平越长。去掉共模后得到两轴电压的计数值。 */
typedef struct
{
    s16 va, vb, ia, ib;
} BemfPoint;

static volatile BemfPoint points[BEMF_QUEUE];
static volatile u32 head, tail;
static volatile u8 collecting;
static uint8_t blocks[2][BEMF_BATCH * BEMF_FRAME];
static u8 block, frames;

/* Hamming 窗 sinc，Fs=5000 Hz，Fc=312.5 Hz，直流增益 32768。
 * 抽取前衰减会折回 0~175 Hz 的高频分量，只计算需要输出的点。 */
static const s16 bemfFir[BEMF_TAPS] =
{
    0, 15, 32, 53, 74, 89, 88, 61, 0, -97, -221, -355,
    -469, -525, -485, -317, 0, 467, 1062, 1741, 2442, 3094, 3623, 3969,
    4086,
    3969, 3623, 3094, 2442, 1741, 1062, 467, 0, -317, -485, -525, -469,
    -355, -221, -97, 0, 61, 88, 89, 74, 53, 32, 15, 0
};

void VOFA_Bemf_Stop(void)
{
    collecting = 0U;  // ISR 通知后台丢弃旧窗口，避免跨停机求导
}

void VOFA_Bemf_Sample(void)
{
    volatile BemfPoint *p;
    u32 h = head;
    if (!collecting) return;
    if (h - tail >= BEMF_QUEUE)
    {
        ++VOFA_Bemf.Dropped;
        collecting = 0U;
        return;
    }
    p = &points[h & (BEMF_QUEUE - 1U)];
    p->va = (s16)(sys.Foc.DutyCycleB + sys.Foc.DutyCycleC - 2 * sys.Foc.DutyCycleA);
    p->vb = (s16)(sys.Foc.DutyCycleC - sys.Foc.DutyCycleB);
    p->ia = (s16)sys.Foc.Q15.Ialpha;
    p->ib = (s16)sys.Foc.Q15.Ibeta;
    head = h + 1U;
}

/* 对 U、I 和中心差分使用相同的 FIR，保持两轴对齐。电压采用前一拍
 * 和当前拍 1:3 插值，补偿约 50 us PWM 延迟。只在后台每 8 点换算一次。 */
static void Bemf_Estimate(u32 start)
{
    s32 va = 0, vb = 0, ia = 0, ib = 0, da = 0, db = 0;
    u32 i;
    BemfPoint prev = points[start & (BEMF_QUEUE - 1U)];
    BemfPoint curr = points[(start + 1U) & (BEMF_QUEUE - 1U)];
    float volts = sys.Foc.Ubus / (4.0f * (float)sys.Foc.Q15.HalfCycle);
    float r = sys.Motor.Rs * 0.001f;
    float l = sys.Motor.Ls * (0.0005f * SPEED_FREQ_HZ);
    float e[3];
    uint8_t *dst = &blocks[block][frames * BEMF_FRAME];
    for (i = 0; i < BEMF_TAPS; ++i)
    {
        BemfPoint next = points[(start + i + 2U) & (BEMF_QUEUE - 1U)];
        s32 w = bemfFir[i];
        va += w * (prev.va + 3 * curr.va);
        vb += w * (prev.vb + 3 * curr.vb);
        ia += w * curr.ia;
        ib += w * curr.ib;
        da += w * (next.ia - prev.ia);
        db += w * (next.ib - prev.ib);
        prev = curr;
        curr = next;
    }
    e[0] = ((float)va * (volts / 3.0f) - (float)ia * r - (float)da * l) / 32768.0f;
    e[1] = ((float)vb * (volts * 0.577350269f) - (float)ib * r - (float)db * l) / 32768.0f;
    e[2] = 1.5f * e[0] - 0.866025404f * e[1]; // U 相减 V 相
    VOFA_Bemf.Ealpha = e[0];
    VOFA_Bemf.Ebeta = e[1];
    VOFA_Bemf.Euv = e[2];
    memcpy(dst, e, sizeof(e));
    memcpy(dst + sizeof(e), VOFA_Tail, sizeof(VOFA_Tail));
    ++frames;
}

/* 只切换内容，等上一块 DMA 发完，USART2 始终保持 115200。 */
static void Bemf_Switch(u8 enable)
{
    collecting = 0U;
    if (huart2.gState != HAL_UART_STATE_READY) return;
    if (enable)
    {
        VOFA_Bemf.Dropped = 0U;
        VOFA_Bemf.TxErrors = 0U;
        VOFA_Bemf.TxBlocks = 0U;
        VOFA_Bemf.PeakQueued = 0U;
    }
    VOFA_Bemf.Active = enable;
}

static void Bemf_Task(void)
{
    u32 t, queued;
    if (!collecting)
    {
        u32 mask;
        tail = head;
        frames = 0U;
        VOFA_Bemf.Ealpha = VOFA_Bemf.Ebeta = VOFA_Bemf.Euv = 0.0f;
        if (sys.Motor.State != MOTOR_RUN || sys.Motor.Mode != MOTOR_SPEED ||
            sys.Foc.Q15.HalfCycle <= 0 || !(sys.Foc.Ubus > 0.0f) ||
            !(sys.Motor.Rs > 0.0f) || !(sys.Motor.Ls > 0.0f)) return;
        mask = __get_PRIMASK();
        __disable_irq();
        collecting = (sys.Motor.State == MOTOR_RUN && sys.Motor.Mode == MOTOR_SPEED &&
                      sys.Motor.Enable && sys.Motor.Error == MOTOR_ERR_NONE);
        __set_PRIMASK(mask);
        return;
    }
    /* 一帧推进 8 个原始采样点，保留重叠历史。DMA 忙时不覆盖在途块。 */
    t = tail;
    queued = head - t;
    if (queued > VOFA_Bemf.PeakQueued) VOFA_Bemf.PeakQueued = queued;
    if (frames < BEMF_BATCH && queued >= BEMF_WINDOW)
    {
        Bemf_Estimate(t);
        tail = t + BEMF_DECIM;
    }
    if (frames == BEMF_BATCH && collecting && huart2.gState == HAL_UART_STATE_READY)
    {
        HAL_StatusTypeDef result = HAL_UART_Transmit_DMA(&huart2, blocks[block],
                                                        (uint16_t)sizeof(blocks[0]));
        if (result == HAL_OK)
        {
            ++VOFA_Bemf.TxBlocks;
            block ^= 1U;  // DMA 仍持有上一块
            frames = 0U;
        }
        else if (result != HAL_BUSY)
        {
            ++VOFA_Bemf.TxErrors;
            collecting = 0U;
        }
    }
}

void Usart_Task(void)
{
    static u32 last;
    u32 now = HAL_GetTick();
    u32 mask;
    float data[9] = {0};  /* 未启用观测时CH3～CH8保留为零。 */

    if (VOFA_Bemf.Enable == 1U || VOFA_Bemf.Active)
    {
        u8 requested = (VOFA_Bemf.Enable == 1U);
        if (requested != VOFA_Bemf.Active) Bemf_Switch(requested);
        else if (requested) Bemf_Task();
        return;
    }
    /* 9 通道 + 帧尾 = 40 字节，4 ms/帧，8N1 需要 100 kbit/s。 */
    if (now - last < 4U || huart2.gState != HAL_UART_STATE_READY) return;

    mask = __get_PRIMASK();
    __disable_irq();
    /* 第 1 拍 PLL 刚更新，第 2 拍控制器才读取反馈，等两者同步再发送。 */
    if (sys.Motor.SpeedCnt == 1U)
    {
        __set_PRIMASK(mask);
        return;
    }

    data[0] = sys.Speed_PLL.MechanicalSpeed; // CH0: PLL 估算转速 RPM
    data[1] = sys.Speed_Pid.Ref;             // CH1: 目标转速 RPM
    data[2] = sys.Speed_Pid.Err;             // CH2: 速度误差 RPM
    __set_PRIMASK(mask);

    if (sys.Motor.State == MOTOR_RUN && sys.Smo.Enable && sys.Smo.Q15.InitFlag)
    {
        data[0] = sys.Smo_PLL.EncoderRPM; // 与估算结果同一拍
        data[3] = sys.Smo_PLL.EncoderAngle;
        data[4] = sys.Smo_PLL.EThetaPU * 360.0f;
        data[5] = sys.Smo_PLL.AngleError;
        data[6] = sys.Smo_PLL.RawRPM;
        data[7] = sys.Smo_PLL.FilteredRPM;
        data[8] = (float)sys.Smo.DisplayValid;
    }

    if (VOFA_Send(data, (u8)(sizeof(data) / sizeof(data[0]))) == HAL_OK)
        last = now;
}
