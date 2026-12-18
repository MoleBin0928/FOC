#include "Encoder.h"
#include "spi.h"
#include "math_drv.h"
#include "param.h"
#include <math.h>

/* MT6701：14 位角度高位在前，低两位为状态位，SPI 需配置为 Mode 2 */
#define ALIGN_SAMPLES   256U
#define ALIGN_STEP_V    0.0005f
#define ALIGN_MAX_V     2.0f
#define ALIGN_MIN_MOVE  100     // 14 位计数最小有效位移

float AnglePu = 0.0f;

static s32 Align_Delta(u16 now, u16 last)
{
    s32 d = (s32)now - (s32)last;
    if (d > (s32)(ENCODER_MAX / 2U)) d -= (s32)ENCODER_MAX;
    else if (d < -(s32)(ENCODER_MAX / 2U)) d += (s32)ENCODER_MAX;
    return d;
}

static void Align_Stop(Motor_Error error)
{
    sys.Foc.Ud = sys.Foc.Uq = 0.0f;
    sys.Foc.Ualpha = sys.Foc.Ubeta = 0.0f;
    sys.Foc.DutyCycleA = sys.Foc.DutyCycleB = sys.Foc.DutyCycleC = PWM_CALIB_CCR;
    sys.Motor.Enable = 0U;
    sys.Motor.Error = error;
    sys.Motor.State = (error == MOTOR_ERR_NONE) ? MOTOR_READY : MOTOR_FAULT;
    if (error != MOTOR_ERR_NONE)
    {
        CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);
    }
}

void Encoder_Init(void)
{
    sys.Encoder.DmaReady = 0U;
    sys.Encoder.DmaBusy = 0U;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_Delay(50);

    /* 预配置 SPI1 RX(DMA1_Ch2) / TX(DMA1_Ch3)，后续中断内直接重装 CNDTR 启动 */
    CLEAR_BIT(DMA1_Channel2->CCR, DMA_CCR_EN);
    CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_EN);

    DMA1_Channel2->CPAR = (uint32_t)&SPI1->DR;
    DMA1_Channel2->CMAR = (uint32_t)sys.Encoder.Enc_rx;
    SET_BIT(DMA1_Channel2->CCR, DMA_CCR_TCIE);

    DMA1_Channel3->CPAR = (uint32_t)&SPI1->DR;
    DMA1_Channel3->CMAR = (uint32_t)sys.Encoder.Enc_tx;
    CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_TCIE | DMA_CCR_HTIE | DMA_CCR_TEIE);

    SET_BIT(SPI1->CR2, SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    SET_BIT(SPI1->CR1, SPI_CR1_SPE);
}

/* 开环电角度发生器 */
void Electrical_Angle_Generator(void)
{
    AnglePu += OPEN_LOOP_FREQ * CURRENT_TS;
    if (AnglePu >= 1.0f) AnglePu -= 1.0f;
    if (AnglePu < 0.0f)  AnglePu += 1.0f;
}

/* 仅在异常路径读取寄存器，必须早于清除 DMA 标志和重装 CNDTR。 */
static void Encoder_LatchFault(Encoder_Struct *p, u8 reason)
{
    volatile Encoder_FaultSnapshot *f = &p->Fault;
    if (f->Reason != 0U) return;
    f->DmaFlags = DMA1->ISR;
    f->RxLeft = (u16)DMA1_Channel2->CNDTR;
    f->TxLeft = (u16)DMA1_Channel3->CNDTR;
    f->SpiStatus = SPI1->SR;
    f->Busy = p->DmaBusy;
    f->Aligned = p->AlignEndFlag;
    f->State = (u8)sys.Motor.State;
    f->SpeedCnt = sys.Motor.SpeedCnt;
    f->Reason = reason;
}

/* 20 kHz 中断内解析上一帧编码器角度并启动下一帧 SPI DMA */
void Encoder_Read(Encoder_Struct *p)
{
    u32 mech_raw;

    /* 兜底收割：硬件 DMA 已完成但中断尚未进入时，直接拉高 CS 取数据 */
    if (p->DmaReady == 0U && (DMA1->ISR & DMA_ISR_TCIF2) != 0U)
    {
        DMA1->IFCR = DMA_IFCR_CTCIF2;
        /* 同优先级的 RX 中断仍可能挂起，避免它消费下一帧。 */
        NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
        GPIOA->BSRR = GPIO_PIN_4;
        p->DmaReady = 1U;
        p->DmaBusy = 0U;
    }

    if (p->DmaReady == 1U)
    {
        p->DmaReady = 0U;
        p->RawAngle = (u16)(((u16)p->Enc_rx[0] << 6) | (p->Enc_rx[1] >> 2));

        if (p->AlignEndFlag == 1U)
				{
            s32 delta;
            mech_raw = (u32)(((s32)p->RawAngle - (s32)p->RawOffest) * p->Enc_Dir) & ENCODER_MASK;

            if (p->PosInitFlag == 0U)
            {
                p->MechRawLast = (u16)mech_raw;
                p->TotalCount  = (s32)mech_raw;
                p->PosInitFlag = 1U;
            }
            else
            {
                delta = (s32)mech_raw - (s32)p->MechRawLast;
                if (delta > (s32)(ENCODER_MAX / 2U))
                    delta -= (s32)ENCODER_MAX;
                else if (delta < -(s32)(ENCODER_MAX / 2U))
                    delta += (s32)ENCODER_MAX;

                p->TotalCount += delta;
                p->MechRawLast = (u16)mech_raw;
            }
				}
				else
				{
				  mech_raw = p->RawAngle;
				}
				
					

        p->ElecRaw = (u16)((mech_raw * Pole_Pairs) & ENCODER_MASK);//限定在16383之中
        p->Status = 1U;
    }
    else
    {
        p->Status = 0U;
        if (sys.Motor.State == MOTOR_RUN || sys.Motor.State == MOTOR_ENCODER_CALIB)
            Encoder_LatchFault(p, 1U);
    }

    if (sys.Motor.State == MOTOR_RUN && p->AlignEndFlag != 1U)
        Encoder_LatchFault(p, 2U);

    if (p->DmaBusy == 0U && (SPI1->SR & SPI_SR_BSY) == 0U)
    {
        p->DmaBusy = 1U;
        GPIOA->BSRR = (uint32_t)GPIO_PIN_4 << 16U;

        CLEAR_BIT(DMA1_Channel2->CCR, DMA_CCR_EN);
        CLEAR_BIT(DMA1_Channel3->CCR, DMA_CCR_EN);
        DMA1->IFCR = DMA_IFCR_CGIF2 | DMA_IFCR_CGIF3;
        DMA1_Channel2->CNDTR = 2U;
        DMA1_Channel3->CNDTR = 2U;
        SET_BIT(DMA1_Channel2->CCR, DMA_CCR_EN);
        SET_BIT(DMA1_Channel3->CCR, DMA_CCR_EN);
    }
}

/* 90° -> 0° 两点定位：仅首次从 0 V 爬升，随后保持 Ud 切角，末尾取 256 帧均值 */
void Encoder_Align(Encoder_Struct *p)
{
    static const float sine[2]   = {1.0f, 0.0f};
    static const float cosine[2] = {0.0f, 1.0f};

    u32 index, tick;
    s32 mean, d;
    u16 raw;

    if (sys.Motor.Enable != 1U)
    {
        Align_Stop(MOTOR_ERR_NONE);
        return;
    }
    if (!sys.Adc.CalibEndFlag || !(sys.Foc.Ubus > 0.0f) ||
        p->AlignTime <= ALIGN_SAMPLES || p->AlignCnt >= 2U * p->AlignTime)
    {
        Align_Stop(MOTOR_ERR_ALIGN);
        return;
    }
    if (!(fabsf(sys.Adc.IuReal) < CURRENT_LIMIT &&
          fabsf(sys.Adc.IvReal) < CURRENT_LIMIT &&
          fabsf(sys.Adc.IwReal) < CURRENT_LIMIT))
    {
        Align_Stop(MOTOR_ERR_OVERCURRENT);
        return;
    }
    if (p->Status != 1U)
    {
        Align_Stop(MOTOR_ERR_ENCODER);
        return;
    }
    if (HAL_GetTick() - p->AlignStartMs >= (3000U * p->AlignTime) / CURRENT_FREQ_HZ)
    {
        Align_Stop(MOTOR_ERR_TIMEOUT);
        return;
    }

    index = p->AlignCnt / p->AlignTime;
    tick  = p->AlignCnt % p->AlignTime;
    sys.Foc.SinVal = sine[index];
    sys.Foc.CosVal = cosine[index];

    /* 定位时按给定磁场角观察电流，不参与电压控制 */
    sys.Foc.Iu = sys.Adc.IuReal;
    sys.Foc.Iv = sys.Adc.IvReal;
    sys.Foc.Iw = sys.Adc.IwReal;
    Clark_Transform(&sys.Foc);
    Park_Transform(&sys.Foc);

    sys.Foc.Uq = 0.0f;
    if (p->AlignCnt == 0U)
    {
        sys.Foc.Ud = 0.0f;
    }
    else if (sys.Foc.Ud < ALIGN_MAX_V)
    {
        sys.Foc.Ud += ALIGN_STEP_V;
        if (sys.Foc.Ud > ALIGN_MAX_V) sys.Foc.Ud = ALIGN_MAX_V;
    }

    if (tick == p->AlignTime - ALIGN_SAMPLES)
    {
        p->AlignOrigin = p->RawAngle;
        p->AlignSum = 0;
    }
    if (tick >= p->AlignTime - ALIGN_SAMPLES)
    {
        p->AlignSum += Align_Delta(p->RawAngle, p->AlignOrigin);
    }

    p->AlignCnt++;
    if (tick + 1U == p->AlignTime)
    {
        mean = (p->AlignSum + (p->AlignSum >= 0 ? 128 : -128)) / (s32)ALIGN_SAMPLES;
        raw  = (u16)(((s32)p->AlignOrigin + mean) & ENCODER_MASK);

        if (index == 0U)
        {
            p->AlignRaw90 = raw;
        }
        else
        {
            /* 90° -> 0° 为负向指令，编码器递减时方向系数为 +1 */
            d = Align_Delta(raw, p->AlignRaw90);
            if ((d > -ALIGN_MIN_MOVE && d < ALIGN_MIN_MOVE) ||
                d >= (s32)(ENCODER_MAX / (2U * Pole_Pairs)) ||
                d <= -(s32)(ENCODER_MAX / (2U * Pole_Pairs)))
            {
                Align_Stop(MOTOR_ERR_ALIGN);
                return;
            }
            p->Enc_Dir = (d < 0) ? 1 : -1;
            p->RawOffest = raw;
            p->AlignEndFlag = 1U;
            Align_Stop(MOTOR_ERR_NONE);
            return;
        }
    }

    IPark_Transform(&sys.Foc);
    Calculate_SVPWM(&sys.Foc);
}
