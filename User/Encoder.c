#include "Encoder.h"
#include "spi.h"
#include "math_drv.h"
#include <math.h>
#include "param.h"
//注意mt6701的14位数据是高位在前，低位在后，且低两位是状态位，要使用spi的mode2，否则会导致数据错误
float raw =0;
float mech =0;
float elec =0;
float elec_pu =0;
float AnglePu = 0.0f;
// s32 delta;  // 原两点定位调试值
void Encoder_Init(void)
{
    sys.Encoder.DmaReady = 0U;
    sys.Encoder.DmaBusy = 0U;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_Delay(50);

    /* 预配置 SPI1 RX(DMA1_Ch2) / TX(DMA1_Ch3) 地址与中断，后续中断内直接重装 CNDTR 启动 */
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

/* 电角度发生器 */
void Electrical_Angle_Generator(void)
{
    AnglePu += OPEN_LOOP_FREQ * CURRENT_TS;

    if (AnglePu >= 1.0f)
        AnglePu -= 1.0f;

    if (AnglePu < 0.0f)
        AnglePu += 1.0f;
}


//void Encoder_Read(Encoder_Struct *p)
//{
//    u32 elec_raw;

//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
//    HAL_SPI_TransmitReceive(&hspi1, p->Enc_tx, p->Enc_rx, 2, 5);
//    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

//    /* 14位编码器原始数据 */
//    p->RawAngle = (u16)(((u16)p->Enc_rx[0] << 6)
//                      | (p->Enc_rx[1] >> 2));

//    /* 机械角度 */
//    p->MechAngle = p->RawAngle * ENCODER_DEG_PER_COUNT;

//    /* 电角度计数及回绕 */
//    elec_raw = ((u32)p->RawAngle * Pole_Pairs) & ENCODER_MASK;

//    /* 电角度 */
//    p->ElecAngle = elec_raw * ENCODER_DEG_PER_COUNT;

//    /* 电角度标幺值 */
//    p->ElecAnglePu = p->ElecAngle * Encoder_Pu_Factor;

//    /* Debug */
//    raw     = p->RawAngle;
//    mech    = p->MechAngle;
//    elec    = p->ElecAngle;
//    elec_pu = p->ElecAnglePu;
//}

void Encoder_Read(Encoder_Struct *p)
{
    u32 elec_raw;

    /* 判断上一帧是否接收完成 */
    if (p->DmaReady == 1U)
    {
        p->DmaReady = 0U;

        /* 提取14位原始角度 */
        p->RawAngle = (u16)(((u16)p->Enc_rx[0] << 6)| (p->Enc_rx[1] >> 2));

				/* 编码器方向及零点补偿 */
				if (p->AlignEndFlag == 1U)
				{
						elec_raw = (u32)(((s32)p->RawAngle -
														 (s32)p->RawOffest) * p->Enc_Dir);
				}
				else
				{
						elec_raw = p->RawAngle;
				}

				/* 电角度计数及回绕 */
				elec_raw = (elec_raw * Pole_Pairs) & ENCODER_MASK;
				p->ElecRaw = (u16)elec_raw;

        p->Status = 1U;
    }
    else
    {
        p->Status = 0U;
    }

    /* SPI空闲时寄存器直启下一帧 DMA 采集，绕过 HAL 开销 */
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
#if 0  /* 保留原两点对齐 */
/* 编码器转子对齐 */
void Encoder_Align(Encoder_Struct *p)
{
   

    if (p->AlignEndFlag == 1U)
        return;

    p->AlignCnt++;   //20khz的调用  50us

    /* q轴电压清零 */
    sys.Foc.Uq = 0.0f;

    /* 缓慢增加d轴电压 */
    if (sys.Foc.Ud < 2.0f)
    {
        sys.Foc.Ud += 0.0005f;

        if (sys.Foc.Ud > 2.0f)
            sys.Foc.Ud = 2.0f;
    }

    /* 第一次定位：90°电角度 */
    if (p->AlignCnt <= p->AlignTime)
    {
        sys.Foc.SinVal = 1.0f;
        sys.Foc.CosVal = 0.0f;

        if (p->AlignCnt == p->AlignTime)
        {
   
            /* 暂存第一次定位值 */
            p->RawOffest = p->RawAngle;
            sys.Foc.Ud = 0.0f;
				}
    }

    /* 第二次定位：0°电角度 */
    else
    {
        sys.Foc.SinVal = 0.0f;
        sys.Foc.CosVal = 1.0f;

        if (p->AlignCnt >= 2U * p->AlignTime)
        {
         

            /* 计算两次定位差值 */
            delta = (s32)p->RawAngle -
                    (s32)p->RawOffest;

            /* 编码器跨零处理 */
            if (delta > (s32)(ENCODER_MAX / 2U))
                delta -= (s32)ENCODER_MAX;
            else if (delta < -(s32)(ENCODER_MAX / 2U))
                delta += (s32)ENCODER_MAX;

            /* 校验定位差值 */
            if (!((delta >= 505 && delta <= 665) ||
                  (delta >= -665 && delta <= -505)))
            {
                  sys.Foc.Ud = 0.0f;
									sys.Foc.Uq = 0.0f;

									sys.Motor.Enable = 0U;
									sys.Motor.State = MOTOR_FAULT;

									CLEAR_BIT(TIM1->BDTR, TIM_BDTR_MOE);

									return;
            }

            /* 判断编码器方向 */
            p->Enc_Dir = (delta < 0) ? 1 : -1;

            /* 保存编码器零点 */
            p->RawOffest = p->RawAngle;

            /* 对齐完成 */
            p->AlignEndFlag = 1U;

            sys.Foc.Ud = 0.0f;
        }
    }

    /* 反Park变换 */
    IPark_Transform(&sys.Foc);

    /* SVPWM计算 */
    Calculate_SVPWM(&sys.Foc);


}

#endif

/* 90° 到 0° 两点定位。仅首次从 0 V 爬升，随后保持 Ud 切角，末尾取 256 帧。 */
#define ALIGN_SAMPLES   256U
#define ALIGN_STEP_V    0.0005f
#define ALIGN_MAX_V     2.0f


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

#define ALIGN_MIN_MOVE 100  // 14 位编码器计数，排除过小位移
void Encoder_Align(Encoder_Struct *p)
{
    static const float sine[2]   = {1, 0};
    static const float cosine[2] = {0, 1};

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
    /* 允许实际总时长达到标称值的 1.5 倍，防止丢周期时长期加压。 */
    if (HAL_GetTick() - p->AlignStartMs >= (3000U * p->AlignTime) / CURRENT_FREQ_HZ)
    {
        Align_Stop(MOTOR_ERR_TIMEOUT);
        return;
    }

    index = p->AlignCnt / p->AlignTime;
    tick = p->AlignCnt % p->AlignTime;
    sys.Foc.SinVal = sine[index];
    sys.Foc.CosVal = cosine[index];

    /* 定位时按给定磁场角观察电流，不参与电压控制。 */
    sys.Foc.Iu = sys.Adc.IuReal;
    sys.Foc.Iv = sys.Adc.IvReal;
    sys.Foc.Iw = sys.Adc.IwReal;
    Clark_Transform(&sys.Foc);
    Park_Transform(&sys.Foc);

    sys.Foc.Uq = 0.0f;
    if (p->AlignCnt == 0U) sys.Foc.Ud = 0.0f;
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
        p->AlignSum += Align_Delta(p->RawAngle, p->AlignOrigin);

    p->AlignCnt++;
    if (tick + 1U == p->AlignTime)
    {
        /* 先相对首帧展开再平均，避免 16383 和 0 的均值落到半圈。 */
        mean = (p->AlignSum + (p->AlignSum >= 0 ? 128 : -128)) / (s32)ALIGN_SAMPLES;
        raw = (u16)(((s32)p->AlignOrigin + mean) & ENCODER_MASK);
        if (index == 0U) p->AlignRaw90 = raw;
        else
        {
            // 90° -> 0° 为负向指令，编码器递减时方向系数为 +1。
            d = Align_Delta(raw, p->AlignRaw90);
            if ((d > -ALIGN_MIN_MOVE && d < ALIGN_MIN_MOVE) ||
                d >= (s32)(ENCODER_MAX / (2U * Pole_Pairs)) ||
                d <= -(s32)(ENCODER_MAX / (2U * Pole_Pairs)))
            {
                Align_Stop(MOTOR_ERR_ALIGN);
                return;
            }
            p->Enc_Dir = d < 0 ? 1 : -1;
            p->RawOffest = raw;
            p->AlignEndFlag = 1U;
            Align_Stop(MOTOR_ERR_NONE);
            return;
        }
    }
    IPark_Transform(&sys.Foc);
    Calculate_SVPWM(&sys.Foc);
}
void Speed_Calculate(Encoder_Struct *p, Speed_Struct *s)
{
 /* 首次采样初始化 */
    if (s->InitFlag == 0U)
    {
        s->RawAngleLast = p->RawAngle;
        s->InitFlag = 1U;
        return;
    }

    /* 计算编码器位置变化量 */
    s->RawAngleChange = (s32)p->RawAngle - (s32)s->RawAngleLast;
        /* 编码器跨零处理 */
    if (s->RawAngleChange > (s32)(ENCODER_MAX / 2U))
    {
        s->RawAngleChange -= (s32)ENCODER_MAX;
    }
    else if (s->RawAngleChange < -(s32)(ENCODER_MAX / 2U))
    {
        s->RawAngleChange += (s32)ENCODER_MAX;
    }

    /* 更新上次编码器位置 */
    s->RawAngleLast = p->RawAngle;

    /* 计算机械转速 */
    s->MechanicalSpeed = s->RawAngleChange * SPEED_FACTOR;

    /* 计算电角转速 */
    s->ElectricalSpeed = s->MechanicalSpeed * Pole_Pairs;
}

void Speed_Calc_PLL(Encoder_Struct *p, Speed_PLL_Struct *s)
{
        /* PLL首次初始化 */
    if (s->InitFlag == 0U)
    {
        s->PosEst = s->PosFbk;
        s->PosErr = 0.0f;
        s->SpeedEst = 0.0f;

        s->MechanicalSpeed = 0.0f;
        s->ElectricalSpeed = 0.0f;

        s->InitFlag = 1U;
        return;
    }
    /* PLL位置预测 */
    s->PosEst = s->PosEst + s->SpeedEst * s->Ts;
    /* 计算位置跟踪误差 */
    s->PosErr = s->PosFbk - s->PosEst;
    /* 位置误差跨零处理 */
    if (s->PosErr > 0.5f)
    {
        s->PosErr -= 1.0f;
    }
    else if (s->PosErr < -0.5f)
    {
        s->PosErr += 1.0f;
    }
    /* 比例修正估算位置 */
    s->PosEst += s->Kp * s->PosErr * s->Ts;
    /* 积分修正估算速度 */
    s->SpeedEst += s->Ki * s->PosErr * s->Ts;

    /* 估算位置回绕处理 */
    if (s->PosEst >= 1.0f)
    {
        s->PosEst -= 1.0f;
    }
    else if (s->PosEst < 0.0f)
    {
        s->PosEst += 1.0f;
    }

    /* 机械转速 RPM */
    s->MechanicalSpeed = s->SpeedEst * 60.0f;

    /* 电角转速 eRPM */
    s->ElectricalSpeed = s->MechanicalSpeed * Pole_Pairs;
}

/* SPI DMA收发完成回调 */
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance != SPI1) return;

    /* CS拉高 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    /* 数据接收完成 */
    sys.Encoder.DmaReady = 1U;
}
