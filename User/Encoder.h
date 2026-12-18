#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

extern float AnglePu;

/* 锁存首次编码器故障，便于停机后在 Watch 中查看。 */
typedef struct
{
    u8 Reason;             // 0 无，1 上一帧未就绪，2 运行时对齐标志丢失
    u8 State, Busy, Aligned;
    u16 RxLeft, TxLeft;
    u32 DmaFlags, SpiStatus;
    u16 SpeedCnt;
} Encoder_FaultSnapshot;

typedef struct
{
    /* 角度与方向 */
    u16 RawAngle;
    u16 RawOffest;
    u16 ElecRaw;
    s8  Enc_Dir;
    u8  Status;

    /* 两点定位（90° -> 0°） */
    u16 AlignTime;
    u8  AlignEndFlag;    // 0：未对齐，1：对齐完成
    u32 AlignCnt;
    u16 AlignRaw90;
    u16 AlignOrigin;
    u32 AlignStartMs;
    s32 AlignSum;

    /* SPI DMA 传输 */
    u8 Enc_tx[3];
    u8 Enc_rx[3];
    volatile u8 DmaReady;
    volatile u8 DmaBusy;
    volatile Encoder_FaultSnapshot Fault;
		
		/* 多圈机械位置 */
		u8    PosInitFlag;     // 多圈计数初始化标志
		u16   MechRawLast;     // 上一拍带方向的单圈机械角 (0~16383)
		s32   TotalCount;      // 连续多圈总计数（1 圈 = 16384，可正可负）
		float TotalAngleDeg;   // 连续多圈机械角度 (°)，1 kHz 更新
} Encoder_Struct;

void Encoder_Init(void);
void Encoder_Read(Encoder_Struct *p);
void Electrical_Angle_Generator(void);
void Encoder_Align(Encoder_Struct *p);

#endif
