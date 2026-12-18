#ifndef SPEED_RIPPLE_H
#define SPEED_RIPPLE_H

#include "main.h"

typedef struct
{
    float MeanRPM;          /* 512 ms 窗口内的有符号均速 */
    float PpRPM;            /* 编码器差分速度峰峰值 */
    float PeakHz;           /* 最大谱峰，低于门限时为 0 */
    float Order;            /* 峰值频率 / 实际平均机械转频 */
    float PeakRPM;          /* 谱峰幅值近似值 */
    u32 Windows;
    u32 Dropped;
    u8 Valid;
} SpeedRippleResult;

extern SpeedRippleResult SpeedRipple;

/* 自动试验只用已完成的 512 ms 窗口，搜索和统计均在主循环执行。 */
typedef enum
{
    SCAN_IDLE = 0, SCAN_BASE, SCAN_COARSE, SCAN_FINE, SCAN_AMP,
    SCAN_OFF, SCAN_VERIFY, SCAN_OK, SCAN_NO_GAIN, SCAN_CANCEL,
    SCAN_UNSAFE, SCAN_DATA
} SpeedScanStatus;

typedef struct
{
    volatile u8 Run;           /* Watch: 1 启动，0 取消 */
    SpeedScanStatus Status;
    float TargetRPM;
    u8 Order;
    s32 PhaseDeg, BestPhaseDeg;
    float Amp_mA, BestAmp_mA;
    float BasePP, LastPP, BestPP, OffPP, VerifyPP;
    /* 以下为内部状态 */
    volatile u16 TicksLeft;
    volatile u8 Expired;
    u8 Index, Samples, Retune;
    u32 LastWindow, Drops;
    float Pp[3];
    s32 CenterDeg, SavedPhase;
    float SavedAmp;
} SpeedScan;

void SpeedScan_Score(SpeedScan *scan, float pp);

/* 仅由电机 ISR 调用。 */
void SpeedRipple_Reset(void);
void SpeedRipple_Sample(s32 count, float ref);
/* 后台计算。Snapshot 在 VOFA 的短临界区内获取最近的完整窗口。 */
void SpeedRipple_Task(void);
void SpeedRipple_Snapshot(SpeedRippleResult *result, s32 *delta, u32 *angle);
float SpeedRipple_DeltaRPM(s32 delta);

#endif
