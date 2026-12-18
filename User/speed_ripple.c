#include "speed_ripple.h"
#include "param.h"
#include <math.h>

/* 仅旁路。5 kHz 计数差分 -> 5 点平均 -> 1 kHz 频谱，独立于串口帧率。 */
#if SPEED_FREQ_HZ != 5000U || SPEED_DIV != 4U
#error "Review speed ripple sampling slot and rate"
#endif
#define DIFF_TICKS 10U
#define DECIM      5U
#define N          512U
#define RATE       (SPEED_FREQ_HZ / DECIM)
#define CHUNK      32U
#define LAST_BIN   (400U * N / RATE)
#define DELTA_RPM  (60.0f * SPEED_FREQ_HZ / (DIFF_TICKS * ENCODER_MAX))

SpeedRippleResult SpeedRipple;

/* ISR 单写。整计数先相减再转浮点，避免多圈累计值转 float 丢失低位。 */
static u32 history[DIFF_TICKS];
static u32 indexDiff, filled, group, settling;
static s32 sumDelta;
static float lastRef;
static volatile s32 latestDelta;
static volatile u32 midAngle;
static volatile s32 ring[2U * N];
static volatile u32 generation, head;

static void restart_spectrum(void)
{
    group = 0U;
    settling = DIFF_TICKS;
    sumDelta = 0;
    head = 0U;
    ++generation;
}

void SpeedRipple_Reset(void)
{
    indexDiff = filled = midAngle = 0U;
    latestDelta = 0;
    restart_spectrum();
}

void SpeedRipple_Sample(s32 count, float ref)
{
    u32 old, mid;
    if (ref != lastRef)
    {
        lastRef = ref;
        restart_spectrum();   /* 变速时继续显示瞬时速度，只清空稳态频谱 */
    }
    mid = indexDiff + DIFF_TICKS / 2U;
    if (mid >= DIFF_TICKS) mid -= DIFF_TICKS;
    midAngle = ((filled >= DIFF_TICKS) ? history[mid] : (u32)count) & (ENCODER_MAX - 1U);
    if (settling) --settling;
    old = history[indexDiff];
    history[indexDiff] = (u32)count;
    if (++indexDiff == DIFF_TICKS) indexDiff = 0U;
    if (filled < DIFF_TICKS)
    {
        ++filled;
        return;
    }
    latestDelta = (s32)((u32)count - old);
    if (settling) return;
    sumDelta += latestDelta;
    if (++group == DECIM)
    {
        ring[head & (2U * N - 1U)] = sumDelta;
        ++head;
        group = 0U;
        sumDelta = 0;
    }
}

float SpeedRipple_DeltaRPM(s32 delta)
{
    return (float)delta * DELTA_RPM;
}

/* 一次只试一个阶次。2 mA 粗扫一圈，再试相邻 ±15°。
 * 固定最佳相位试 1..6 mA，2 mA 已在相位扫描测过。 */
static void scan_candidate(SpeedScan *s, float pp)
{
    if ((s->Status == SCAN_COARSE && s->Index == 0U) ||
        pp < s->BestPP || (pp == s->BestPP && s->Amp_mA < s->BestAmp_mA))
    {
        s->BestPP = pp;
        s->BestPhaseDeg = s->PhaseDeg;
        s->BestAmp_mA = s->Amp_mA;
    }
}

static int scan_improved(float off, float on)
{
    return on <= 0.95f * off && off - on >= 1.0f;
}

static void scan_fine(SpeedScan *s, u8 retune)
{
    s->Status = SCAN_FINE;
    s->Retune = retune;
    s->CenterDeg = s->BestPhaseDeg;
    s->PhaseDeg = (s->CenterDeg + 345) % 360;
    s->Amp_mA = s->BestAmp_mA;
    s->Index = 0U;
}

/* 由主循环每个候选点调用一次，参数为连续三个窗口的中位数。 */
void SpeedScan_Score(SpeedScan *s, float pp)
{
    static const u8 amplitudes[] = {1U, 3U, 4U, 5U, 6U};
    s->LastPP = pp;
    s->Samples = 0U;
    switch (s->Status)
    {
    case SCAN_BASE:
        s->BasePP = pp;
        if (pp < 2.0f) { s->Status = SCAN_NO_GAIN; break; }
        s->Status = SCAN_COARSE;
        s->Amp_mA = 2.0f;
        s->PhaseDeg = 0;
        s->Index = 0U;
        break;
    case SCAN_COARSE:
        scan_candidate(s, pp);
        if (++s->Index < 8U)
            s->PhaseDeg += 45;
        else scan_fine(s, 0U);
        break;
    case SCAN_FINE:
        scan_candidate(s, pp);
        if (++s->Index == 1U)
            s->PhaseDeg = (s->CenterDeg + 15) % 360;
        else if (s->Retune)
        {
            s->Status = SCAN_OFF;
            s->Amp_mA = 0.0f;
        }
        else
        {
            s->Status = SCAN_AMP;
            s->PhaseDeg = s->BestPhaseDeg;
            s->Index = 0U;
            s->Amp_mA = (float)amplitudes[0];
        }
        break;
    case SCAN_AMP:
        scan_candidate(s, pp);
        /* 1、2 mA 都无改善，或继续加大已明显变差时，不再升幅。 */
        if (s->BestPP >= s->BasePP)
            s->Status = SCAN_NO_GAIN;
        else if (++s->Index < sizeof(amplitudes) / sizeof(amplitudes[0]) &&
                 (s->Index == 1U || pp <= s->BestPP * 1.10f))
            s->Amp_mA = (float)amplitudes[s->Index];
        else if (!scan_improved(s->BasePP, s->BestPP))
            s->Status = SCAN_NO_GAIN;
        else if (s->BestAmp_mA != 2.0f)
        {
            /* 小幅试探时相邻相位可能因量化同分，用新幅值再比较邻点。 */
            scan_fine(s, 1U);
        }
        else
        {
            s->Status = SCAN_OFF;
            s->Amp_mA = 0.0f;
        }
        break;
    case SCAN_OFF:
        s->OffPP = pp;
        s->Status = SCAN_VERIFY;
        s->PhaseDeg = s->BestPhaseDeg;
        s->Amp_mA = s->BestAmp_mA;
        break;
    case SCAN_VERIFY:
        s->VerifyPP = pp;
        s->Status = scan_improved(s->BasePP, pp) && scan_improved(s->OffPP, pp)
                  ? SCAN_OK : SCAN_NO_GAIN;
        break;
    default:
        s->Status = SCAN_CANCEL;
        break;
    }
}

/* 以下工作区只有主循环访问。每次调用只做一小段，避免长时间阻塞串口。 */
static float re[N], im[N], sine[3U * N / 4U];
static u32 epoch, start, at, span, trig;
static float sum, lo, hi, mean;
static u32 peak;
enum Stage { WAITING, COPY, WINDOW, FFT, PEAK };
static enum Stage stage;

void SpeedRipple_Snapshot(SpeedRippleResult *result, s32 *delta, u32 *angle)
{
    *delta = latestDelta;
    *angle = midAngle;
    *result = SpeedRipple;
    if (epoch != generation || !result->Valid)
    {
        result->Valid = 0U;
        result->MeanRPM = result->PpRPM = 0.0f;
        result->PeakHz = result->Order = result->PeakRPM = 0.0f;
    }
}

static u32 reverse9(u32 x)
{
    u32 r = 0U, i;
    for (i = 0U; i < 9U; ++i)
    {
        r = (r << 1) | (x & 1U);
        x >>= 1;
    }
    return r;
}

static void finish_window(void)
{
    float power = im[peak]; /* PEAK 阶段用 im[] 原地存模平方 */
    float freq = 0.0f;
    float rpm = fabsf(mean);
    SpeedRipple.PeakRPM = sqrtf(power) * (4.0f / N);
    if (SpeedRipple.PeakRPM >= 1.0f)
    {
        float left = im[peak - 1U], right = im[peak + 1U];
        float d = 2.0f * power - left - right;
        float shift = d > 0.0f ? 0.5f * (right - left) / d : 0.0f;
        if (fabsf(shift) > 0.5f) shift = 0.0f;
        freq = ((float)peak + shift) * ((float)RATE / N);
    }
    SpeedRipple.MeanRPM = mean;
    SpeedRipple.PpRPM = hi - lo;
    SpeedRipple.PeakHz = freq;
    SpeedRipple.Order = rpm >= 5.0f ? freq * 60.0f / rpm : 0.0f;
    SpeedRipple.Valid = 1U;
    ++SpeedRipple.Windows;
    start += N;
    stage = WAITING;
}

void SpeedRipple_Task(void)
{
    u32 i, end;
    if (trig < 3U * N / 4U)
    {
        sine[trig] = sinf((float)trig * (6.28318530718f / N));
        ++trig;
        return;
    }
    if (generation != epoch)
    {
        epoch = generation;
        start = 0U;
        stage = WAITING;
        SpeedRipple.Valid = 0U;
    }
    if (stage == WAITING || stage == COPY)
    {
        u32 count = head;
        if (count - start > 2U * N - CHUNK)
        {
            /* 后台跟不上时丢弃旧窗口，绝不拼接被覆盖的采样。 */
            ++SpeedRipple.Dropped;
            SpeedRipple.Valid = 0U;
            start = count - N;
            stage = WAITING;
        }
        if (stage == WAITING)
        {
            if (count - start < N) return;
            at = 0U;
            sum = 0.0f;
            stage = COPY;
        }
        end = at + CHUNK;
        for (i = at; i < end; ++i)
        {
            float v = (float)ring[(start + i) & (2U * N - 1U)] * (DELTA_RPM / DECIM);
            re[reverse9(i)] = v;
            sum += v;
            if (!i || v < lo) lo = v;
            if (!i || v > hi) hi = v;
        }
        at = end;
        if (at == N)
        {
            mean = sum / N;
            at = 0U;
            stage = WINDOW;
        }
        return;
    }
    end = at + CHUNK;
    if (stage == WINDOW)
    {
        for (i = at; i < end; ++i)
        {
            u32 k = reverse9(i);
            u32 p = (i <= N/2U) ? i : N - i;
            re[k] = (re[k] - mean) * (0.5f - 0.5f * sine[p + N/4U]);
            im[k] = 0.0f;
        }
        at = end;
        if (at == N)
        {
            span = 2U;
            at = 0U;
            stage = FFT;
        }
        return;
    }
    if (stage == FFT)
    {
        u32 half = span / 2U, stride = N / span;
        for (i = at; i < end; ++i)
        {
            u32 j = i & (half - 1U), a = 2U * (i - j) + j, b = a + half;
            float c = sine[j * stride + N/4U], s = sine[j * stride];
            float x = c * re[b] + s * im[b], y = c * im[b] - s * re[b];
            re[b] = re[a] - x;
            im[b] = im[a] - y;
            re[a] += x;
            im[a] += y;
        }
        at = end;
        if (at == N/2U)
        {
            span *= 2U;
            at = 0U;
            if (span > N)
            {
                peak = 2U;
                stage = PEAK;
            }
        }
        return;
    }
    /* Hann 窗，忽略直流与第一频点。留一个相邻频点做抛物线插值。 */
    for (i = at; i < end && i <= LAST_BIN + 1U; ++i)
    {
        im[i] = re[i] * re[i] + im[i] * im[i];
        if (i >= 2U && i <= LAST_BIN && im[i] > im[peak]) peak = i;
    }
    at = end;
    if (at > LAST_BIN + 1U) finish_window();
}
