/* Frozen pre-optimization arithmetic for bit-exact regression tests. */
#define REF_SMO_WE_LIMIT (4096L * 32768L)
static s32 Ref_SMO_Clamp(int64_t value)
{
    if (value > INT32_MAX) return INT32_MAX;
    if (value < INT32_MIN) return INT32_MIN;
    return (s32)value;
}

static s32 Ref_SMO_Round_Q15(int64_t value)
{
    return Ref_SMO_Clamp((value + 16384 - (value < 0)) >> 15);
}

static s32 Ref_PLL_Limit(int64_t value)
{
    if (value > REF_SMO_WE_LIMIT) return REF_SMO_WE_LIMIT;
    if (value < -REF_SMO_WE_LIMIT) return -REF_SMO_WE_LIMIT;
    return (s32)value;
}

void Ref_SMO_Calculate_Q15(SMO_STRUCT *p)
{
    volatile SMO_Q15_STRUCT *q = &p->Q15;
    s32 Za, Zb;

    q->IalphaFore = Ref_SMO_Round_Q15((int64_t)q->F * q->IalphaFore +
                       (int64_t)q->G * ((int64_t)q->Ualpha - q->EalphaLPF));
    q->IbetaFore = Ref_SMO_Round_Q15((int64_t)q->F * q->IbetaFore +
                       (int64_t)q->G * ((int64_t)q->Ubeta - q->EbetaLPF));

    Za = Ref_SMO_Round_Q15((int64_t)Ref_SMO_Clamp((int64_t)q->IalphaFore - (int64_t)q->Ialpha * 32768) * q->Gain);
    Zb = Ref_SMO_Round_Q15((int64_t)Ref_SMO_Clamp((int64_t)q->IbetaFore - (int64_t)q->Ibeta * 32768) * q->Gain);
    if (Za > q->Limit) Za = q->Limit;
    if (Za < -q->Limit) Za = -q->Limit;
    if (Zb > q->Limit) Zb = q->Limit;
    if (Zb < -q->Limit) Zb = -q->Limit;
    q->Ealpha = Za;
    q->Ebeta = Zb;
    q->EalphaLPF += Ref_SMO_Round_Q15(((int64_t)Za - q->EalphaLPF) * q->Filter);
    q->EbetaLPF += Ref_SMO_Round_Q15(((int64_t)Zb - q->EbetaLPF) * q->Filter);
}

void Ref_PLL_Calculate_Q15(PLL_STRUCT *p, s32 Ealpha, s32 Ebeta)
{
    s16 SinVal, CosVal;
    volatile PLL_Q15_STRUCT *q = &p->Q15;
    Calculate_Sin_Cos_Q15((u16)(q->Phase >> 20), &SinVal, &CosVal);

    q->Err = Ref_SMO_Round_Q15(((int64_t)Ealpha * CosVal +
                           (int64_t)Ebeta * SinVal) * p->Dir);
    q->IPart = Ref_PLL_Limit((int64_t)q->IPart +
                         Ref_SMO_Round_Q15((int64_t)q->Ki * q->Err));
    q->WeFore = Ref_PLL_Limit((int64_t)q->IPart +
                          Ref_SMO_Round_Q15((int64_t)q->Kp * q->Err));
    q->WeForeLPF += Ref_SMO_Round_Q15(((int64_t)q->WeFore - q->WeForeLPF) * q->Filter);

    q->Angle = (u16)(q->Phase >> 18); // 本拍角度，之后预测下一拍
    q->Phase += (u32)Ref_SMO_Round_Q15((int64_t)q->WeFore * q->AngleGain);
}
