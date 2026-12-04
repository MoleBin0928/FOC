/* 包含头文件 ----------------------------------------------------------------*/
#include "foc_drv.h"

#define INV_SQRT3_Q15      18919
#define TWO_INV_SQRT3_Q15  37837
#define SQRT3_DIV2_Q15     28378

void Clark_Transform_Q15(FOC_STRUCT *p)
{
    p->Q15.Ialpha = p->Q15.Iu;
    p->Q15.Ibeta = (s32)(((int64_t)p->Q15.Iu * INV_SQRT3_Q15 +
                         (int64_t)p->Q15.Iv * TWO_INV_SQRT3_Q15) >> 15);
}

void Park_Transform_Q15(FOC_STRUCT *p)
{
    p->Q15.Id = (s32)(((int64_t)p->Q15.Ialpha * p->Q15.CosVal +
                      (int64_t)p->Q15.Ibeta * p->Q15.SinVal) >> 15);
    p->Q15.Iq = (s32)((-(int64_t)p->Q15.Ialpha * p->Q15.SinVal +
                       (int64_t)p->Q15.Ibeta * p->Q15.CosVal) >> 15);
}

void IPark_Transform_Q15(FOC_STRUCT *p)
{
    p->Q15.Ualpha = (s32)(((int64_t)p->Q15.Ud * p->Q15.CosVal -
                          (int64_t)p->Q15.Uq * p->Q15.SinVal) >> 15);
    p->Q15.Ubeta = (s32)(((int64_t)p->Q15.Uq * p->Q15.CosVal +
                         (int64_t)p->Q15.Ud * p->Q15.SinVal) >> 15);
}

/* Ud/Uq are limited to +/-7000 mV; gains are prepared at initialization. */
void Calculate_SVPWM_Q15(FOC_STRUCT *p)
{
    s32 U1, U2, U3, alpha, beta, X, Y, Z, T1, T2, sum;
    u8 N;
    u16 Ta, Tb, Tc;

    if (p->Q15.HalfCycle <= 0 || p->Q15.HalfLimit < 0 ||
        p->Q15.HalfLimit > p->Q15.HalfCycle ||
        p->Q15.AlphaGainQ15 <= 0 || p->Q15.BetaGainQ15 <= 0)
    {
        p->DutyCycleA = p->DutyCycleB = p->DutyCycleC = p->PwmCycle / 4U;
        return;
    }

    U1 = p->Q15.Ubeta;
    U2 = (p->Q15.Ualpha * SQRT3_DIV2_Q15 >> 15) - (p->Q15.Ubeta >> 1);
    U3 = -(p->Q15.Ualpha * SQRT3_DIV2_Q15 >> 15) - (p->Q15.Ubeta >> 1);
    N = (u8)((U1 > 0 ? 1U : 0U) | (U2 > 0 ? 2U : 0U) | (U3 > 0 ? 4U : 0U));

    alpha = p->Q15.Ualpha * p->Q15.AlphaGainQ15 >> 15;
    beta = p->Q15.Ubeta * p->Q15.BetaGainQ15 >> 15;
    X = beta * 2;   /* Multiplication is defined for negative beta as well. */
    Y = alpha + beta;
    Z = beta - alpha;
    switch (N)
    {
        case 3: T1 = -Z; T2 = X;  break;
        case 1: T1 = Z;  T2 = Y;  break;
        case 5: T1 = X;  T2 = -Y; break;
        case 4: T1 = -X; T2 = Z;  break;
        case 6: T1 = -Y; T2 = -Z; break;
        case 2: T1 = Y;  T2 = -X; break;
        default: T1 = T2 = 0; break;
    }
    if (T1 < 0) T1 = 0;
    if (T2 < 0) T2 = 0;
    sum = T1 + T2;
    if (sum > p->Q15.HalfLimit)
    {
        T1 = T1 * p->Q15.HalfLimit / sum;
        T2 = T2 * p->Q15.HalfLimit / sum;
        sum = T1 + T2;
    }
    Ta = (u16)((p->Q15.HalfCycle - sum) >> 1);
    Tb = Ta + (u16)T1;
    Tc = Tb + (u16)T2;
    switch (N)
    {
        case 3: p->DutyCycleA = Ta; p->DutyCycleB = Tb; p->DutyCycleC = Tc; break;
        case 1: p->DutyCycleA = Tb; p->DutyCycleB = Ta; p->DutyCycleC = Tc; break;
        case 5: p->DutyCycleA = Tc; p->DutyCycleB = Ta; p->DutyCycleC = Tb; break;
        case 4: p->DutyCycleA = Tc; p->DutyCycleB = Tb; p->DutyCycleC = Ta; break;
        case 6: p->DutyCycleA = Tb; p->DutyCycleB = Tc; p->DutyCycleC = Ta; break;
        case 2: p->DutyCycleA = Ta; p->DutyCycleB = Tc; p->DutyCycleC = Tb; break;
        default: p->DutyCycleA = Ta; p->DutyCycleB = Tb; p->DutyCycleC = Tc; break;
    }
}
                                                            
/**
 * 函数功能: Clark变换（恒幅值变换）
 * 输入参数: p - FOC_STRUCT结构体指针，包含三相电流Iu、Iv，输出Ialpha、Ibeta
 * 返回参数: 无（结果直接存入结构体成员p->Ialpha, p->Ibeta）
 * 说    明: 
 *         将三相静止坐标系(a,b,c)的电流变换到两相静止坐标系(α,β)。
 *         采用恒幅值变换，变换矩阵系数保证变换前后电流幅值不变。
 *         由于三相电流满足 Iu+Iv+Iw=0，可消去Iw，简化公式为：
 *           Iα = Iu
 *           Iβ = (Iu + 2Iv) / √3
 *         代码中系数：1/√3 ≈ 0.57735027，2/√3 ≈ 1.1547004。
 *         该变换是矢量控制的基础步骤，为后续Park变换提供正交分量。
 */
void Clark_Transform(FOC_STRUCT *p)
{
    p->Ialpha = p->Iu;                                     // α轴电流等于U相电流
    p->Ibeta  = (p->Iu * 0.57735027f) + (p->Iv * 1.1547004f); // β轴电流 = (Iu + 2Iv) / √3
}

/**
 * 函数功能: Park变换
 * 输入参数: p - FOC_STRUCT结构体指针，包含Ialpha、Ibeta、SinVal、CosVal，输出Id、Iq
 * 返回参数: 无（结果存入p->Id, p->Iq）
 * 说    明: 
 *         将两相静止坐标系(α,β)的电流变换到旋转坐标系(d,q)。
 *         变换公式：
 *           Id =  Iα * cosθ + Iβ * sinθ
 *           Iq = -Iα * sinθ + Iβ * cosθ
 *         其中θ为转子电角度，SinVal = sinθ，CosVal = cosθ。
 *         d轴电流Id与磁场方向对齐，q轴电流Iq与力矩方向对齐。
 *         经过Park变换后，交流量变为直流量，便于使用PI控制器实现无静差调节。
 *         该变换需要准确的转子位置信息（有感控制来自编码器，无感控制来自观测器）。
 */
void Park_Transform(FOC_STRUCT *p)
{
    p->Id = (p->Ialpha * p->CosVal) + (p->Ibeta * p->SinVal);   // d轴电流
    p->Iq = (-p->Ialpha * p->SinVal) + (p->Ibeta * p->CosVal);   // q轴电流
}

/**
 * 函数功能: 反Park变换
 * 输入参数: p - FOC_STRUCT结构体指针，包含Ud、Uq、SinVal、CosVal，输出Ualpha、Ubeta
 * 返回参数: 无（结果存入p->Ualpha, p->Ubeta）
 * 说    明: 
 *         将旋转坐标系(d,q)的电压指令变换到静止坐标系(α,β)。
 *         变换公式：
 *           Uα = Ud * cosθ - Uq * sinθ
 *           Uβ = Uq * cosθ + Ud * sinθ
 *         这是Park变换的逆过程，用于将PI控制器输出的Ud、Uq转换为SVPWM可处理的Uα、Uβ。
 *         变换后得到的Uα、Uβ仍然是正弦量，其幅值和相位决定了电机定子磁链的旋转。
 *         通常Ud用于励磁控制（Id闭环），Uq用于力矩控制（Iq闭环）。
 */
void IPark_Transform(FOC_STRUCT *p)
{
    p->Ualpha = p->Ud * p->CosVal - p->Uq * p->SinVal;          // α轴电压
    p->Ubeta  = p->Uq * p->CosVal + p->Ud * p->SinVal;          // β轴电压
}

/* 中心对齐 PWM：直接计算有效矢量在单边计数中的增量。 */
void SVPWM_UpdateGains(FOC_STRUCT *p)
{
    float gain;
    p->Svpwm.Cycle = p->PwmCycle;
    p->Svpwm.Limit = p->PwmLimit;
    p->Svpwm.Ubus = p->Ubus;
    p->Svpwm.HalfCycle = 0.5f * p->PwmCycle;
    p->Svpwm.HalfLimit = 0.5f * p->PwmLimit;
    gain = (p->Ubus > 0.0f) ? p->Svpwm.HalfCycle / p->Ubus : 0.0f;
    p->Svpwm.AlphaGain = 1.5f * gain;
    p->Svpwm.BetaGain = 0.866f * gain;
}

/**
 * 函数功能: 空间矢量脉宽调制（SVPWM）
 * 输入参数: p - FOC_STRUCT结构体指针，包含Ualpha、Ubeta、Ubus、PwmCycle、PwmLimit
 * 返回参数: 无（结果存入p->DutyCycleA, p->DutyCycleB, p->DutyCycleC）
 * 说    明: 
 *         根据αβ轴电压指令Ualpha、Ubeta和直流母线电压Ubus，计算三相逆变器的占空比。
 *         算法步骤：
 *         1. 扇区判断：计算U1=Uβ, U2=(√3/2)Uα - 0.5Uβ, U3=-(√3/2)Uα - 0.5Uβ，
 *            通过U1,U2,U3的符号组合得到扇区编号N（1~6）。
 *         2. 计算基本矢量作用时间：定义X,Y,Z为相邻矢量作用时间（与PWM周期相关），
 *            根据扇区分配T1、T2（两个有效矢量的作用时间）。
 *         3. 过调制处理：若T1+T2超过PwmLimit，按比例缩小T1、T2，确保输出电压在线性区内。
 *         4. 生成三相比较值：Ta = (PwmCycle - T1 - T2)/4（零矢量起始点），
 *            Tb = Ta + T1/2，Tc = Tb + T2/2。
 *         5. 扇区映射：根据扇区将Ta,Tb,Tc分配到A、B、C三相占空比寄存器。
 *         采用中心对齐PWM模式，可有效降低谐波含量，提高直流母线电压利用率。
 *         相比SPWM，SVPWM的电压利用率提高约15%。
 *         注意：PwmCycle为PWM周期对应的定时器计数值（如1000），
 *               PwmLimit通常设为略小于PwmCycle的值（如PwmCycle*0.95），防止上下桥臂直通。
 */
void Calculate_SVPWM(FOC_STRUCT *p)
{
    float U1, U2, U3 = 0;
    float X, Y, Z = 0;
    float T1, T2, sum, scale;
    float alpha, beta;
    u8 A, B, C, N = 0;
    u16 Ta, Tb, Tc = 0;

    if (!(p->Ubus > 0.0f))
    {
        p->DutyCycleA = p->DutyCycleB = p->DutyCycleC = p->PwmCycle / 4U;
        return;
    }

    if (p->Ubus != p->Svpwm.Ubus || p->PwmCycle != p->Svpwm.Cycle ||
        p->PwmLimit != p->Svpwm.Limit)
    {
        SVPWM_UpdateGains(p);
    }

    // ========== 1. 计算扇区判别变量 ==========
    // 将 αβ 电压转换为三个等效的相电压值（基于 60° 坐标系）
    U1 = p->Ubeta;                                         // U1 = Uβ
    U2 = (0.866f * p->Ualpha) - (0.5f * p->Ubeta);         // U2 = √3/2 * Uα - 1/2 * Uβ
    U3 = (-0.866f * p->Ualpha) - (0.5f * p->Ubeta);        // U3 = -√3/2 * Uα - 1/2 * Uβ

    // 根据正负确定三位二进制码（A,B,C）
    if (U1 > 0) { A = 1; } else { A = 0; }
    if (U2 > 0) { B = 1; } else { B = 0; }
    if (U3 > 0) { C = 1; } else { C = 0; }
    N = 4 * C + 2 * B + A;                                  // 扇区编号 1~6

    /* X、Y、Z 和 T1、T2 均使用半周期计数，省去后续的除以 2。 */
    alpha = p->Svpwm.AlphaGain * p->Ualpha;
    beta = p->Svpwm.BetaGain * p->Ubeta;
    X = beta + beta;
    Y = alpha + beta;
    Z = beta - alpha;

    // ========== 3. 根据扇区分配 T1, T2 ==========
    switch (N)
    {
        case 3: { T1 = -Z; T2 =  X; } break;
        case 1: { T1 =  Z; T2 =  Y; } break;
        case 5: { T1 =  X; T2 = -Y; } break;
        case 4: { T1 = -X; T2 =  Z; } break;
        case 6: { T1 = -Y; T2 = -Z; } break;
        case 2: { T1 =  Y; T2 = -X; } break;
        default: { T1 = 0; T2 = 0; } break;
    }

    /* 保留原扇区系数，避免边界附近微小的负作用时间转为无符号数。 */
    if (T1 < 0.0f) T1 = 0.0f;
    if (T2 < 0.0f) T2 = 0.0f;
    sum = T1 + T2;

    /* 过调制时两个矢量共用同一缩放比例。 */
    if (sum > p->Svpwm.HalfLimit)
    {
        scale = p->Svpwm.HalfLimit / sum;
        T1 *= scale;
        T2 *= scale;
        sum = p->Svpwm.HalfLimit;
    }

    /* 保留逐段截断，避免 Ta、Tb 转回浮点数再累加。 */
    Ta = (u16)((p->Svpwm.HalfCycle - sum) * 0.5f);
    Tb = Ta + (u16)T1;
    Tc = Tb + (u16)T2;

    // ========== 6. 根据扇区将 Ta, Tb, Tc 映射到三相占空比 ==========
    switch (N)
    {
        case 3:
            p->DutyCycleA = Ta;
            p->DutyCycleB = Tb;
            p->DutyCycleC = Tc;
            break;
        case 1:
            p->DutyCycleA = Tb;
            p->DutyCycleB = Ta;
            p->DutyCycleC = Tc;
            break;
        case 5:
            p->DutyCycleA = Tc;
            p->DutyCycleB = Ta;
            p->DutyCycleC = Tb;
            break;
        case 4:
            p->DutyCycleA = Tc;
            p->DutyCycleB = Tb;
            p->DutyCycleC = Ta;
            break;
        case 6:
            p->DutyCycleA = Tb;
            p->DutyCycleB = Tc;
            p->DutyCycleC = Ta;
            break;
        case 2:
            p->DutyCycleA = Ta;
            p->DutyCycleB = Tc;
            p->DutyCycleC = Tb;
            break;
        default:
            p->DutyCycleA = Ta;
            p->DutyCycleB = Tb;
            p->DutyCycleC = Tc;
            break;
    }
}
