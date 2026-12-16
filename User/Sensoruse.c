#include "Sensoruse.h"
#include "math_drv.h"
#include "param.h"

/* Keep fractional mA in the feedback state. Shift avoids 64-bit software div. */
static inline s32 Current_Filter_Q15(s32 sample_mA, s32 *state)
{
    int64_t delta = ((int64_t)sample_mA << 15) - *state;
    int64_t next = *state + ((delta * 3277) >> 15);
    if (next > INT32_MAX) next = INT32_MAX;
    if (next < INT32_MIN) next = INT32_MIN;
    *state = (s32)next;
    return (s32)((next + 16384) >> 15);
}


/* 电压开环控制 */
void Current_Open_Loop(void)
{
    Electrical_Angle_Generator();
    Calculate_Sin_Cos(AnglePu,&sys.Foc.SinVal,&sys.Foc.CosVal);
    IPark_Transform(&sys.Foc);
    Calculate_SVPWM(&sys.Foc);
}




void Current_Close_Loop(void)
{
    sys.Foc.Q15.Iu = sys.Adc.Iu_mA;
    sys.Foc.Q15.Iv = sys.Adc.Iv_mA;
    sys.Foc.Q15.Iw = sys.Adc.Iw_mA;
    Calculate_Sin_Cos_Q15(sys.Encoder.ElecRaw >> 2,
                          &sys.Foc.Q15.SinVal, &sys.Foc.Q15.CosVal);
    Clark_Transform_Q15(&sys.Foc);
    Park_Transform_Q15(&sys.Foc);
    sys.Foc.Q15.IdLPF = Current_Filter_Q15(sys.Foc.Q15.Id, &sys.Foc.Q15.IdFilterQ15);
    sys.Foc.Q15.IqLPF = Current_Filter_Q15(sys.Foc.Q15.Iq, &sys.Foc.Q15.IqFilterQ15);
    sys.D_Pid_Q15.Fbk = sys.Foc.Q15.IdLPF;
    sys.Q_Pid_Q15.Fbk = sys.Foc.Q15.IqLPF;
    PID_Control_Q15(&sys.D_Pid_Q15);
    PID_Control_Q15(&sys.Q_Pid_Q15);
    sys.Foc.Q15.Ud = sys.D_Pid_Q15.Out;
    sys.Foc.Q15.Uq = sys.Q_Pid_Q15.Out;
    IPark_Transform_Q15(&sys.Foc);
    Calculate_SVPWM_Q15(&sys.Foc);
}

void Speed_Closed_Loop(void)
{
    sys.Motor.SpeedCnt++;
    if (sys.Motor.SpeedCnt == 1U)
    {
        Speed_Calc_PLL(&sys.Encoder, &sys.Speed_PLL);
    }
    else if (sys.Motor.SpeedCnt == 2U)
    {
        sys.Speed_Pid.Fbk = sys.Speed_PLL.MechanicalSpeed;
        sys.Speed_Pid.Ref = Speed_Ramp_Calc(&sys.Speed_Ramp);
        PID_Control(&sys.Speed_Pid);

        sys.D_Pid_Q15.Ref = 0;
        sys.Q_Pid_Q15.Ref = (s32)sys.Speed_Pid.Out;
    }
    else if (sys.Motor.SpeedCnt >= SPEED_DIV)
    {
        sys.Motor.SpeedCnt = 0U;
    }

    Current_Close_Loop();
}
