#include "Sensoruse.h"
#include "math_drv.h"
#include "param.h"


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
    sys.Foc.Q15.IdLPF += ((sys.Foc.Q15.Id - sys.Foc.Q15.IdLPF) * 3277) >> 15;
    sys.Foc.Q15.IqLPF += ((sys.Foc.Q15.Iq - sys.Foc.Q15.IqLPF) * 3277) >> 15;
    sys.D_Pid_Q15.Fbk = sys.Foc.Q15.IdLPF;
    sys.Q_Pid_Q15.Fbk = sys.Foc.Q15.IqLPF;
    PID_Control_Q15(&sys.D_Pid_Q15);
    PID_Control_Q15(&sys.Q_Pid_Q15);
    sys.Foc.Q15.Ud = sys.D_Pid_Q15.Out;
    sys.Foc.Q15.Uq = sys.Q_Pid_Q15.Out;
    IPark_Transform_Q15(&sys.Foc);
    Calculate_SVPWM_Q15(&sys.Foc);
}

