#ifndef SENSORUSE_H
#define SENSORUSE_H

#include "pid_drv.h"
#include "foc_drv.h"
#include "param.h"


///* 有感电流开环控制 */

void Current_Open_Loop(void);
void Current_Close_Loop(void);
void Speed_Closed_Loop(void);



#endif



