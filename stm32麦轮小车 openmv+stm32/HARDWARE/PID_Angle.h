#ifndef __PID_ANGLE_H
#define __PID_ANGLE_H

#include "stm32f10x.h"

extern float target_yaw_deg;
extern float current_yaw_deg;
extern float angle_error_deg;

// c改了: 可调参数（详见 PID_Angle.c）
extern float ANGLE_KP;
extern float ANGLE_KI;
extern float ANGLE_KD;
extern float ANGLE_DEADBAND;
extern float ANGLE_OUT_MAX;
extern float ANGLE_I_MAX;

void PID_Angle_Init(void);
float PID_Angle_Run(void);

#endif
