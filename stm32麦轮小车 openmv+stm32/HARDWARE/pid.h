#ifndef __PID_H
#define __PID_H


#include "stm32f10x.h"
#include <math.h>

#define PWM_MAX 900
#define PWM_MIN -900

int16_t Speed_PID1(int16_t target, int16_t real);
int16_t Speed_PID2(int16_t target, int16_t real);
int16_t Speed_PID3(int16_t target, int16_t real);
int16_t Speed_PID4(int16_t target, int16_t real);

void Speed_PID_Reset(void);
void PID_Calc_Task(void);

extern volatile int16_t target_speed_left1;
extern volatile int16_t target_speed_right2;
extern volatile int16_t target_speed_left3;
extern volatile int16_t target_speed_right4;


#endif
