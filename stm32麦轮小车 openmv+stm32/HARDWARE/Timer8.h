#ifndef __TIMER8_H
#define __TIMER8_H

#include "stm32f10x.h"

void Timer8_PWM_Init(uint16_t period, uint16_t prescaler);
void Motor1_SetDuty(uint16_t duty);   // duty: 0~999
void Motor2_SetDuty(uint16_t duty);

#endif
