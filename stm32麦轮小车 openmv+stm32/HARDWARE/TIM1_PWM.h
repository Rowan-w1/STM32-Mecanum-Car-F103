#ifndef __TIM1_PWM_H
#define __TIM1_PWM_H

#include "stm32f10x.h"

void TIM1_PWM_Init(void);
void TIM1_SetCH1(uint16_t pwm);
void TIM1_SetCH2(uint16_t pwm);
void TIM1_SetCH3(uint16_t pwm);
void TIM1_SetCH4(uint16_t pwm);

#endif
