#ifndef __MOTOR56_H
#define __MOTOR56_H

#include "stm32f10x.h"

void Motor56_Init(void);
void Motor5_SetSpeed(int16_t speed);   // 正值正转，负值反转，绝对值 0~999
void Motor6_SetSpeed(int16_t speed);

#endif
