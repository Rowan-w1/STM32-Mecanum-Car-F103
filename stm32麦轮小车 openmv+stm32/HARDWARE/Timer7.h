#ifndef __TIMER7_H
#define __TIMER7_H

#include "stm32f10x.h"

// 全局变量，用于记录 5ms 中断次数
extern volatile uint32_t Timer7_5ms_Count;

void Timer7_Init(void);
uint32_t GetTick_ms(void);
void Delay_ms_Timer7(uint32_t ms);

#endif
