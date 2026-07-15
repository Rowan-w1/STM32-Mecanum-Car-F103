#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"

// 20ms 定时标志：由 TIM2 中断置 1，遥控主循环读取后清 0
// volatile：ISR 与主循环共享，禁止编译器优化
extern volatile uint8_t g_sendFlag;

// 初始化 TIM2，产生 20ms 周期中断
// 系统时钟 72MHz，APB1=36MHz，TIM2 时钟 = 2*APB1 = 72MHz
//   分频 (7200-1) -> 计数时钟 10kHz(0.1ms)，周期 (200-1) -> 200*0.1ms = 20ms
// 若系统时钟不是 72MHz，按 定时 = (PSC+1)*(ARR+1)/TIMx_CLK 调整 PSC/ARR
void Timer_Init(void);

#endif
