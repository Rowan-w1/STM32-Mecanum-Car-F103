#ifndef __KEY_H
#define __KEY_H

#include "stm32f10x.h"

// 按键编号定义
#define KEY_UP      1
#define KEY_RIGHT   2
#define KEY_DOWN    3
#define KEY_LEFT    4
#define KEY_A       5
#define KEY_B       6
#define KEY_B_PLUS  7   // B+
#define KEY_A_PLUS  8   // A+

void Key_Init(void);
uint8_t Key_GetNum(void);  // 边沿触发：返回按下的按键编号(1-8)，无按键返回0（等待松手）

// 电平读取（非阻塞、不等待松开）：返回当前“按住”的第一个按键(1-8)，无按键返回0
// 用于持续连发：按住某键 -> 一直返回该键；松开 -> 返回0（主循环据此发空闲帧'2'）
uint8_t Key_GetPressed(void);

#endif
