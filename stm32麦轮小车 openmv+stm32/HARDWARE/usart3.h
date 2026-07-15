#ifndef __USART3_H
#define __USART3_H

#include "stm32f10x.h"
#include <stdio.h>

void USART3_Init(uint32_t baudrate);
void USART3_SendByte(uint8_t data);
void USART3_SendString(char *str);
void USART3_Printf(char *format, ...);

// 如果需要接收，可以添加以下函数
uint8_t USART3_ReadByte(uint8_t *data);
uint16_t USART3_Available(void);

#endif
