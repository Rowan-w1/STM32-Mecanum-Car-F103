#ifndef __USART2_H
#define __USART2_H

#include "stm32f10x.h"
#include <stdarg.h>
#include <stdio.h>

#define USART2_RX_BUF_SIZE  64      // 接收缓冲区大小

// 初始化 USART2，波特率默认 9600
void USART2_Init(uint32_t baudrate);

// 发送单个字节
void USART2_SendByte(uint8_t data);

// 发送字符串
void USART2_SendString(const char *str);

// 发送格式化字符串（类似 printf）
void USART2_Printf(const char *format, ...);

// 从接收缓冲区读取一个字节（非阻塞）
// 返回值：1 成功，0 无数据
uint8_t USART2_ReadByte(uint8_t *data);

// 获取当前接收缓冲区中的字节数
uint16_t USART2_Available(void);

// 清空接收缓冲区
void USART2_ClearBuffer(void);

#endif
