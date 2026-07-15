#ifndef __UI_MGR_H
#define __UI_MGR_H

#include "stm32f10x.h"

void UI_Init(void);
void UI_DrawStatic(void);
void UI_ShowLink(uint8_t ok);   // ok=1 显示连接成功(Link: OK)，ok=0 显示未连接(Link: --)

// 显示发送数据（第2行 TX:），字符串形式
void UI_ShowTxData(uint8_t *data, uint8_t len);

// 收到 OpenMV 转发文本（RxPacket[0]==0x02）时调用：
// 把当前文本移入“上一条”缓冲（第4行 previous:），并把新文本写入最新缓冲（第3行 RT:）
void UI_UpdateRxText(uint8_t *text);

// 收到小车状态帧（RxPacket[0]==0x01）时调用：字符串为 "M<模式> S<速度1>..<速度4>"
// 显示在第4行 ST: 后
void UI_UpdateStatus(const char* status);

void UI_Blink(uint8_t line, uint8_t col, const char* str);

#endif
