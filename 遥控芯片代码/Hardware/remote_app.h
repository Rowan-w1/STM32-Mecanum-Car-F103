#ifndef __REMOTE_APP_H
#define __REMOTE_APP_H

#include "stm32f10x.h"

//wireless_mgr.h/c   : 封装NRF24L01的发送/接收，维护成功/失败计数
//ui_mgr.h/c         : 封装OLED显示，提供更新发送/接收状态、数据包显示、闪烁提示等
//remote_app.h/c     : 遥控器应用逻辑，处理按键映射、数据生成、协调无线和UI模块
//main.c             : 简洁的入口，只调用初始化及主循环

void Remote_Init(void);
void Remote_Run(void);

#endif
