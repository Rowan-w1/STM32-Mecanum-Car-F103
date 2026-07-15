#include "remote_app.h"
#include "Key.h"
#include "wireless_mgr.h"
#include "ui_mgr.h"
#include "Timer.h"
#include "Delay.h"
#include <string.h>

extern uint8_t NRF24L01_TxPacket[WIRELESS_PAYLOAD_SIZE];
extern uint8_t NRF24L01_RxPacket[WIRELESS_PAYLOAD_SIZE];

static uint16_t linkKeepTimer = 0;   // 连接保持计时（每次有效通信置 100，主循环约每 20ms 减1 -> 约 2s 超时）

// 按键编号 -> 小车指令字符（与小车 HandleNRFCommands() 对应）
static uint8_t KeyToCmd(uint8_t key)
{
    switch (key)
    {
        case KEY_UP:      return '1'; // 前进
        case KEY_DOWN:    return '3'; // 后退
        case KEY_LEFT:    return '4'; // 左移
        case KEY_RIGHT:   return '5'; // 右移
        case KEY_A:       return '2'; // 停止
        case KEY_B:       return '6'; // 左转
        case KEY_B_PLUS:  return '7'; // 右转
        case KEY_A_PLUS:  return '8'; // 发射
        default:          return '2'; // 兜底：停止
    }
}

static void DoReceive(void);

void Remote_Init(void)
{
    SystemInit();

    Key_Init();
    Wireless_Init();
    UI_Init();
    UI_DrawStatic();
    Timer_Init();          // 启动 20ms 定时，ISR 每 20ms 置 g_sendFlag=1

    memset(NRF24L01_TxPacket, 0, WIRELESS_PAYLOAD_SIZE);
    memset(NRF24L01_RxPacket, 0, WIRELESS_PAYLOAD_SIZE);
}

void Remote_Run(void)
{
    // 1) 每 20ms（定时器置位）发一帧“当前状态”：按住某键就发对应指令，松开发 '2'(空闲/停止)
    if (g_sendFlag)
    {
        g_sendFlag = 0;

        uint8_t key = Key_GetPressed();                // 当前按住的键（非阻塞）
        uint8_t cmd = (key == 0) ? '2' : KeyToCmd(key);

        memset(NRF24L01_TxPacket, 0, WIRELESS_PAYLOAD_SIZE); // 32字节包，其余补0
        NRF24L01_TxPacket[0] = cmd;

        Wireless_Send();                               // 发完 NRF 自动回 RX 模式

        UI_ShowTxData(NRF24L01_TxPacket, 1);

        // 被小车 ACK 说明链路已通，维持连接指示约 2s
        if (Wireless_GetLastSendFlag() == 1)
            linkKeepTimer = 100;
    }

    // 2) 发送间隙持续轮询 RX，接住小车回传（0x01 状态帧 / 0x02 二维码文本）
    //    主循环很空，会一直轮询；小车在收到指令约 1ms 内回帧，不会被漏掉
    DoReceive();

    // 3) 连接状态指示
    if (linkKeepTimer > 0)
        linkKeepTimer--;
    UI_ShowLink(linkKeepTimer > 0);
}

// 接收小车回传
static void DoReceive(void)
{
    uint8_t flag = Wireless_Receive();
    if (flag == 1)
    {
        uint8_t type = NRF24L01_RxPacket[0];
        if (type == 0x02)
        {
            // OpenMV 转发文本（二维码）：显示在第3行 QR: 后
            UI_UpdateRxText(&NRF24L01_RxPacket[1]);
        }
        else if (type == 0x01)
        {
            // 状态帧："M<模式> S<速度1> <速度2> <速度3> <速度4>"：显示在第4行 ST: 后
            UI_UpdateStatus((char*)&NRF24L01_RxPacket[1]);
        }
        // 收到小车任何回传都说明链路已通
        linkKeepTimer = 100;
    }
}
