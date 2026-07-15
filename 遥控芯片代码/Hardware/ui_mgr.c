#include "ui_mgr.h"
#include "OLED.h"
#include "Delay.h"
#include <string.h>

// 第3行显示“最新”文本，第4行显示“上一条”文本（历史）
static uint8_t last_tx_text[32];   // 最新 OpenMV 文本，显示在第3行 RT: 后
static uint8_t prev_tx_text[32];   // 上一条 OpenMV 文本，显示在第4行 previous: 后

void UI_Init(void)
{
    OLED_Init();
}

void UI_DrawStatic(void)
{
    OLED_ShowString(1, 1, "Link: --");          // 连接状态，由 UI_ShowLink 更新
    OLED_ShowString(2, 1, "TX:");               // 发送数据标签
    OLED_ShowString(3, 1, "RT:");               // 第3行：最新接收文本标签
    OLED_ShowString(4, 1, "previous:");         // 第4行：上一条文本标签（初始无数据）
}

// 连接状态提示：ok=1 显示 Link: OK，ok=0 显示 Link: --
void UI_ShowLink(uint8_t ok)
{
    if (ok)
        OLED_ShowString(1, 6, "OK ");
    else
        OLED_ShowString(1, 6, "-- ");
}

// 显示发送数据，字符串形式，最长约10字符（"TX:"占前4列，第5列起显示）
void UI_ShowTxData(uint8_t *data, uint8_t len)
{
    uint8_t i;
    OLED_ShowString(2, 5, "          ");   // 清掉上一帧数据（最多10字符）
    for (i = 0; i < len && i < 10; i++)
    {
        if (data[i] >= 0x20 && data[i] <= 0x7E)  // 可打印ASCII
            OLED_ShowChar(2, 5 + i, data[i]);
        else
            OLED_ShowChar(2, 5 + i, '.');
    }
}

// 收到 OpenMV 转发文本（RxPacket[0]==0x02）时调用
// 将当前文本移入“上一条”缓冲（第4行），再把新文本写入“最新”缓冲（第3行）
void UI_UpdateRxText(uint8_t *text)
{
    uint8_t i;

    // 1) 当前(旧)文本 -> 上一条缓冲（第4行用）
    memcpy(prev_tx_text, last_tx_text, 32);

    // 2) 新文本 -> 最新缓冲（第3行用）
    memset(last_tx_text, 0, 32);
    strncpy((char*)last_tx_text, (char*)text, 31);

    // 3) 刷新第3行：RT: + 最新文本（清掉上一帧，最多10字符）
    OLED_ShowString(3, 5, "          ");
    for (i = 0; i < 31 && last_tx_text[i] != 0; i++)
    {
        if (last_tx_text[i] >= 0x20 && last_tx_text[i] <= 0x7E)
            OLED_ShowChar(3, 5 + i, last_tx_text[i]);
        else
            OLED_ShowChar(3, 5 + i, '.');
    }

    // 4) 刷新第4行：previous: + 上一条文本（清掉上一帧，最多6字符）
    OLED_ShowString(4, 10, "      ");
    for (i = 0; i < 31 && prev_tx_text[i] != 0; i++)
    {
        if (prev_tx_text[i] >= 0x20 && prev_tx_text[i] <= 0x7E)
            OLED_ShowChar(4, 10 + i, prev_tx_text[i]);
        else
            OLED_ShowChar(4, 10 + i, '.');
    }
}

void UI_Blink(uint8_t line, uint8_t col, const char* str)
{
    OLED_ShowString(line, col, (char*)str);
    Delay_ms(100);
    OLED_ShowString(line, col, "  ");
}

// 收到小车状态帧（RxPacket[0]==0x01）时调用：字符串为 "M<模式> S<速度1> <速度2> <速度3> <速度4>"
// 显示在第4行 ST: 后（清掉上一帧，最多10字符）
void UI_UpdateStatus(const char* status)
{
    uint8_t i;

    OLED_ShowString(4, 5, "          ");   // 清掉上一帧（最多10字符）
    for (i = 0; i < 31 && status[i] != 0; i++)
    {
        if (status[i] >= 0x20 && status[i] <= 0x7E)  // 可打印ASCII
            OLED_ShowChar(4, 5 + i, status[i]);
        else
            OLED_ShowChar(4, 5 + i, '.');
    }
}
