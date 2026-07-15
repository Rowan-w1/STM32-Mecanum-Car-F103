#include "usart3.h"
#include <stdarg.h>

// 接收环形缓冲区（可选，如果只需要发送可以简化）
#define RX_BUF_SIZE  64
static volatile uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

void USART3_Init(uint32_t baudrate)
{
    // 1. 时钟使能
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);

    // 2. 部分重映射 USART3 到 PC10/PC11
    GPIO_PinRemapConfig(GPIO_PartialRemap_USART3, ENABLE);

    // 3. 配置 PC10 (TX) 为复用推挽输出
    GPIO_InitTypeDef gpio_init;
    gpio_init.GPIO_Pin = GPIO_Pin_10;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &gpio_init);

    // 4. 配置 PC11 (RX) 为浮空输入
    gpio_init.GPIO_Pin = GPIO_Pin_11;
    gpio_init.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gpio_init);

    // 5. USART3 参数配置
    USART_InitTypeDef usart_init;
    usart_init.USART_BaudRate = baudrate;
    usart_init.USART_WordLength = USART_WordLength_8b;
    usart_init.USART_StopBits = USART_StopBits_1;
    usart_init.USART_Parity = USART_Parity_No;
    usart_init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART3, &usart_init);

    // 6. 使能接收中断（如果需要接收 OpenMV 数据）
    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

    // 7. NVIC 配置
    NVIC_InitTypeDef nvic_init;
    nvic_init.NVIC_IRQChannel = USART3_IRQn;
    nvic_init.NVIC_IRQChannelCmd = ENABLE;
    nvic_init.NVIC_IRQChannelPreemptionPriority = 2;   // 根据你的系统调整
    nvic_init.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&nvic_init);

    // 8. 使能 USART3
    USART_Cmd(USART3, ENABLE);

    // 清空接收缓冲区
    rx_head = 0;
    rx_tail = 0;
}

// 发送单字节
void USART3_SendByte(uint8_t data)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, data);
}

// 发送字符串
void USART3_SendString(char *str)
{
    while (*str) {
        USART3_SendByte((uint8_t)*str++);
    }
}

// 格式化打印
void USART3_Printf(char *format, ...)
{
    char buf[128];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    USART3_SendString(buf);
}

// 接收一个字节（非阻塞，从环形缓冲区读取）
uint8_t USART3_ReadByte(uint8_t *data)
{
    if (rx_head != rx_tail) {
        *data = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
        return 1;
    }
    return 0;
}

// 查询缓冲区中待读取字节数
uint16_t USART3_Available(void)
{
    if (rx_head >= rx_tail)
        return rx_head - rx_tail;
    else
        return RX_BUF_SIZE - (rx_tail - rx_head);
}

// USART3 中断服务函数
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        uint8_t data = USART_ReceiveData(USART3);
        // 环形缓冲区写入
        uint16_t next_head = (rx_head + 1) % RX_BUF_SIZE;
        if (next_head != rx_tail) {
            rx_buf[rx_head] = data;
            rx_head = next_head;
        }
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
    // 处理溢出错误（可选）
    if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET) {
        USART_ReceiveData(USART3);
        USART_ClearFlag(USART3, USART_FLAG_ORE);
    }
}

