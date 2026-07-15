#include "usart2.h"

// 环形缓冲区变量（必须加 volatile）
static volatile uint8_t rx_buffer[USART2_RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;   // 写入索引
static volatile uint16_t rx_tail = 0;   // 读取索引

// 如果需要使用 printf，重定向 fputc
int fputc(int ch, FILE *f) {
    USART2_SendByte((uint8_t)ch);
    return ch;
}

void USART2_Init(uint32_t baudrate)
{
    // 时钟使能
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);

    // 配置 PA2 (TX) 为复用推挽
    GPIO_InitTypeDef gpio_init;
    gpio_init.GPIO_Pin = GPIO_Pin_2;
    gpio_init.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio_init.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init);

    // 配置 PA3 (RX) 为浮空输入
    gpio_init.GPIO_Pin = GPIO_Pin_3;
    gpio_init.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio_init);

    // USART2 配置
    USART_InitTypeDef usart_init;
    usart_init.USART_BaudRate = baudrate;
    usart_init.USART_WordLength = USART_WordLength_8b;
    usart_init.USART_StopBits = USART_StopBits_1;
    usart_init.USART_Parity = USART_Parity_No;
    usart_init.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &usart_init);

    // 使能接收中断
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    // 使能 USART2
    USART_Cmd(USART2, ENABLE);

    // 配置 NVIC 中断优先级（抢占优先1，子优先0）
    NVIC_InitTypeDef nvic_init;
    nvic_init.NVIC_IRQChannel = USART2_IRQn;
    nvic_init.NVIC_IRQChannelCmd = ENABLE;
    nvic_init.NVIC_IRQChannelPreemptionPriority = 1;
    nvic_init.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&nvic_init);

    // 清空缓冲区
    USART2_ClearBuffer();
}

// 中断服务函数
void USART2_IRQHandler(void)
{
    // 处理接收数据中断
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        uint8_t data = USART_ReceiveData(USART2);
		USART2_SendByte(data);
        // 环形缓冲区写入
        uint16_t next_head = (rx_head + 1) % USART2_RX_BUF_SIZE;
        if (next_head != rx_tail) {       // 缓冲区未满
            rx_buffer[rx_head] = data;
            rx_head = next_head;
        }
        // 清除 RXNE 标志（读取数据会自动清除，但这里显式调用更安全）
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }

    // 处理溢出错误（ORE）
    if (USART_GetFlagStatus(USART2, USART_FLAG_ORE) != RESET) {
        // 先读一次数据寄存器清除 ORE
        USART_ReceiveData(USART2);
        USART_ClearFlag(USART2, USART_FLAG_ORE);
    }
}

void USART2_SendByte(uint8_t data)
{
    // 等待发送数据寄存器为空（TXE）
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    USART_SendData(USART2, data);
}

void USART2_SendString(const char *str)
{
    while (*str) {
        USART2_SendByte((uint8_t)*str++);
    }
}

void USART2_Printf(const char *format, ...)
{
    char buf[128];
    va_list args;
    va_start(args, format);
    vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    USART2_SendString(buf);
}

uint8_t USART2_ReadByte(uint8_t *data)
{
    if (rx_head != rx_tail) {
        *data = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) % USART2_RX_BUF_SIZE;
        return 1;
    }
    return 0;
}

uint16_t USART2_Available(void)
{
    if (rx_head >= rx_tail)
        return rx_head - rx_tail;
    else
        return USART2_RX_BUF_SIZE - (rx_tail - rx_head);
}

void USART2_ClearBuffer(void)
{
    rx_head = 0;
    rx_tail = 0;
}
