#include "Timer7.h"

// 5ms 计数变量定义
volatile uint32_t Timer7_5ms_Count = 0;

/**
 * @brief  TIM7 初始化：5ms 定时中断
 * @note   定时器时钟 72MHz，预分频 7200，自动重装 50
 *         中断频率 = 72MHz / 7200 / 50 = 200Hz → 5ms
 */
void Timer7_Init(void)
{
    // ======================== 基本定时器 TIM7 → 挂在 APB1 总线 ========================
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;

    // ======================== 定时时间配置（5ms 中断） ========================
    TIM_TimeBaseInitStructure.TIM_Period = 50 - 1;          // 自动重装载值
    TIM_TimeBaseInitStructure.TIM_Prescaler = 7200 - 1;     // 预分频
    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;    // 基本定时器无此成员，可省略
    TIM_TimeBaseInit(TIM7, &TIM_TimeBaseInitStructure);

    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 基本定时器没有 TIM_CtrlPWMOutputs 函数，直接使能定时器
    TIM_Cmd(TIM7, ENABLE);
}

/**
 * @brief  获取系统毫秒时间（基于 5ms 计数）
 * @return 当前毫秒数
 */
uint32_t GetTick_ms(void)
{
    return Timer7_5ms_Count * 5;
}

/**
 * @brief  毫秒级阻塞延迟（基于 5ms 计数）
 * @param  ms 需要延迟的毫秒数
 */
void Delay_ms_Timer7(uint32_t ms)
{
    uint32_t start = Timer7_5ms_Count;
    uint32_t ticks = (ms + 4) / 5;   // 转换为 5ms 计数值，向上取整
    while ((Timer7_5ms_Count - start) < ticks);
}

