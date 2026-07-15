#include "stm32f10x.h"
#include "Delay.h"

// 全局变量：用于配置延时的计数周期（72MHz系统时钟下，1us计数1次）
static uint32_t g_fac_us = 72;  // 72MHz / 1MHz = 72，对应1us延时

/**
 * @brief  延时初始化（必须在main函数中调用，解决implicitly declared报错）
 * @param  SYSCLK: 系统时钟频率，单位MHz（STM32F103默认72MHz）
 * @retval 无
 */
void Delay_Init(void)
{
    // 配置SysTick定时器时钟源为HCLK（72MHz）
    SysTick->CTRL &= ~SysTick_CTRL_CLKSOURCE_Msk;
    SysTick->CTRL |= SysTick_CTRL_CLKSOURCE_Msk;
    
    // 计算延时系数
    g_fac_us = 72;    // 72MHz下，1us需要计数72次
}

/**
 * @brief  微秒级延时
 * @param  xus: 延时时间，单位us，范围：0~798915us
 * @retval 无
 */
void Delay_us(uint32_t xus)
{
    uint32_t ticks = xus * g_fac_us; // 计算需要的计数次数
    uint32_t start = SysTick->VAL;  // 记录初始计数值
    
    // 等待计数完成
    while((start - SysTick->VAL) < ticks);
}

/**
 * @brief  毫秒级延时
 * @param  xms: 延时时间，单位ms，范围：0~798ms
 * @retval 无
 */
void Delay_ms(uint32_t xms)
{
    uint32_t i;
    for(i = 0; i < xms; i++)
    {
        Delay_us(1000); // 1ms = 1000us
    }
}

/**
 * @brief  秒级延时（修正命名，原Delay_s改为Delay_s，统一规范）
 * @param  xs: 延时时间，单位s
 * @retval 无
 */
void Delay_s(uint32_t xs)
{
    uint32_t i;
    for(i = 0; i < xs; i++)
    {
        Delay_ms(1000); // 1s = 1000ms
    }
}
