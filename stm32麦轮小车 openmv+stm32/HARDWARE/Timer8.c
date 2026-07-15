#include "Timer8.h"

/**
 * @brief  初始化 TIM8 为两路 PWM 输出（通道1、通道2）
 * @param  period    自动重装载值，决定 PWM 频率
 * @param  prescaler 预分频值
 * @note   例：72MHz / (prescaler+1) / (period+1) = PWM频率
 *          若 prescaler=71, period=999 → 72MHz/72/1000 = 1kHz
 *          若 prescaler=7,  period=899 → 72MHz/8/900 = 10kHz
 */
void Timer8_PWM_Init(uint16_t period, uint16_t prescaler)
{
    // ========== 1. 开启时钟 ==========
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8 | RCC_APB2Periph_GPIOA, ENABLE);

    // ========== 2. GPIO 复用配置 (PA5 -> CH1, PA6 -> CH2) ==========
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;      // 复用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // ========== 3. TIM8 时基配置 ==========
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructure.TIM_Period        = period;
    TIM_TimeBaseStructure.TIM_Prescaler     = prescaler;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;       // 高级定时器才有效
    TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

    // ========== 4. PWM 输出通道配置 (CH1, CH2) ==========
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);                 // 先用默认值填充
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;  // PWM 模式1
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;                // 初始占空比 0
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM8, &TIM_OCInitStructure);                // 通道1
    TIM_OC1PreloadConfig(TIM8, TIM_OCPreload_Enable);

    TIM_OC2Init(TIM8, &TIM_OCInitStructure);                // 通道2
    TIM_OC2PreloadConfig(TIM8, TIM_OCPreload_Enable);

    // ========== 5. 高级定时器主输出使能 ==========
    TIM_CtrlPWMOutputs(TIM8, ENABLE);

    // ========== 6. 启动定时器 ==========
    TIM_Cmd(TIM8, ENABLE);
}

/**
 * @brief  设置电机1的占空比（通道1）
 * @param  duty 占空比，范围 0~999
 */
void Motor1_SetDuty(uint16_t duty)
{
    if (duty > 999) duty = 999;
    TIM_SetCompare1(TIM8, duty);
}

/**
 * @brief  设置电机2的占空比（通道2）
 * @param  duty 占空比，范围 0~999
 */
void Motor2_SetDuty(uint16_t duty)
{
    if (duty > 999) duty = 999;
    TIM_SetCompare2(TIM8, duty);
}
