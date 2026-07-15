#include "motor56.h"

// ========== 引脚定义 ==========
// PWM 输出引脚（TIM8 通道）
#define MOTOR5_PWM_PIN   GPIO_Pin_6    // PC6 -> TIM8_CH1
#define MOTOR6_PWM_PIN   GPIO_Pin_9    // PC9 -> TIM8_CH4

// 电机5 方向控制引脚
#define MOTOR5_DIR1_PIN  GPIO_Pin_4    // PA4
#define MOTOR5_DIR2_PIN  GPIO_Pin_1    // PB1

// 电机6 方向控制引脚
#define MOTOR6_DIR1_PIN  GPIO_Pin_12   // PB12
#define MOTOR6_DIR2_PIN  GPIO_Pin_13   // PB13

// PWM 频率参数（10kHz）
#define PWM_PERIOD       899
#define PWM_PRESCALER    7

/**
 * @brief  初始化电机5、6的PWM及方向引脚
 */
void Motor56_Init(void)
{
    // ========== 1. 开启时钟 ==========
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8 | RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC | 
                           RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;

    // ========== 2. PWM 引脚配置为复用推挽输出 ==========
    // PC6 (TIM8_CH1) -> 电机5
    GPIO_InitStructure.GPIO_Pin   = MOTOR5_PWM_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    // PC9 (TIM8_CH4) -> 电机6
    GPIO_InitStructure.GPIO_Pin   = MOTOR6_PWM_PIN;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    // ========== 3. 方向引脚配置为推挽输出 ==========
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    // 电机5 方向 PA4
    GPIO_InitStructure.GPIO_Pin = MOTOR5_DIR1_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOA, MOTOR5_DIR1_PIN);

    // 电机5 方向 PB1
    GPIO_InitStructure.GPIO_Pin = MOTOR5_DIR2_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOB, MOTOR5_DIR2_PIN);

    // 电机6 方向 PB12, PB13
    GPIO_InitStructure.GPIO_Pin = MOTOR6_DIR1_PIN | MOTOR6_DIR2_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOB, MOTOR6_DIR1_PIN | MOTOR6_DIR2_PIN);

    // ========== 4. TIM8 时基配置 ==========
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_TimeBaseStructure.TIM_Period        = PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler     = PWM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM8, &TIM_TimeBaseStructure);

    // ========== 5. PWM 通道配置 (CH1, CH4) ==========
    TIM_OCInitTypeDef TIM_OCInitStructure;
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(TIM8, &TIM_OCInitStructure);   // 电机5 (CH1)
    TIM_OC1PreloadConfig(TIM8, TIM_OCPreload_Enable);

    TIM_OC4Init(TIM8, &TIM_OCInitStructure);   // 电机6 (CH4)
    TIM_OC4PreloadConfig(TIM8, TIM_OCPreload_Enable);

    // ========== 6. 高级定时器主输出使能 ==========
    TIM_CtrlPWMOutputs(TIM8, ENABLE);

    // ========== 7. 启动定时器 ==========
    TIM_Cmd(TIM8, ENABLE);
}

/**
 * @brief  设置电机5速度
 * @param  speed  正值正转，负值反转，范围 0~999
 */
void Motor5_SetSpeed(int16_t speed)
{
    uint16_t duty;
    if (speed >= 0)
    {
        GPIO_SetBits(GPIOA, MOTOR5_DIR1_PIN);
        GPIO_ResetBits(GPIOB, MOTOR5_DIR2_PIN);
        duty = (uint16_t)speed;
    }
    else
    {
        GPIO_ResetBits(GPIOA, MOTOR5_DIR1_PIN);
        GPIO_SetBits(GPIOB, MOTOR5_DIR2_PIN);
        duty = (uint16_t)(-speed);
    }
    if (duty > PWM_PERIOD) duty = PWM_PERIOD;
    TIM_SetCompare1(TIM8, duty);
}

/**
 * @brief  设置电机6速度
 * @param  speed  正值正转，负值反转，范围 0~999
 */
void Motor6_SetSpeed(int16_t speed)
{
    uint16_t duty;
    if (speed >= 0)
    {
        GPIO_SetBits(GPIOB, MOTOR6_DIR1_PIN);
        GPIO_ResetBits(GPIOB, MOTOR6_DIR2_PIN);
        duty = (uint16_t)speed;
    }
    else
    {
        GPIO_ResetBits(GPIOB, MOTOR6_DIR1_PIN);
        GPIO_SetBits(GPIOB, MOTOR6_DIR2_PIN);
        duty = (uint16_t)(-speed);
    }
    if (duty > PWM_PERIOD) duty = PWM_PERIOD;
    TIM_SetCompare4(TIM8, duty);
}
