#include "motorencoder.h"
#include "TIM1_PWM.h"
#include <stdio.h>



void Encoder1_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_PinRemapConfig(GPIO_PartialRemap1_TIM2, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

    TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);
}

int16_t Encoder1_Get(void)
{
    int16_t Temp = TIM_GetCounter(TIM2);
    TIM_SetCounter(TIM2, 0);
    return Temp;
}


void Encoder2_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_SetCounter(TIM3, 0);
    TIM_Cmd(TIM3, ENABLE);
}

int16_t Encoder2_Get(void)
{
    int16_t temp = TIM_GetCounter(TIM3);
    TIM_SetCounter(TIM3, 0);
    return temp;
}

void Encoder3_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_SetCounter(TIM4, 0);
    TIM_Cmd(TIM4, ENABLE);
} 

int16_t Encoder3_Get(void)
{
    int16_t temp = TIM_GetCounter(TIM4);
    TIM_SetCounter(TIM4, 0);
    return temp;
}

void Encoder4_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_TimeBaseInitStructure.TIM_Period = 65535;
    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;
    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM5, &TIM_TimeBaseInitStructure);

    TIM_EncoderInterfaceConfig(TIM5, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising,
                               TIM_ICPolarity_Rising);

    TIM_SetCounter(TIM5, 0);
    TIM_Cmd(TIM5, ENABLE);
}

int16_t Encoder4_Get(void)
{
    int16_t temp = TIM_GetCounter(TIM5);
    TIM_SetCounter(TIM5, 0);
    return temp;
}





// 电机1
#define MOTOR1_IN1_PIN    GPIO_Pin_0
#define MOTOR1_IN2_PIN    GPIO_Pin_1
// 电机2
#define MOTOR2_IN1_PIN    GPIO_Pin_2
#define MOTOR2_IN2_PIN    GPIO_Pin_3
// 电机3
#define MOTOR3_IN1_PIN    GPIO_Pin_4
#define MOTOR3_IN2_PIN    GPIO_Pin_5
// 电机4 (IN1改为PB15，IN2保持PC7)
#define MOTOR4_IN1_PIN    GPIO_Pin_15   // 原来是PC6，改为PB15
#define MOTOR4_IN2_PIN    GPIO_Pin_7    // PC7 不变

// 所有方向引脚组合（注意：PB15单独初始化，这里只含GPIOC的引脚）
#define ALL_MOTOR_IN_PINS  (MOTOR1_IN1_PIN | MOTOR1_IN2_PIN | \
                            MOTOR2_IN1_PIN | MOTOR2_IN2_PIN | \
                            MOTOR3_IN1_PIN | MOTOR3_IN2_PIN | \
                            MOTOR4_IN2_PIN)   // 移除了原来的MOTOR4_IN1_PIN(PC6)


void MOTOR_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 开启 GPIOC 和 GPIOB 以及 AFIO 时钟（AFIO可能其他地方需要，保留）
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    // 1. 初始化GPIOC上的引脚（PC0~PC5, PC7）
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = ALL_MOTOR_IN_PINS;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOC, ALL_MOTOR_IN_PINS);

    // 2. 单独初始化PB15（电机4 IN1）
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_ResetBits(GPIOB, GPIO_Pin_15);
}

void Set_Mecanum(int16_t M1, int16_t M2, int16_t M3, int16_t M4)
{
    uint16_t abs_m1, abs_m2, abs_m3, abs_m4;

    if (M1 >= 0)
    {
        GPIO_SetBits(GPIOC, MOTOR1_IN1_PIN);
        GPIO_ResetBits(GPIOC, MOTOR1_IN2_PIN);
        abs_m1 = (uint16_t)M1;
    }
    else
    {
        GPIO_ResetBits(GPIOC, MOTOR1_IN1_PIN);
        GPIO_SetBits(GPIOC, MOTOR1_IN2_PIN);
        abs_m1 = (uint16_t)(-M1);
    }

    if (M2 >= 0)
    {
        GPIO_SetBits(GPIOC, MOTOR2_IN1_PIN);
        GPIO_ResetBits(GPIOC, MOTOR2_IN2_PIN);
        abs_m2 = (uint16_t)M2;
    }
    else
    {
        GPIO_ResetBits(GPIOC, MOTOR2_IN1_PIN);
        GPIO_SetBits(GPIOC, MOTOR2_IN2_PIN);
        abs_m2 = (uint16_t)(-M2);
    }

    if (M3 >= 0)
    {
        GPIO_SetBits(GPIOC, MOTOR3_IN1_PIN);
        GPIO_ResetBits(GPIOC, MOTOR3_IN2_PIN);
        abs_m3 = (uint16_t)M3;
    }
    else
    {
        GPIO_ResetBits(GPIOC, MOTOR3_IN1_PIN);
        GPIO_SetBits(GPIOC, MOTOR3_IN2_PIN);
        abs_m3 = (uint16_t)(-M3);
    }

    if (M4 >= 0)
    {
        GPIO_SetBits(GPIOB, MOTOR4_IN1_PIN);   // PB15
        GPIO_ResetBits(GPIOC, MOTOR4_IN2_PIN); // PC7
        abs_m4 = (uint16_t)M4;
    }
    else
    {
        GPIO_ResetBits(GPIOB, MOTOR4_IN1_PIN); // PB15
        GPIO_SetBits(GPIOC, MOTOR4_IN2_PIN);   // PC7
        abs_m4 = (uint16_t)(-M4);
    }

    if(abs_m1 > 999) abs_m1 = 999;
    if(abs_m2 > 999) abs_m2 = 999;
    if(abs_m3 > 999) abs_m3 = 999;
    if(abs_m4 > 999) abs_m4 = 999;

    TIM1_SetCH1(abs_m1);
    TIM1_SetCH2(abs_m2);
    TIM1_SetCH3(abs_m3);
    TIM1_SetCH4(abs_m4);
}


