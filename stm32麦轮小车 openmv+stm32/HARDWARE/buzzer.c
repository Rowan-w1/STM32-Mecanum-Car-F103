#include "buzzer.h"
#include "Timer7.h"

static void Buzzer_GPIO_Init(void);

void Buzzer_Init(void)
{
    Buzzer_GPIO_Init();
    BUZZER_OFF; // 上电默认关闭蜂鸣器
}

static void Buzzer_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(BUZZER_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = BUZZER_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(BUZZER_GPIO_PORT, &GPIO_InitStructure);
}

void Buzzer_On(void)
{
    BUZZER_ON;
}

void Buzzer_Off(void)
{
    BUZZER_OFF;
}

void Buzzer_Beep(uint32_t ms)
{
    BUZZER_ON;
    Delay_ms_Timer7(ms);
    BUZZER_OFF;
}
