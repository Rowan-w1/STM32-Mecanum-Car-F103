#include "Key.h"
#include "Delay.h"  

#define KEY_UP_PORT       GPIOB
#define KEY_UP_PIN        GPIO_Pin_9

#define KEY_RIGHT_PORT    GPIOB
#define KEY_RIGHT_PIN     GPIO_Pin_1

#define KEY_DOWN_PORT     GPIOC
#define KEY_DOWN_PIN      GPIO_Pin_15

#define KEY_LEFT_PORT     GPIOB
#define KEY_LEFT_PIN      GPIO_Pin_0

#define KEY_A_PORT        GPIOA
#define KEY_A_PIN         GPIO_Pin_6

#define KEY_B_PORT        GPIOC
#define KEY_B_PIN         GPIO_Pin_13

#define KEY_B_PLUS_PORT   GPIOC
#define KEY_B_PLUS_PIN    GPIO_Pin_14

#define KEY_A_PLUS_PORT   GPIOA
#define KEY_A_PLUS_PIN    GPIO_Pin_7

void Key_Init(void)
{
    // 使能 GPIOA、GPIOB、GPIOC 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);
    
    // 注意：PC13/PC14/PC15 属于备份域，需先使能 PWR 与 BKP 时钟并关闭相关占用
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    BKP_TamperPinCmd(DISABLE);               // 关闭 Tamper 引脚功能
    BKP_RTCOutputConfig(BKP_RTCOutputSource_None); // 关闭 RTC 输出
    RCC_LSEConfig(RCC_LSE_OFF);              // 关闭外部低速时钟，避免占用 PC14/PC15
    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;   // 上拉输入
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    
    GPIO_InitStructure.GPIO_Pin = KEY_UP_PIN;
    GPIO_Init(KEY_UP_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_RIGHT_PIN;
    GPIO_Init(KEY_RIGHT_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_DOWN_PIN;
    GPIO_Init(KEY_DOWN_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_LEFT_PIN;
    GPIO_Init(KEY_LEFT_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_A_PIN;
    GPIO_Init(KEY_A_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_B_PIN;
    GPIO_Init(KEY_B_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_B_PLUS_PIN;
    GPIO_Init(KEY_B_PLUS_PORT, &GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Pin = KEY_A_PLUS_PIN;
    GPIO_Init(KEY_A_PLUS_PORT, &GPIO_InitStructure);
}

// 边沿触发：等待按下并松开后才返回，自带消抖；用于一次性动作
static uint8_t Key_Check(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin, uint8_t KeyNum)
{
    if (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == 0)  // 按下，低电平有效
    {
        Delay_ms(20);  // 消抖
        if (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == 0)
        {
            while (GPIO_ReadInputDataBit(GPIOx, GPIO_Pin) == 0); // 等待松手
            Delay_ms(20);
            return KeyNum;
        }
    }
    return 0;
}

uint8_t Key_GetNum(void)
{
    uint8_t key = 0;
    
    key = Key_Check(KEY_UP_PORT, KEY_UP_PIN, KEY_UP);
    if (key) return key;
    
    key = Key_Check(KEY_RIGHT_PORT, KEY_RIGHT_PIN, KEY_RIGHT);
    if (key) return key;
    
    key = Key_Check(KEY_DOWN_PORT, KEY_DOWN_PIN, KEY_DOWN);
    if (key) return key;
    
    key = Key_Check(KEY_LEFT_PORT, KEY_LEFT_PIN, KEY_LEFT);
    if (key) return key;
    
    key = Key_Check(KEY_A_PORT, KEY_A_PIN, KEY_A);
    if (key) return key;
    
    key = Key_Check(KEY_B_PORT, KEY_B_PIN, KEY_B);
    if (key) return key;
    
    key = Key_Check(KEY_B_PLUS_PORT, KEY_B_PLUS_PIN, KEY_B_PLUS);
    if (key) return key;
    
    key = Key_Check(KEY_A_PLUS_PORT, KEY_A_PLUS_PIN, KEY_A_PLUS);
    if (key) return key;
    
    return 0; // 无按键
}

// 电平读取：非阻塞、不等待松手。用于“持续连发”——
// 按住某键 -> 一直返回该键编号；全部松开 -> 返回 0（主循环据此发空闲帧 '2'）
// 若多个键同时按，返回扫描顺序靠前的那个
uint8_t Key_GetPressed(void)
{
    if (GPIO_ReadInputDataBit(KEY_UP_PORT,     KEY_UP_PIN)     == 0) return KEY_UP;
    if (GPIO_ReadInputDataBit(KEY_RIGHT_PORT,  KEY_RIGHT_PIN)  == 0) return KEY_RIGHT;
    if (GPIO_ReadInputDataBit(KEY_DOWN_PORT,   KEY_DOWN_PIN)   == 0) return KEY_DOWN;
    if (GPIO_ReadInputDataBit(KEY_LEFT_PORT,   KEY_LEFT_PIN)   == 0) return KEY_LEFT;
    if (GPIO_ReadInputDataBit(KEY_A_PORT,      KEY_A_PIN)      == 0) return KEY_A;
    if (GPIO_ReadInputDataBit(KEY_B_PORT,      KEY_B_PIN)      == 0) return KEY_B;
    if (GPIO_ReadInputDataBit(KEY_B_PLUS_PORT, KEY_B_PLUS_PIN) == 0) return KEY_B_PLUS;
    if (GPIO_ReadInputDataBit(KEY_A_PLUS_PORT, KEY_A_PLUS_PIN) == 0) return KEY_A_PLUS;
    return 0; // 无按键
}
