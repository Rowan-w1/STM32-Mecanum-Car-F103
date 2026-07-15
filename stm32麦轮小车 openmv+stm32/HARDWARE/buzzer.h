#ifndef __BUZZER_H
#define __BUZZER_H

#include "stm32f10x.h"

#define BUZZER_CLK        RCC_APB2Periph_GPIOC
#define BUZZER_GPIO_PIN   GPIO_Pin_8
#define BUZZER_GPIO_PORT  GPIOC

#define BUZZER_OFF         GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN)
#define BUZZER_ON        GPIO_ResetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN)

void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_Beep(uint32_t ms);

#endif
