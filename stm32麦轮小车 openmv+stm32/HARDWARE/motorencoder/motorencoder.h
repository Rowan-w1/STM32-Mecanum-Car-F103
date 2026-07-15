#ifndef __MOTORENCODER_H
#define __MOTORENCODER_H

#include "stm32f10x.h"
#include <math.h>



void Encoder1_Init(void);
int16_t Encoder1_Get(void);
void Encoder2_Init(void);
int16_t Encoder2_Get(void);
void Encoder3_Init(void);
int16_t Encoder3_Get(void);
void Encoder4_Init(void);
int16_t Encoder4_Get(void);



void MOTOR_GPIO_Init(void);
void Set_Mecanum(int16_t M1, int16_t M2, int16_t M3, int16_t M4);


#endif
