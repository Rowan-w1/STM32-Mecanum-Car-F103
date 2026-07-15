#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"   // 定义 uint8_t, int16_t 等类型

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t MPU6050_ReadReg(uint8_t RegAddress);
void MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);

// 声明航向角更新函数（定义在 MPU6050.c 中）
void UpdateYawAngle(float gx, float gy, float gz, float ax, float ay, float az);

// 声明 yaw 全局变量
extern float yaw;

#endif
