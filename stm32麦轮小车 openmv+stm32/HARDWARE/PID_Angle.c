#include "PID_Angle.h"
#include "MPU6050.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

extern float yaw;                 // MPU6050.c 中积分得到的航向(弧度)
extern float target_yaw_deg;      // main.c 中设定的目标航向(度)

float current_yaw_deg = 0.0f;
float angle_error_deg = 0.0f;

float ANGLE_KP       = 1.0f;   // 比例增益（比1.6略降，减少过冲）
float ANGLE_KI       = 0.0f;   // 先置0。积分会在持续偏差时饱和，回正后持续输出导致左右摆；如地面不平需抗扰再加 0.1~0.2
float ANGLE_KD       = 1.5f;  // 微分阻尼，抑制过冲/振荡（本次修复的核心）
float ANGLE_DEADBAND = 0.5f;   // 死区(度)，避免小角度抖动
float ANGLE_OUT_MAX  = 35.0f;  // 旋转上限调小，避免大偏角时转太快而过冲
float ANGLE_I_MAX    = 40.0f;  // 积分限幅

static float integ   = 0.0f;
static float last_err = 0.0f;
static uint8_t inited = 0;

void PID_Angle_Init(void)
{
    integ = 0.0f;
    last_err = 0.0f;
    inited = 1;
}

float PID_Angle_Run(void)
{
    if (!inited) PID_Angle_Init();

    float yaw_deg = yaw * 180.0f / M_PI;

    float err = target_yaw_deg - yaw_deg;
    while (err >  180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;

    // 死区
    if (fabsf(err) < ANGLE_DEADBAND) err = 0.0f;

    if (fabsf(err) < ANGLE_DEADBAND) {
        integ = 0.0f;
    } else {
        integ += err;
        if (integ >  ANGLE_I_MAX) integ =  ANGLE_I_MAX;
        if (integ < -ANGLE_I_MAX) integ = -ANGLE_I_MAX;
    }

    float deriv = err - last_err;
    last_err = err;

    float out = ANGLE_KP * err + ANGLE_KI * integ + ANGLE_KD * deriv;

    if (out >  ANGLE_OUT_MAX) out =  ANGLE_OUT_MAX;
    if (out < -ANGLE_OUT_MAX) out = -ANGLE_OUT_MAX;

    current_yaw_deg = yaw_deg;
    angle_error_deg = err;
    return out;
}
