#include "motorencoder.h"
#include "TIM1_PWM.h"
#include "PID.h"

int16_t pwm1, pwm2, pwm3, pwm4;

extern int16_t Speed1,Speed2,Speed3,Speed4;

extern volatile uint8_t car_mode;
extern volatile int16_t target_speed;

// 各轮速度目标（平移时由 main.c 写入）
extern volatile int16_t target_speed_left1;
extern volatile int16_t target_speed_right2;
extern volatile int16_t target_speed_left3;
extern volatile int16_t target_speed_right4;

// c改了: 把四路速度环合并为一个带状态数组的函数，去掉重复代码，
//         并增加每轮标定系数 trim（默认 1.0）。
//         用途：四轮“每计数对应的实际地面速度”不一致（轮径/电机/编码器差异）
//         时，会出现平移漂移。测出某轮偏快就把它对应的 trim 调 <1.0，偏慢调 >1.0，
//         例如 trim[0]=0.95 表示 M1 每达到 0.95*目标 计数即认为到位。
//         修改后重新编译即可，无需动其它代码。
static float speed_trim[4] = {1.0f, 1.0f, 1.0f, 1.0f};

typedef struct {
    float last_err;
    float last_last_err;
    float pid_output;
    float trim;
} pid_state_t;

static pid_state_t pid[4] = {
    {.trim = 1.0f}, {.trim = 1.0f}, {.trim = 1.0f}, {.trim = 1.0f}
};

// c改了: 增量式 PI 核心函数。
//         去掉了原来“对 error 清零做死区”的写法——在增量式 PI 里只清 error 不清
//         last_err，会让 (error - last_err) 算出一个虚假反向突变量，造成抖动，
//         并且四路各自收敛到略不同的稳态速度（这正是“转速不同→左下偏”的代码层根因）。
static int16_t Speed_PID_Core(uint8_t ch, int16_t target, int16_t real)
{
    pid_state_t *s = &pid[ch];

    float Kp = 22.0f;
    float Ki = 3.2f;
    float Kd = 0.0f;

    // 标定：把目标按该轮系数缩放，使四轮地面速度一致
    float tgt = (float)target * s->trim;
    float error = tgt - (float)real;

    s->pid_output += Kp * (error - s->last_err)
                   + Ki * error
                   + Kd * (error - 2.0f * s->last_err + s->last_last_err);

    if (s->pid_output > PWM_MAX) s->pid_output = PWM_MAX;
    if (s->pid_output < PWM_MIN) s->pid_output = PWM_MIN;

    s->last_last_err = s->last_err;
    s->last_err = error;

    return (int16_t)s->pid_output;
}

int16_t Speed_PID1(int16_t target, int16_t real) { return Speed_PID_Core(0, target, real); }
int16_t Speed_PID2(int16_t target, int16_t real) { return Speed_PID_Core(1, target, real); }
int16_t Speed_PID3(int16_t target, int16_t real) { return Speed_PID_Core(2, target, real); }
int16_t Speed_PID4(int16_t target, int16_t real) { return Speed_PID_Core(3, target, real); }

// c改了: 切换运动模式时调用，清零积分/输出，避免上一种模式的大 PWM 残留
//         导致切到平移时瞬间失衡（这也是漂移/抖动的一个来源）。
void Speed_PID_Reset(void)
{
    for (int i = 0; i < 4; i++)
    {
        pid[i].last_err = 0.0f;
        pid[i].last_last_err = 0.0f;
        pid[i].pid_output = 0.0f;
        pid[i].trim = speed_trim[i];
    }
}

void PID_Calc_Task(void)
{
    if(car_mode == 1)
    {
        // 左侧轮 M1, M3 使用 target_speed_left1&3
        pwm1 = Speed_PID1(target_speed_left1, Speed1);
        pwm3 = Speed_PID3(target_speed_left3, Speed3);
        // 右侧轮 M2, M4 使用 target_speed_right2&4
        pwm2 = Speed_PID2(target_speed_right2, Speed2);
        pwm4 = Speed_PID4(target_speed_right4, Speed4);
    }
    else
    {
        // 停止模式：目标速度为0
        pwm1 = Speed_PID1(0, Speed1);
        pwm2 = Speed_PID2(0, Speed2);
        pwm3 = Speed_PID3(0, Speed3);
        pwm4 = Speed_PID4(0, Speed4);
    }
    Set_Mecanum(pwm1, pwm2, pwm3, pwm4);
//    Set_Mecanum(pwm1, pwm2, 0, 0);

}
