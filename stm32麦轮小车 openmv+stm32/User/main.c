#include "stm32f10x.h"

//\\ \\ \\ \\ \\ \\ \\ \\ || || || || || || // // // // // // // //
//\\ \\ \\ \\ \\ \\ \\        _ooOoo_          // // // // // // //
//\\ \\ \\ \\ \\ \\          o8888888o            // // // // // //
//\\ \\ \\ \\ \\             88" . "88               // // // // //
//\\ \\ \\ \\                (| -_- |)                  // // // //
//\\ \\ \\                   O\  =  /O                     // // //
//\\ \\                   ____/`---'\____                     // //
//\\                    .'  \\|     |//  `.                      //
//==                   /  \\|||  :  |||//  \                     ==
//==                  /  _||||| -:- |||||-  \                    ==
//==                  |   | \\\  -  /// |   |                    ==
//==                  | \_|  ''\---/''  |   |                    ==
//==                  \  .-\__  `-`  ___/-. /                    ==
//==                ___`. .'  /--.--\  `. . ___                  ==
//==              ."" '<  `.___\_<|>_/___.'  >'"".               ==
//==            | | :  `- \`.;`\ _ /`;.`/ - ` : | |              \\
////            \  \ `-.   \_ __\ /__ _/   .-` /  /              \\
////      ========`-.____`-.___\_____/___.-`____.-'========      \\
////                           `=---='                           \\
//// //   ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^  \\ \\
//// // //      佛祖保佑      永无BUG      永不修改        \\ \\ \\
//// // // // // // || || || || || || || || || || \\ \\ \\ \\ \\ \\

#include "Delay.h"
#include "motorencoder.h"
#include "OLED.h"
#include "TIM1_PWM.h"
#include "Timer7.h"
#include "PID.h"
#include "MPU6050.h"
#include "PID_Angle.h"
#include "usart3.h"
#include "NRF24L01.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "buzzer.h"
#include "motor56.h"

// 角度环的旋转方向，+1/-1。如果发现"偏角越大反而越偏、甚至失控乱冲"，把符号反过来就行
#define ANGLE_DIR  -1

// 直行时每隔这么久，就把当前航向重新记成基准（用来消除长期累积的航向漂移）
#define BASELINE_REFRESH_MS  1000

// 链路看门狗：超过这个时长没收到任何遥控指令，就判定断链并强制停车
#define NRF_LINK_TIMEOUT_MS  500

// 陀螺仪原始数据（加速度三轴 + 角速度三轴），由中断里读出来
int16_t AX, AY, AZ, GX, GY, GZ;
extern float yaw;                       // 全局航向角（弧度），角度环维护
extern volatile uint32_t Timer7_5ms_Count;   // Timer7 的 5ms 节拍计数，全机当时间基准用
volatile int16_t Speed1, Speed2, Speed3, Speed4;   // 四个轮子的实时速度（编码器测得），供 PID 和显示用
extern int16_t pwm1, pwm2, pwm3, pwm4;             // 四个轮子的实际输出 PWM，PID 算出来后填这里
volatile uint8_t car_mode = 1;                     // 预留的小车模式位（当前没怎么用）

// 直行/平移时四个轮子的目标速度
volatile int16_t base_speed;
volatile int16_t target_speed_left1 = 0;
volatile int16_t target_speed_left3 = 0;
volatile int16_t target_speed_right2 = 0;
volatile int16_t target_speed_right4 = 0;
volatile float diff = 0.0f;             // 角度环的输出（航向误差经 PID 后的修正量）

/* 平移模式下，角度环只算出"航向修正量（差速）"，先存这里，最后由 ApplyMotionControl 统一叠加。
   因为主循环每帧都会重写 target_speed，要是在中断里直接改它，下一帧就又被覆盖掉了。 */
static volatile int16_t heading_rot = 0;

// 开环平移/旋转用的固定 PWM 大小
#define OPENLOOP_PWM1  35 // 左右平移的力度
#define OPENLOOP_PWM2  20 // 原地旋转的力度
#define TRANS_FB_COMP  0.5f  // 平移时的前后漂移补偿系数：0 表示不补，越大补得越猛（按本车实测调）

// 小车的通信策略：平时 100% 待在接收模式，只有"收到遥控指令"才回一帧应答（带上最新二维码/状态）

extern float current_yaw_deg;     // 当前航向角（度），角度环维护
extern float angle_error_deg;     // 当前航向误差（度）
extern float target_yaw_deg;      // 目标航向（度），直行平移以它为基准

float target_yaw_deg = 0.0f;

// OLED 滚动显示用的小缓冲区：最近几行 OpenMV 文本
#define RX_DISPLAY_LINES  4
#define RX_LINE_WIDTH    16

static char display_lines[RX_DISPLAY_LINES][RX_LINE_WIDTH + 1] = {0};
static uint8_t current_line = 0;
static uint8_t line_pos = 0;
static char last_openmv_line[RX_LINE_WIDTH + 1] = {0};   // OpenMV 发给小车的最新一行，直接拿去 OLED 显示
static char last_beep_line[RX_LINE_WIDTH + 1] = {0};     // 上一次触发蜂鸣的内容，用来去重，免得同一行反复响

// 把收到的单个字符塞进滚动显示缓冲，遇到换行就翻到下一行
static void AppendToDisplay(uint8_t ch) {
    if (ch == '\n') {
        if (line_pos > 0) {
            display_lines[current_line][line_pos] = '\0';
            current_line = (current_line + 1) % RX_DISPLAY_LINES;
            line_pos = 0;
            memset(display_lines[current_line], 0, RX_LINE_WIDTH + 1);
        }
        return;
    }
    if (ch == '\r') return;   // 回车直接忽略，只认换行
    char display_char = (ch >= 32 && ch <= 126) ? (char)ch : '.';   // 非可打印字符显示成点
    if (line_pos >= RX_LINE_WIDTH) {
        display_lines[current_line][line_pos] = '\0';
        current_line = (current_line + 1) % RX_DISPLAY_LINES;
        line_pos = 0;
        memset(display_lines[current_line], 0, RX_LINE_WIDTH + 1);
    }
    display_lines[current_line][line_pos++] = display_char;
    display_lines[current_line][line_pos] = '\0';
}

typedef enum {
    MODE_STOP,
    MODE_CANNON,
    MODE_FORWARD,
    MODE_BACKWARD,
    MODE_LEFT,
    MODE_RIGHT,
    MODE_ROTATE_LEFT,
    MODE_ROTATE_RIGHT
} MotionMode;
static MotionMode current_mode = MODE_STOP;
static MotionMode last_mode = MODE_STOP;   // 上一帧的模式，用来检测"刚切入直行/平移"这个边沿

/* NRF 相关显示与连接状态 */
static uint8_t nrf_last_rx = 0;          // 最近一次收到的命令字节（0 表示还没收到过）
static uint8_t nrf_linked = 0;           // 0=断链  1=已连上（收到过数据或发数据拿到 ACK）
static uint32_t last_cmd_rx_time = 0;    // 最近一次收到指令时的 Timer7_5ms_Count，喂看门狗用

/* 要转发给遥控器的 OpenMV 数据（随每次应答回传） */
static char    openmv_tx_buf[32] = {0}; // 最新一份待回传的 OpenMV 文本
static uint8_t openmv_have_data = 0;    // 0=还没收到 OpenMV 数据  1=有数据可随应答回传

/* 最近一次 OpenMV 文本发送的结果，专门拿来在 OLED 上如实显示 */
static char    last_tx_ok[32] = {0};    // 只保留"发送成功"的那份载荷
static uint8_t tx_last_result = 0;      // 0=还没发过  1=发送成功  2=发送失败

// 把运动模式翻译成短名字，方便打在 OLED 上
static const char* ModeName(MotionMode m)
{
    switch (m)
    {
        case MODE_STOP:        return "STOP";
        case MODE_CANNON:      return "CANNON";
        case MODE_FORWARD:     return "FWD";
        case MODE_BACKWARD:    return "BACK";
        case MODE_LEFT:        return "LEFT";
        case MODE_RIGHT:       return "RIGHT";
        case MODE_ROTATE_LEFT: return "ROTL";
        case MODE_ROTATE_RIGHT:return "ROTR";
        default:               return "?";
    }
}

// 在 OLED 上显示一行字符串，不够 16 列的地方补空格，免得上一帧的内容残影
static void OLED_ShowTrim(uint8_t row, uint8_t col, const char* s)
{
    char buf[17];
    int i;
    for (i = 0; i < 16 && s[i]; i++) buf[i] = s[i];
    for (; i < 16; i++) buf[i] = ' ';
    buf[16] = '\0';
    OLED_ShowString(row, col, buf);
}

/* 收到遥控指令后，马上回一帧应答（带最新二维码/状态），做到"收才发"。
   两种帧交替发：有二维码时，每发 3 次插 1 次 0x01 状态帧，保证遥控器上 ST:/QR: 两行都能刷新。 */
static void SendReply(void)
{
    static uint8_t reply_count = 0;
    reply_count++;

    if (openmv_have_data && (reply_count % 3 != 0))
    {
        /* 大部分应答回传最新的二维码 */
        NRF24L01_TxPacket[0] = 0x02;                 // 帧类型：OpenMV 文本
        strncpy((char*)&NRF24L01_TxPacket[1], openmv_tx_buf, 30);
        NRF24L01_TxPacket[31] = '\0';
        uint8_t sf = NRF24L01_Send();                // 发完会自动切回接收模式
        if (sf == 1) {
            nrf_linked = 1;                          // 拿到 ACK 说明链路通
            strncpy(last_tx_ok, openmv_tx_buf, 31);
            last_tx_ok[31] = '\0';
            tx_last_result = 1;                      // 记成发送成功
        } else if (sf == 2 || sf == 4) {
            nrf_linked = 0;
            tx_last_result = 2;                      // 记成发送失败
        }
    }
    else
    {
        /* 没二维码，或者每第 3 次：回一帧状态帧 */
        NRF24L01_TxPacket[0] = 0x01;                 // 帧类型：心跳/状态
        sprintf((char*)&NRF24L01_TxPacket[1], "M%d S%d %d %d %d",
                (int)current_mode, Speed1, Speed2, Speed3, Speed4);
        uint8_t sf = NRF24L01_Send();
        if (sf == 1) nrf_linked = 1;
        else if (sf == 2 || sf == 4) nrf_linked = 0;
    }
}

// 处理一包遥控指令：解析命令字节、更新链路状态，并按命令切换运动模式
static void HandleNRFCommands(void) {
    if (NRF24L01_Receive() == 1) {          // 收到一包遥控指令
        uint8_t cmd = NRF24L01_RxPacket[0]; // 第 0 字节就是 '1'~'8'
        nrf_last_rx = cmd;
        nrf_linked = 1;                     // 收到数据就当链路通
        last_cmd_rx_time = Timer7_5ms_Count;   // 记下收包时刻，喂看门狗
        switch (cmd) {
            case '1': current_mode = MODE_FORWARD;      break;
            case '2': current_mode = MODE_STOP;         break;
            case '3': current_mode = MODE_BACKWARD;     break;
            case '4': current_mode = MODE_LEFT;         break;
            case '5': current_mode = MODE_RIGHT;        break;
            case '6': current_mode = MODE_ROTATE_LEFT;  break;
            case '7': current_mode = MODE_ROTATE_RIGHT; break;
            case '8': current_mode = MODE_CANNON;       break;
            default: break;
        }
        SendReply();                        // 收到即应答：回传最新二维码/状态（小车平时只收不发）
    }
}

// 根据当前运动模式，算出四个轮子的目标速度（开环部分；角度环的修正由中断叠加）
static void ApplyMotionControl(void) {
    if (current_mode == MODE_FORWARD) {
        base_speed = 45; // 前进的基础速度（原 25）
    } 
    else if (current_mode == MODE_BACKWARD) {
        base_speed = -40; // 后退
    }
    else if (current_mode == MODE_CANNON) {
        base_speed = 0;
        target_speed_left1  = 0;
        target_speed_right2 = 0;
        target_speed_left3  = 0;
        target_speed_right4 = 0;
        // 发射模式：四个轮子不动，启动 5、6 号电机把弹丸打出去
		Motor5_SetSpeed(650);
		Motor6_SetSpeed(550);
    }
    else if (current_mode == MODE_STOP) {
        base_speed = 0;
        target_speed_left1 = 0;
        target_speed_right2 = 0;
        target_speed_left3 = 0;
        target_speed_right4 = 0;
        // 停车时把发射电机也停了
		Motor5_SetSpeed(0);
		Motor6_SetSpeed(0);
        return;
    }
    else {
        // 平移/旋转：用固定 PWM 开环控制，方向按麦轮运动学配好
        int16_t left1 = 0, left3 = 0, right2 = 0, right4 = 0;
        switch (current_mode) {
            case MODE_LEFT:
                left1 = -OPENLOOP_PWM1; right2 =  OPENLOOP_PWM1;
                left3 =  OPENLOOP_PWM1; right4 = -OPENLOOP_PWM1;
                break;
            case MODE_RIGHT:
                left1 =  OPENLOOP_PWM1; right2 = -OPENLOOP_PWM1;
                left3 = -OPENLOOP_PWM1; right4 =  OPENLOOP_PWM1;
                break;
            case MODE_ROTATE_LEFT:
                left1 = -OPENLOOP_PWM2; right2 =  OPENLOOP_PWM2;
                left3 = -OPENLOOP_PWM2; right4 =  OPENLOOP_PWM2;
                break;
            case MODE_ROTATE_RIGHT:
                left1 =  OPENLOOP_PWM2; right2 = -OPENLOOP_PWM2;
                left3 =  OPENLOOP_PWM2; right4 = -OPENLOOP_PWM2;
                break;
            default: break;
        }
        /* 漂移补偿：只对手/右平移生效，原地旋转不加 */
        int16_t fb = 0;
        if      (current_mode == MODE_LEFT)  fb =  (int16_t)(TRANS_FB_COMP * OPENLOOP_PWM1);  // 左移车尾往左漂，补一点前进
        else if (current_mode == MODE_RIGHT) fb = -(int16_t)(TRANS_FB_COMP * OPENLOOP_PWM1);  // 右移车头往右漂，补一点后退

        /* 把航向修正 + 漂移补偿一起叠到四个轮子上：
           heading_rot：左轮加、右轮减（差速，用来纠正自转）
           fb：四个轮同加，给整车叠一个前后平移分量，抵消纵向漂移 */
        target_speed_left1  = left1  + heading_rot + fb;
        target_speed_right2 = right2 - heading_rot + fb;
        target_speed_left3  = left3  + heading_rot + fb;
        target_speed_right4 = right4 - heading_rot + fb;
        base_speed = 0;
        return;
    }
}

static uint8_t angle_loop_counter = 0;
static uint16_t baseline_refresh_cnt = 0;   // 基准刷新计时器（单位：20ms 角度环周期）

// Timer7 中断：5ms 进一次，负责读编码器、跑角度环、刷新目标速度，并驱动速度 PID
void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        Timer7_5ms_Count++;

        // 每次中断都把四个编码器的值读出来，作为速度反馈
        Speed1 = Encoder1_Get();
        Speed2 = Encoder2_Get();
        Speed3 = Encoder3_Get();
        Speed4 = Encoder4_Get();

        angle_loop_counter++;
        if (angle_loop_counter >= 4)   // 每 4 次（约 20ms）统一读一次陀螺仪并跑角度环
        {
            angle_loop_counter = 0;

            if (current_mode != MODE_CANNON)
            {
                // 发射模式下不读陀螺仪也不跑角度环，免得抖动
                MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
                float gz = (float)GZ / 16.4f * (3.1415926f / 180.0f);  // 角速度 °/s -> rad/s
                float ax = (float)AX / 2048.0f;
                float ay = (float)AY / 2048.0f;
                float az = (float)AZ / 2048.0f;
                UpdateYawAngle(0, 0, gz, ax, ay, az);   // 用角速度和加速度更新航向角
            }


            if (current_mode == MODE_FORWARD || current_mode == MODE_BACKWARD)
            {
                // 直行/后退：角度环直接输出到四个轮子，做航向闭环
                diff = PID_Angle_Run();   

                int16_t rot = (int16_t)(ANGLE_DIR * diff);
                target_speed_left1  = base_speed + rot;
                target_speed_right2 = base_speed - rot;
                target_speed_left3  = base_speed + rot;
                target_speed_right4 = base_speed - rot;

                // 目标速度限幅，别让 PID 把值推爆
                if (target_speed_left1 > 999)  target_speed_left1 = 999;
                if (target_speed_left1 < -999) target_speed_left1 = -999;
                if (target_speed_right2 > 999)  target_speed_right2 = 999;
                if (target_speed_right2 < -999) target_speed_right2 = -999;
                if (target_speed_left3 > 999)  target_speed_left3 = 999;
                if (target_speed_left3 < -999) target_speed_left3 = -999;
                if (target_speed_right4 > 999)  target_speed_right4 = 999;
                if (target_speed_right4 < -999) target_speed_right4 = -999;

                if (BASELINE_REFRESH_MS > 0)
                {
                    // 隔一段时间，若航向误差够小，就把当前航向记成新基准，防止长期漂
                    baseline_refresh_cnt++;
                    if (baseline_refresh_cnt >= (uint16_t)(BASELINE_REFRESH_MS / 20))
                    {
                        baseline_refresh_cnt = 0;
                        if (fabsf(angle_error_deg) < 3.0f)
                        {
                            target_yaw_deg = current_yaw_deg;
                        }
                    }
                }
            }
            else if (current_mode == MODE_LEFT || current_mode == MODE_RIGHT)
            {
                /* 平移：角度环只算修正量，存进 heading_rot，不直接改 target_speed——
                   因为 ApplyMotionControl() 每帧会按模式重算四轮目标，在这里改会被下一帧覆盖。 */
                diff = PID_Angle_Run();
                heading_rot = (int16_t)(ANGLE_DIR * diff);
            }
            else
            {
                // 其它模式（停车/发射/旋转）不需要航向修正，清掉免得旧值残留
                diff = 0;
                heading_rot = 0;
            }


            // 刚切入直行/平移时，把当前航向记成新基准
            if ((current_mode == MODE_FORWARD || current_mode == MODE_BACKWARD ||
                 current_mode == MODE_LEFT    || current_mode == MODE_RIGHT) &&
                !(last_mode == MODE_FORWARD || last_mode == MODE_BACKWARD ||
                  last_mode == MODE_LEFT    || last_mode == MODE_RIGHT))
            {
                target_yaw_deg = yaw * 180.0f / 3.14159265f;   // 弧度转成度
            }
            last_mode = current_mode;
        }

        // 不管哪个模式，速度 PID 每帧都跑，按 target_speed 调 PWM
        PID_Calc_Task();

        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);   // 中断分组：2 位抢占、2 位响应
    Delay_Init();
    Timer7_Init();   // 5ms 定时基准

    OLED_Init();
    MPU6050_Init();	
    Encoder1_Init();
    Encoder2_Init();
    Encoder3_Init();
    Encoder4_Init();
    MOTOR_GPIO_Init();
    TIM1_PWM_Init();
	Delay_ms_Timer7(500);
	Buzzer_Init();
    PID_Angle_Init();
	Motor56_Init();   // 5、6 号发射电机
	
    NRF24L01_Init();        // 初始化 NRF，默认进接收模式，地址/信道要和遥控器对上
    USART3_Init(115200);    // OpenMV 走 USART3，波特率 115200
	
    
    Delay_ms_Timer7(2000);  // 上电先稳一下，等外设就绪
    
    current_mode = MODE_STOP;
    base_speed = 0;

    static char line_buf[64] = {0};
    static uint8_t line_idx = 0;
	while (1)
	{
		HandleNRFCommands();   // 先收遥控指令，更新模式

		/* 链路看门狗：超过 NRF_LINK_TIMEOUT_MS 没收到任何指令，就强制停车并判断链 */
		if (Timer7_5ms_Count - last_cmd_rx_time >= (uint32_t)(NRF_LINK_TIMEOUT_MS / 5))
		{
			if (current_mode != MODE_STOP)
			{
				current_mode = MODE_STOP;   // 断链兜底：立刻停车
			}
			nrf_linked = 0;                  // OLED 上 LNK 标记成丢失（如实显示）
		}

		ApplyMotionControl();   // 按当前模式算四轮目标速度

		/* 说明：小车已改成"收到遥控指令才回传"（见 SendReply），不再周期性发心跳，
		   平时 100% 待在接收模式，遥控响应最快。二维码/状态随每次应答回传。 */

		// 模式一旦切换，就把速度 PID 清零，避免积分项带着旧状态乱跑
		static MotionMode prev_mode = MODE_STOP;
		if (current_mode != prev_mode)
		{
			Speed_PID_Reset();
			prev_mode = current_mode;
		}

		// 从 USART3 读 OpenMV 发来的文本，按行拼好、缓存，并标上"有新消息"
		uint8_t rx_data;
		uint8_t new_msg_flag = 0;
		while (USART3_ReadByte(&rx_data)) 
		{
			AppendToDisplay(rx_data);
			if (rx_data == '\n') 
			{
				line_buf[line_idx] = '\0';
				strncpy(last_openmv_line, line_buf, RX_LINE_WIDTH);
				last_openmv_line[RX_LINE_WIDTH] = '\0';
				strncpy(openmv_tx_buf, line_buf, 31);  // 最新一份待回传的 OpenMV 数据
				openmv_tx_buf[31] = '\0';
				openmv_have_data = 1;                   // 之后随每次应答回传给遥控器
				line_idx = 0;
				memset(line_buf, 0, sizeof(line_buf));

				/* 去重：只有本行内容和上次触发蜂鸣的不一样才响，
				   免得 OpenMV 一直发同一行导致 Buzzer_Beep 反复卡主循环 */
				if (strncmp(last_openmv_line, last_beep_line, RX_LINE_WIDTH) != 0)
				{
					strncpy(last_beep_line, last_openmv_line, RX_LINE_WIDTH);
					last_beep_line[RX_LINE_WIDTH] = '\0';
					new_msg_flag = 1;
				}
			}
			else if (rx_data != '\r') 
			{
				if (line_idx < sizeof(line_buf)-1) 
				{
					line_buf[line_idx++] = rx_data;
				}
			}
		}

		// 有新的一行才"滴"一声
		if(new_msg_flag == 1)
		{
			Buzzer_Beep(100);
		}
		
		// OLED 大概每 200ms 刷新一次（40 个 5ms 节拍）
		static uint32_t last_oled_update = 0;
		uint32_t now = Timer7_5ms_Count;
		if (now - last_oled_update >= 40)
		{
			last_oled_update = now;

			char line[17];

			// 第 1 行：连接状态
			sprintf(line, "%s", nrf_linked ? "LNK OK" : "LNK --");
			OLED_ShowTrim(1, 1, line);

			// 第 2 行：OpenMV 发到小车的最新一行
			OLED_ShowTrim(2, 1, last_openmv_line);

			// 第 3 行：只有"最近一次 OpenMV 文本发送成功"才显示 TX:文本；失败显示 TX FAIL
			// 这样 OLED 上的 TX:xxx 严格等于"该文本确实已成功发给遥控器（拿到 ACK）"
			if (tx_last_result == 1)
			{
				sprintf(line, "TX:%s", last_tx_ok);
				OLED_ShowTrim(3, 1, line);
			}
			else if (tx_last_result == 2)
			{
				OLED_ShowTrim(3, 1, "TX FAIL");
			}
		}
		
	}
}
