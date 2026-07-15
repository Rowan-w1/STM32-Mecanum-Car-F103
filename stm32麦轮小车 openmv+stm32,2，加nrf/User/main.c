#include "stm32f10x.h"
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

#define ANGLE_DIR  -1   // 角度环旋转方向 +1/-1。若实测“偏角越大转得越偏/失控乱冲”，改成相反值即可翻转。

#define BASELINE_REFRESH_MS  1000

#define NRF_LINK_TIMEOUT_MS  500   // 超过此时长未收到任何遥控指令，判定断链并强制停车

int16_t AX, AY, AZ, GX, GY, GZ;
extern float yaw;
extern volatile uint32_t Timer7_5ms_Count;
volatile int16_t Speed1, Speed2, Speed3, Speed4;
extern int16_t pwm1, pwm2, pwm3, pwm4;
volatile uint8_t car_mode = 1;

volatile int16_t base_speed;
volatile int16_t target_speed_left1 = 0;
volatile int16_t target_speed_left3 = 0;
volatile int16_t target_speed_right2 = 0;
volatile int16_t target_speed_right4 = 0;
volatile float diff = 0.0f;

/* 平移模式角度环算出的航向修正量（差速）。存在这里，最后由 ApplyMotionControl 统一叠加，
   因为主循环每帧都会重写 target_speed，中断里直接改会被下一帧覆盖掉。 */
static volatile int16_t heading_rot = 0;

#define OPENLOOP_PWM1  35 //左右平移
#define OPENLOOP_PWM2  20 //10左右旋转
#define TRANS_FB_COMP  0.5f  // 平移偏向补偿系数：0=关闭，越大补得越多（按本车实测调）

// 小车改为“收到遥控指令才回传”模式：平时 100% 在 RX，收到即应答（带最新二维码/状态）

extern float current_yaw_deg;
extern float angle_error_deg;
extern float target_yaw_deg;

float target_yaw_deg = 0.0f;

#define RX_DISPLAY_LINES  4
#define RX_LINE_WIDTH    16

static char display_lines[RX_DISPLAY_LINES][RX_LINE_WIDTH + 1] = {0};
static uint8_t current_line = 0;
static uint8_t line_pos = 0;
static char last_openmv_line[RX_LINE_WIDTH + 1] = {0};   // OpenMV 传到小车芯片的最新一行
static char last_beep_line[RX_LINE_WIDTH + 1] = {0};     // 最近一次触发蜂鸣的内容（用于去重，避免连续相同行反复阻塞）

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
    if (ch == '\r') return;
    char display_char = (ch >= 32 && ch <= 126) ? (char)ch : '.';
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
static MotionMode last_mode = MODE_STOP;   //

/* NRF 显示与连接状态 */
static uint8_t nrf_last_rx = 0;     // 最近一次收到的命令字节(0=尚未收到)
static uint8_t nrf_linked = 0;      // 0=未连接 1=已连接(收到过数据或发送得到ACK)
static uint32_t last_cmd_rx_time = 0;   // 最近一次收到指令时的 Timer7_5ms_Count（链路看门狗用）

/* OpenMV 数据转发到遥控器（随每次应答回传） */
static char    openmv_tx_buf[32] = {0}; // 最新一份待回传的 OpenMV 数据
static uint8_t openmv_have_data = 0;    // 0=尚未收到 OpenMV 数据  1=有数据可随应答回传

/* 最近一次 OpenMV 文本发送结果，用于 OLED 严格显示 */
static char    last_tx_ok[32] = {0};    // 仅保存“发送成功”的载荷
static uint8_t tx_last_result = 0;      // 0=尚无  1=发送成功  2=发送失败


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

/* 显示一行字符串并清空到16列，避免上一帧残影 */
static void OLED_ShowTrim(uint8_t row, uint8_t col, const char* s)
{
    char buf[17];
    int i;
    for (i = 0; i < 16 && s[i]; i++) buf[i] = s[i];
    for (; i < 16; i++) buf[i] = ' ';
    buf[16] = '\0';
    OLED_ShowString(row, col, buf);
}

/* 收到遥控指令后，立即回一帧应答（带最新二维码/状态），实现“收才发”。
   交替发送：有二维码时每 3 次应答插 1 次 0x01 状态帧，保证遥控 ST:/QR: 两行都刷新。 */
static void SendReply(void)
{
    static uint8_t reply_count = 0;
    reply_count++;

    if (openmv_have_data && (reply_count % 3 != 0))
    {
        /* 大多数应答回传最新二维码 */
        NRF24L01_TxPacket[0] = 0x02;                 // 类型：OpenMV 文本
        strncpy((char*)&NRF24L01_TxPacket[1], openmv_tx_buf, 30);
        NRF24L01_TxPacket[31] = '\0';
        uint8_t sf = NRF24L01_Send();                // 发完自动回接收模式
        if (sf == 1) {
            nrf_linked = 1;                          // 收到ACK=链路通
            strncpy(last_tx_ok, openmv_tx_buf, 31);
            last_tx_ok[31] = '\0';
            tx_last_result = 1;                      // 发送成功
        } else if (sf == 2 || sf == 4) {
            nrf_linked = 0;
            tx_last_result = 2;                      // 发送失败
        }
    }
    else
    {
        /* 无二维码，或每第 3 次应答：回传状态帧 */
        NRF24L01_TxPacket[0] = 0x01;                 // 类型：心跳/状态
        sprintf((char*)&NRF24L01_TxPacket[1], "M%d S%d %d %d %d",
                (int)current_mode, Speed1, Speed2, Speed3, Speed4);
        uint8_t sf = NRF24L01_Send();
        if (sf == 1) nrf_linked = 1;
        else if (sf == 2 || sf == 4) nrf_linked = 0;
    }
}

static void HandleNRFCommands(void) {
    if (NRF24L01_Receive() == 1) {          // 收到一包遥控指令
        uint8_t cmd = NRF24L01_RxPacket[0]; // 第0字节即 '1'~'8'
        nrf_last_rx = cmd;
        nrf_linked = 1;                     // 收到数据即认为链路通
        last_cmd_rx_time = Timer7_5ms_Count;   // 更新收包时间，喂看门狗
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

static void ApplyMotionControl(void) {
    if (current_mode == MODE_FORWARD) {
        base_speed = 45; //25
    } 
    else if (current_mode == MODE_BACKWARD) {
        base_speed = -40; //-15
    }
    else if (current_mode == MODE_CANNON) {
        base_speed = 0;
        target_speed_left1  = 0;
        target_speed_right2 = 0;
        target_speed_left3  = 0;
        target_speed_right4 = 0;
		Motor5_SetSpeed(650);
		Motor6_SetSpeed(550);
    }
    else if (current_mode == MODE_STOP) {
        base_speed = 0;
        target_speed_left1 = 0;
        target_speed_right2 = 0;
        target_speed_left3 = 0;
        target_speed_right4 = 0;
		Motor5_SetSpeed(0);
		Motor6_SetSpeed(0);
        return;
    }
    else {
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
        /* —— 偏向补偿（仅左/右平移生效，旋转不加） —— */
        int16_t fb = 0;
        if      (current_mode == MODE_LEFT)  fb =  (int16_t)(TRANS_FB_COMP * OPENLOOP_PWM1);  // 左移左后漂→向前补
        else if (current_mode == MODE_RIGHT) fb = -(int16_t)(TRANS_FB_COMP * OPENLOOP_PWM1);  // 右移右前漂→向后补

        /* —— 航向修正 + 偏向补偿，一起叠到四轮 ——
           heading_rot：+ 给左轮、- 给右轮（差速，纠正自转）
           fb：四轮同加，给整车叠一个前后平移分量，抵消纵向漂移 */
        target_speed_left1  = left1  + heading_rot + fb;
        target_speed_right2 = right2 - heading_rot + fb;
        target_speed_left3  = left3  + heading_rot + fb;
        target_speed_right4 = right4 - heading_rot + fb;
        base_speed = 0;
        return;
    }
}

static uint8_t angle_loop_counter = 0;
static uint16_t baseline_refresh_cnt = 0;   //基准刷新计时器（单位：20ms 角度环周期）

void TIM7_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM7, TIM_IT_Update) != RESET)
    {
        Timer7_5ms_Count++;

        Speed1 = Encoder1_Get();
        Speed2 = Encoder2_Get();
        Speed3 = Encoder3_Get();
        Speed4 = Encoder4_Get();

        angle_loop_counter++;
        if (angle_loop_counter >= 4)   //每20ms统一读取陀螺仪并运行角度环
        {
            angle_loop_counter = 0;

            if (current_mode != MODE_CANNON)
            {
                MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
                float gz = (float)GZ / 16.4f * (3.1415926f / 180.0f);  // °/s -> rad/s
                float ax = (float)AX / 2048.0f;
                float ay = (float)AY / 2048.0f;
                float az = (float)AZ / 2048.0f;
                UpdateYawAngle(0, 0, gz, ax, ay, az);
            }


            if (current_mode == MODE_FORWARD || current_mode == MODE_BACKWARD)
            {
                diff = PID_Angle_Run();   

                int16_t rot = (int16_t)(ANGLE_DIR * diff);
                target_speed_left1  = base_speed + rot;
                target_speed_right2 = base_speed - rot;
                target_speed_left3  = base_speed + rot;
                target_speed_right4 = base_speed - rot;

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
                /* 平移：角度环只算修正量，存进 heading_rot，不直接改 target_speed ——
                   因为 ApplyMotionControl() 每帧会按模式重算四轮目标，在这里改会被下一帧覆盖。 */
                diff = PID_Angle_Run();
                heading_rot = (int16_t)(ANGLE_DIR * diff);
            }
            else
            {
                diff = 0;
                heading_rot = 0;   // 其它模式清零，别让旧修正残留
            }


            if ((current_mode == MODE_FORWARD || current_mode == MODE_BACKWARD ||
                 current_mode == MODE_LEFT    || current_mode == MODE_RIGHT) &&
                !(last_mode == MODE_FORWARD || last_mode == MODE_BACKWARD ||
                  last_mode == MODE_LEFT    || last_mode == MODE_RIGHT))
            {
                target_yaw_deg = yaw * 180.0f / 3.14159265f;   // 进入平移/直行时，以当前航向为新基准
            }
            last_mode = current_mode;
        }

        PID_Calc_Task();

        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();
    Timer7_Init();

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
	Motor56_Init();
	
    NRF24L01_Init();        // 初始化NRF，默认进入接收模式，地址/信道与遥控一致
    USART3_Init(115200);
	
    
    Delay_ms_Timer7(2000);
    
    current_mode = MODE_STOP;
    base_speed = 0;

    static char line_buf[64] = {0};
    static uint8_t line_idx = 0;
	while (1)
	{
		HandleNRFCommands();

		/* 链路丢失看门狗：超过 NRF_LINK_TIMEOUT_MS 未收到任何指令，强制停车并判定断链 */
		if (Timer7_5ms_Count - last_cmd_rx_time >= (uint32_t)(NRF_LINK_TIMEOUT_MS / 5))
		{
			if (current_mode != MODE_STOP)
			{
				current_mode = MODE_STOP;   // 断链兜底：立即停车
			}
			nrf_linked = 0;                  // 屏上 LNK 标记为丢失（诚实显示）
		}

		ApplyMotionControl();

		/* 注：小车已改为“收到遥控指令才回传”（见 SendReply），不再周期性发心跳，
		   平时 100% 处于接收模式，遥控响应最快。二维码/状态随每次应答回传。 */

		static MotionMode prev_mode = MODE_STOP;
		if (current_mode != prev_mode)
		{
			Speed_PID_Reset();
			prev_mode = current_mode;
		}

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

				/* 去重：仅当本行内容与上次触发蜂鸣的内容不同才响，
				   避免 OpenMV 持续发送相同行导致 Buzzer_Beep 反复阻塞主循环 */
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

		if(new_msg_flag == 1)
		{
			Buzzer_Beep(100);
		}
		
		static uint32_t last_oled_update = 0;
		uint32_t now = Timer7_5ms_Count;
		if (now - last_oled_update >= 40)
		{
			last_oled_update = now;

			char line[17];

			// 第1行：连接状态
			sprintf(line, "%s", nrf_linked ? "LNK OK" : "LNK --");
			OLED_ShowTrim(1, 1, line);

			// 第2行：OpenMV 传到小车芯片的信息
			OLED_ShowTrim(2, 1, last_openmv_line);

			// 第3行：仅当“最近一次 OpenMV 文本发送成功”才显示 TX:文本；失败显示 TX FAIL
			// 这样 OLED 上的 TX:xxx 严格等于“该文本已成功发送给遥控器(收到ACK)”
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
		
//		static uint32_t last_show = 0;
//		uint32_t now = Timer7_5ms_Count;
//		if (now - last_show >= 40)
//		{
//			last_show = now;
//			int oldest = (current_line + 1) % RX_DISPLAY_LINES;
//			for (int i = 0; i < RX_DISPLAY_LINES; i++) 
//			{
//				int idx = (oldest + i) % RX_DISPLAY_LINES;
//				OLED_ShowString(i+1, 1, "                ");
//				OLED_ShowString(i+1, 1, display_lines[idx]);
//			}
//		}
	}
}
