#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"
#define VISION_RECV_SIZE 28u // 当前为固定值,36字节
#define VISION_SEND_SIZE 32u

#pragma pack(1)
typedef enum
{
	NO_FIRE = 0,
	AUTO_FIRE = 1,
	AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef struct
{
	uint8_t appear;//当前是否认为目标出现，有效，应该是开火逻辑，字节为5
   uint8_t shoot_rate;//射频，不知道为什么要上位机给出，也许是用于优化发射逻辑，字节为6
   float pitch;//最终控制pitch，角度值，字节7-10
   float yaw;//最终控制yaw，字节11-14
   float target_yaw;//期望命中角，字节15-18
   float target_pitch;//期望命中角，字节19-22
   float enable_yaw_diff;//当前yaw与目标yaw的允许误差，不知道是死区还是什么，字节23-26
   float enable_pitch_diff;//字节27-30
   float v_yaw;//yaw速度前馈，字节31-34
   float v_pitch;//字节35-38
   float a_yaw;
   float a_pitch;
   uint8_t detect_color;//当前敌方颜色，0=red，1=blue，字节39
} Vision_Recv_s;


typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_AIM = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;
/*这是发送给视觉的数据的发送结构体*/
typedef struct
{
	// 按完整发送帧 tmp_data 计数: [0-1]=帧头, [2-3]=长度, [4]=cmd_ID, [63-64]=CRC16
	uint8_t cmd_ID;//包类型标识，应为0x02，字节4
	uint32_t time_stamp;//发送端时间戳，通过dwt获取，字节5-8
	float yaw;//当前角度，字节9-12
	float pitch;//当前角度，字节13-16
	float roll;//当前角度，字节17-20
	float pitch_down;//下pitch角度，字节21-24
	float ins_sum;//ins相关累计量，不知道是啥，字节25-28
	float yaw_vel;//yaw的角速度，字节29-32
	float pitch_vel;//pitch的角速度，字节33-36
	float roll_vel;//roll的角速度，字节37-40
	float v_x;//车体的x方向平动速度，字节41-44
	float v_y;//车体的y方向平动速度，字节45-48
	float v_z;//车体的z方向平动速度，字节49-52
	float bullet_speed;//当前弹速，正式上场时建议从裁判系统获取，字节53-56
	float controller_delay;//控制器延迟，未知，也许是pid系统收敛到目标的时间，字节57-60
	uint8_t manual_reset_count;//未知，字节61，重置预测器
	uint8_t detect_color;//敌方装甲板，0=red，1=blue，字节62
} Vision_Send_s;


extern RX_PACKET rx_packet;

#pragma pack()

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();
/*接收视觉数据*/
void VisionRecive(uint8_t * rx_buf);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 * @param roll
 * @param pitch_down
 */
void VisionSetAltitude(float yaw, float pitch, float roll, float pitch_down);
/**
 * @brief 设置发送数据的云台速度
 *
 * @param v_pitch
 * @param v_yaw
 */
void VisionSetGimbalSpeed(float v_pitch,float v_yaw,float v_roll);
/**
 * @brief 设置发送数据的速度和检测颜色部分
 *
 * @param speed
 * @param colour
 */
void VisionSet_Speed_Colour(float speed, uint8_t colour);

#endif // !MASTER_PROCESS_H