#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"
#include "stdbool.h"

#define VISION_RECV_SIZE 28u // 当前为固定值,36字节
#define VISION_SEND_SIZE 32u
#define VISION_BUFFER_SIZE 20u //@todo 24u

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
	Fire_Mode_e fire_mode;
	Target_State_e target_state;
	Target_Type_e target_type;

	float pitch;
	float yaw;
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

typedef struct
{
	// Enemy_Color_e enemy_color;
	// Work_Mode_e work_mode;
	// Bullet_Speed_e bullet_speed;
	// float yaw;
	// float pitch;
	// float roll;
	uint8_t header;
	uint8_t detect_color: 1;  //0 for blue, 1 for red
	uint8_t reset_tracker: 1;
	uint8_t reserved: 6;
	float roll;
	float pitch;
	float yaw;
	uint8_t bullet_speed; //此弹速是实际弹速*10后的值
	int8_t aim_x;         //云台系x方向速度 单位 dm/s
	int8_t aim_y;		  //云台系y方向速度 单位 dm/s
	float aim_z;

	float pitch_down;
	uint16_t check_sum;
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

// /**
//  * @brief 设置视觉发送标志位
//  *
//  * @param enemy_color
//  * @param bullet_speed
//  * @param vx
//  * @param vy
//  */
void VisionSetFlag(bool enemy_color,uint8_t bullet_speed,int8_t vx,int8_t vy);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 */
void VisionSetAltitude(float yaw, float pitch, float roll, float pitch_down);

// /**
//  * @brief 设置发送数据的速度和检测颜色部分
//  *
//  * @param speed
//  * @param colour
//  */
void VisionSet_Speed_Colour(float speed, uint8_t colour);

#endif // !MASTER_PROCESS_H