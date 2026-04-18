#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 50u
#define VISION_SEND_SIZE 56u
#define VISION_RECV_CRC_DATA_LEN 48u
#define VISION_SEND_CRC_DATA_LEN 54u
#define VISION_RECV_CRC_OFFSET VISION_RECV_CRC_DATA_LEN
#define VISION_SEND_CRC_OFFSET VISION_SEND_CRC_DATA_LEN
#define VISION_RECV_CMD_ID 0x01u
#define VISION_SEND_CMD_ID 0x02u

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
    uint8_t cmd_ID;
    uint32_t time_stamp;
    uint8_t appear;
    uint8_t shoot_rate;
    float yaw;
    float pitch;
    float target_yaw;
    float target_pitch;
    float enable_yaw_diff;
    float enable_pitch_diff;
    float v_yaw;
    float v_pitch;
    float a_yaw;
    float a_pitch;
    uint8_t detect_color;
} Vision_Recv_s;


typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_IDLE = 0,
	VISION_MODE_AUTO_AIM = 1,
	VISION_MODE_SMALL_BUFF = 2,
	VISION_MODE_BIG_BUFF = 3
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_20 = 20,
	SMALL_AMU_25 = 25,
} Bullet_Speed_e;
/*这是发送给视觉的数据的发送结构体*/
typedef struct
{
    uint8_t cmd_ID;
    uint32_t time_stamp;
    uint8_t mode;
    float yaw;
    float pitch;
    float pitch_down;
    float roll;
    float yaw_vel;
    float pitch_vel;
    float roll_vel;
    float v_x;
    float v_y;
    float v_z;
    float bullet_speed;
    uint32_t bullet_count;
    uint8_t aim_color:1;
} Vision_Send_s;

extern RX_PACKET rx_packet;

void VisionSetBodySpeed(float v_x, float v_y, float v_z);
void VisionSetBulletCount(uint32_t bullet_count);
void VisionSetMode(Work_Mode_e mode);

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