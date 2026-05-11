#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 50u
#define VISION_SEND_SIZE 57u
#define VISION_RECV_CRC_DATA_LEN 48u
#define VISION_SEND_CRC_DATA_LEN 55u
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
    // Unit contract for vision RX:
    // yaw / pitch_base_relative / target_yaw / target_pitch_base_relative: deg.
    // v_yaw / v_pitch_base_relative: rad/s.
    // a_yaw / a_pitch_base_relative: rad/s^2.
    float yaw;                         // 视觉给出的世界系 yaw
    float pitch_base_relative;         // 视觉给出的总体 pitch：上 pitch 相对云台基座
    float target_yaw;                  // 视觉预测的目标世界系 yaw
    float target_pitch_base_relative;  // 视觉预测的目标总体 pitch：上 pitch 相对云台基座
    float enable_yaw_diff;
    float enable_pitch_diff;           // 与 target_pitch_base_relative 配套的允许误差
    float v_yaw;
    float v_pitch_base_relative;       // base-relative pitch 角速度前馈
    float a_yaw;
    float a_pitch_base_relative;       // base-relative pitch 角加速度前馈
    uint8_t detect_color;
} Vision_Recv_s;

/*
 * 说明：
 * - 结构体字段名使用机器人内部统一语义；
 * - 固定长度 VCP/UART 协议在线路上的裸字段名仍可能叫 pitch / target_pitch / v_pitch / a_pitch；
 * - 它们在本工程中都解释为“上 pitch 相对云台基座”。
 */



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
	VISION_MODE_BIG_BUFF = 3,
    //VISION_MODE_RUN = 4,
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
    // Unit contract for vision TX:
    // yaw / pitch_base_relative / pitch_down / roll: deg.
    // yaw_vel / pitch_base_relative_vel / roll_vel: rad/s.
    // v_x / v_y / v_z: m/s.
    // bullet_speed: m/s.
    float yaw;                      // 发给视觉的世界系 yaw
    float pitch_base_relative;      // 发给视觉的总体 pitch：上 pitch 相对云台基座
    float pitch_down;               // 下 pitch 机构位姿角
    float roll;
    float yaw_vel;
    float pitch_base_relative_vel;  // 发给视觉的 base-relative pitch 角速度
    float roll_vel;
    float v_x;
    float v_y;
    float v_z;
    float bullet_speed;
    uint32_t bullet_count;
    uint8_t aim_color;
} Vision_Send_s;

/*
 * 固定长度视觉发送包的字节位不变；其中线协议里的裸 pitch / pitch_vel
 * 现在统一映射为本结构体里的 pitch_base_relative / pitch_base_relative_vel。
 */


extern RX_PACKET rx_packet;

// v_x / v_y / v_z are chassis/body linear velocities in m/s.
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
 * @param yaw 世界系 yaw
 * @param pitch_base_relative 上 pitch 相对云台基座的角度
 * @param roll 车体/IMU roll
 * @param pitch_down 下 pitch 机构位姿角
 */
void VisionSetAltitude(float yaw, float pitch_base_relative, float roll, float pitch_down);
/**
 * @brief 设置发送数据的云台速度
 *
 * @param v_pitch_base_relative 上 pitch 相对云台基座的角速度
 * @param v_yaw 世界系 yaw 角速度
 * @param v_roll roll 角速度
 */
// v_pitch_base_relative / v_yaw / v_roll are angular rates in rad/s.
void VisionSetGimbalSpeed(float v_pitch_base_relative,float v_yaw,float v_roll);
/**
 * @brief 设置发送数据的速度和检测颜色部分
 *
 * @param speed
 * @param colour
 */
void VisionSet_Speed_Colour(float speed, uint8_t colour);

#endif // !MASTER_PROCESS_H
