#ifndef __SEASKY_PROTOCOL_H
#define __SEASKY_PROTOCOL_H

#include <stdio.h>
#include <stdint.h>
#define PROTOCOL_CMD_ID 0XA5
#define OFFSET_BYTE 8 // 出数据段外，其他部分所占字节数

typedef struct
{
    float pitch;//视觉发来的pitch，是单圈角度
    float yaw;//视觉发来的yaw，是单圈角度
    float flag;//是否识别到目标,每次收到数据时该值会为1，被接口调用后该状态清零，用于在未收到数据时清零视觉数据
    int shoot_mode_v;//开火模式，0或1
    float v_yaw;//不知道有啥用
    float distance;//目标与自身距离
} Vision_Data;

typedef struct
{
	struct
	{
		uint8_t sof;
		uint16_t data_length;
		uint8_t crc_check; // 帧头CRC校验
	} header;			   // 数据帧头
	uint16_t cmd_id;	   // 数据ID
	uint16_t frame_tail;   // 帧尾CRC校验
} protocol_rm_struct;

/*这是接收视觉原始数据的接收结构体*/
/*这是接收视觉原始数据的接收结构体*/
typedef struct
{
   uint8_t cmd_ID;//固定0x01,字节范围0
   uint32_t time_stamp;//上位机的时间戳，字节1-4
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
   float a_yaw;//加速度前馈
   float a_pitch;
   uint8_t detect_color;//当前敌方颜色，0=red，1=blue，字节39
} RX_PACKET;
#pragma pack()
/*接收数据处理*/
uint16_t get_protocol_info(uint8_t *rx_buf,			 // 接收到的原始数据
						   uint16_t *flags_register, // 接收数据的16位寄存器地址
						   uint8_t *rx_data);			 // 接收的float数据存储地址
/*接口，获取视觉发来的数据*/
//获取yaw控制值
float Get_yaw(void);
//获取pitch控制值
float Get_pitch(void);
//获取开火模式
int Get_shoot_mode(void);
//获取接收flag，接收数据时会置1，调用接口拿数据后清零
float Get_flag(void);

RX_PACKET* Get_rxpack(void);
//获取所有数据，并存储在视觉数据结构体中
void GetVisionData(Vision_Data* Vision_data);

void GetNavData(float* nav_x,float* nav_y);
/*更新视觉的控制数据，未完善*/
float Set_yaw(float current_yaw);
float Set_pitch(float current_pitch);
void get_yaw_rawdata(uint8_t * rx_buf);
/*获取云台imu数据，用于对视觉发来的控制数据进行插值处理*/
float Get_GimbalImu_Data(float pitch, float yaw);
//串口丢失的回调函数
void serial_loss();
#endif
