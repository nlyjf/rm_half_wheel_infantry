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
    float flag;//不知道有啥用
    int shoot_mode_v;//开火模式，0或1
    float v_yaw;//不知道有啥用
    float distance; // 视觉发来的距离
    uint8_t shoot_rate; // 视觉发来的射频
    // float vx;
    // float vy;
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


typedef struct
{
    uint8_t header;
    uint8_t tracking : 1;
    uint8_t id : 3;
    uint8_t armors_num : 3;
    uint8_t reserved : 1;
	uint8_t pitch1;
	uint8_t pitch2;
    uint8_t yaw1;
    uint8_t yaw2;
    uint8_t speed1;
    uint8_t speed2;//发射状态
    uint8_t check_sum1;
    uint8_t check_sum2;
} RX_PACKET;
#pragma pack()
/*接收数据处理*/
uint16_t get_protocol_info(uint8_t *rx_buf,			 // 接收到的原始数据
						   uint16_t *flags_register, // 接收数据的16位寄存器地址
						   uint8_t *rx_data);			 // 接收的float数据存储地址

float Get_yaw(void);
float Get_pitch(void);
int Get_shoot_mode(void);
float Get_flag(void);
RX_PACKET* Get_rxpack(void);
void GetVisionData(Vision_Data* Vision_data);
void GetNavData(float* nav_x,float* nav_y);

void get_yaw_rawdata(uint8_t * rx_buf);
#endif
