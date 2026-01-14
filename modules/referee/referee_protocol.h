/**
 * @file referee_protocol.h
 * @author kidneygood (you@domain.com)
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */

#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

/****************************宏定义部分****************************/

#define REFEREE_SOF 0xA5 // 起始字节,协议固定为0xA5
#define Robot_Red 0
#define Robot_Blue 1
#define Communicate_Data_LEN 100 // 自定义交互数据长度，该长度决定了我方发送和他方接收，自定义交互数据协议更改时只需要更改此宏定义即可

#pragma pack(1)

/****************************通信协议格式****************************/

/* 通信协议格式偏移，枚举类型,代替#define声明 */
typedef enum
{
	FRAME_HEADER_Offset = 0,
	CMD_ID_Offset = 5,
	DATA_Offset = 7,
} JudgeFrameOffset_e;

/* 通信协议长度 */
typedef enum
{
	LEN_HEADER = 5, // 帧头长
	LEN_CMDID = 2,	// 命令码长度
	LEN_TAIL = 2,	// 帧尾CRC16

	LEN_CRC8 = 4, // 帧头CRC8校验长度=帧头+数据长+包序号
} JudgeFrameLength_e;

/****************************帧头****************************/
/****************************帧头****************************/

/* 帧头偏移 */
typedef enum
{
	SOF = 0,		 // 起始位
	DATA_LENGTH = 1, // 帧内数据长度,根据这个来获取数据长度
	SEQ = 3,		 // 包序号
	CRC8 = 4		 // CRC8
} FrameHeaderOffset_e;

/* 帧头定义 */
typedef struct
{
	uint8_t SOF;
	uint16_t DataLength;
	uint8_t Seq;
	uint8_t CRC8;
} xFrameHeader;

/****************************cmd_id命令码说明****************************/
/****************************cmd_id命令码说明****************************/

/* 命令码ID,用来判断接收的是什么数据 */
typedef enum
{
	ID_GameState            = 0x0001, // 比赛状态数据
	ID_GameResult           = 0x0002, // 比赛结果数据
	ID_RobotHP              = 0x0003, // 比赛机器人血量数据
	ID_EventData            = 0x0101, // 场地事件数据
	ID_RefereeWarning       = 0x0104, // 裁判警告数据
	ID_DartLaunchData       = 0x0105, // 飞镖发射相关数据
	ID_RobotStatus          = 0x0201, // 机器人性能体系数据
	ID_PowerHeatData        = 0x0202, // 实时底盘缓冲能量和射击热量数据
	ID_RobotPosition        = 0x0203, // 机器人位置数据
	ID_BuffMask             = 0x0204, // 机器人增益和底盘能量数据
	ID_RobotHurt            = 0x0206, // 伤害状态数据
	ID_ShootData            = 0x0207, // 实时射击数据
	ID_BulletAllowance      = 0x0208, // 允许发弹量
	ID_RFIDStatus           = 0x0209, // 机器人RFID模块状态
	ID_StudentInteractive   = 0x0301, // 机器人间交互数据
	ID_MinimapInteractive   = 0x0303, // 选手端小地图交互数据
	ID_MinimapRadarReceive  = 0x0305, //选手端小地图接收雷达数据
	ID_MinimapRobotReceive  = 0x0308, // 选手端小地图接收机器人数据
} CmdID_e;

/* 命令码数据段长,根据官方协议来定义长度，还有自定义数据长度 */
typedef enum
{
	LEN_GameState            = 11,                         	// 0x0001
	LEN_GameResult           = 1,                          	// 0x0002
	LEN_RobotHP              = 16,                         	// 0x0003
	LEN_EventData            = 4,                          	// 0x0101
	LEN_RefereeWarning       = 3,                          	// 0x0104
	LEN_DartLaunchData       = 3,							// 0x0105
	LEN_RobotStatus          = 13,                         	// 0x0201
	LEN_PowerHeatData        = 14,                         	// 0x0202
	LEN_RobotPosition        = 16,                         	// 0x0203
	LEN_BuffMask             = 8,                          	// 0x0204
	LEN_RobotHurt            = 1,                          	// 0x0206
	LEN_ShootData            = 7,                          	// 0x0207
	LEN_BulletAllowance      = 6,                          	// 0x0208
	LEN_RFIDStatus           = 5,                          	// 0x0209
	LEN_StudentInteractive   = 127,                         // 0x0301
	LEN_MinimapInteractive   = 15,                          // 0x0303
	LEN_MinimapRadarReceive  = 24,							// 0x0305
	LEN_MinimapRobotReceive  = 34,   						// 0x0308
} JudgeDataLength_e;

/****************************接收数据的详细说明****************************/
/****************************接收数据的详细说明****************************/

/* ID: 0x0001  Byte:  11    比赛状态数据 */
typedef  struct 
{ 
 uint8_t game_type : 4; 
 uint8_t game_progress : 4; 
 uint16_t stage_remain_time; 
 uint64_t SyncTimeStamp; 
} ext_game_state_t;

/* ID: 0x0002  Byte:  1    比赛结果数据 */
typedef struct
{
	uint8_t winner;
} ext_game_result_t;

/* ID: 0x0003  Byte:  16    比赛机器人血量数据 */
typedef struct
{
	uint16_t ally_1_robot_HP;  //己方1号英雄机器人血量，若该机器人未上场或者被罚下，则血量为0，下文同理 
	uint16_t ally_2_robot_HP;  //己方2号工程机器人血量 
	uint16_t ally_3_robot_HP;  //己方3号步兵机器人血量 
	uint16_t ally_4_robot_HP;  //己方4号步兵机器人血量 
	uint16_t reserved;  	   //保留字段
	uint16_t ally_7_robot_HP;  //己方7号哨兵机器人血量
	uint16_t ally_outpost_HP;  //己方前哨站血量 
	uint16_t ally_base_HP;	   //己方基地血量
} ext_game_robot_HP_t;

/* ID: 0x0101  Byte:  4    场地事件数据 */
typedef struct
{
	uint32_t event_type;//写不动了，这个步兵用不上
} ext_event_data_t;

/* ID: 0x0104  Byte:  3    裁判警告数据 */
typedef struct
{
  	uint8_t level; 
  	uint8_t offending_robot_id; 
  	uint8_t count; 
} ext_referee_warning_t;

/* ID: 0x0105  Byte:  3    飞镖发射相关数据 */
typedef struct
{
	uint8_t dart_remaining_time; 
  	uint16_t dart_info; 
} ext_dart_launch_data_t;
/* ID: 0X0201  Byte: 13    机器人状态数据 */
typedef struct
{
	uint8_t robot_id; 								// 机器人ID
	uint8_t robot_level; 							// 机器人等级
	uint16_t current_HP; 							// 当前血量
	uint16_t maximum_HP; 							// 最大血量
	uint16_t shooter_barrel_cooling_value; 			// 机器人射击热量每秒冷却值
	uint16_t shooter_barrel_heat_limit; 			// 机器人射击热量上限 
	uint16_t chassis_power_limit; 					// 机器人底盘功率上限 
	uint8_t power_management_gimbal_output : 1; 	// 云台输出
	uint8_t power_management_chassis_output : 1; 	// 底盘输出
	uint8_t power_management_shooter_output : 1;	// 射击输出
} ext_game_robot_state_t;

/* ID: 0X0202  Byte: 16    实时功率热量数据 */
typedef struct
{
	uint16_t reserved1; 						// 保留字段
	uint16_t reserved2; 						// 保留字段
	float reserved3; 						// 保留字段	
	uint16_t buffer_energy; 				// 缓冲能量
	uint16_t shooter_17mm_1_barrel_heat; 	// 17mm枪口热量
	uint16_t shooter_42mm_barrel_heat; 		// 42mm枪口热量
} ext_power_heat_data_t;

/* ID: 0x0203  Byte: 16    机器人位置数据 */
typedef struct
{
	float x;
	float y;
	float angle;
} ext_game_robot_pos_t;

/* ID: 0x0204  Byte:  6    机器人增益数据 */
typedef struct
{
	uint8_t recovery_buff;  	//机器人回血增益（百分比，值为10表示每秒恢复血量上限的10%）
	uint16_t cooling_buff;  	//机器人射击热量冷却增益具体值（直接值，值为x表示热量冷却增加x/s） 
	uint8_t defence_buff;  		//机器人防御增益（百分比，值为10表示每秒防御的10%）
	uint8_t vulnerability_buff; //机器人负防御增益（百分比，值为30表示-30%防御增益）
	uint16_t attack_buff; 		//机器人攻击增益（百分比，值为50表示50%攻击增益）
	uint8_t remaining_energy; 	//机器人剩余能量值反馈，以 16 进制标识机器人剩余能量值比例，具体协议看裁判系统通信协议
} ext_buff_musk_t;


/* ID: 0x0206  Byte:  1    伤害状态数据 */
typedef struct
{
  	uint8_t armor_id : 4; 				//：当扣血原因为装甲模块被弹丸攻击、受撞击或离线时，该4 bit组成的数值为装甲模块或测速模块的ID编号；当其他原因导致扣血时，该数值为0
  	uint8_t HP_deduction_reason : 4;	// 其他扣血原因
} ext_robot_hurt_t;

/* ID: 0x0207  Byte:  7    实时射击数据 */
typedef struct
{
  	uint8_t bullet_type;  			// 子弹类型
  	uint8_t shooter_number; 		//发射机构ID
  	uint8_t launching_frequency;  	//弹丸射频（单位：Hz） 
  	float initial_speed;  			// 子弹初速度（单位：m/s） 
} ext_shoot_data_t;

typedef struct
{
	uint16_t projectile_allowance_17mm; 
	uint16_t projectile_allowance_42mm;  
	uint16_t remaining_gold_coin; 
	uint16_t projectile_allowance_fortress; 
} ext_projectile_allowance_t;
/* ID: 0x0209  Byte:  5    机器人补给数据 */
typedef struct
{
	uint32_t rfid_status;  
	uint8_t rfid_status_2;//@todo 具体状态待补充 
} ext_RFID_status_t;

/****************************机器人交互数据****************************/
/****************************机器人交互数据****************************/
/* 发送的内容数据段最大为 113 检测是否超出大小限制?实际上图形段不会超，数据段最多30个，也不会超*/
/* 交互数据头结构 */
typedef struct
{
	uint16_t data_cmd_id; // 由于存在多个内容 ID，但整个cmd_id 上行频率最大为 10Hz，请合理安排带宽。注意交互部分的上行频率
	uint16_t sender_ID;
	uint16_t receiver_ID;
} ext_student_interactive_header_data_t;

/* 机器人id */
typedef enum
{
	// 红方机器人ID
	RobotID_RHero = 1,
	RobotID_REngineer = 2,
	RobotID_RStandard1 = 3,
	RobotID_RStandard2 = 4,
	RobotID_RStandard3 = 5,
	RobotID_RAerial = 6,
	RobotID_RSentry = 7,
	RobotID_RRadar = 9,
	// 蓝方机器人ID
	RobotID_BHero = 101,
	RobotID_BEngineer = 102,
	RobotID_BStandard1 = 103,
	RobotID_BStandard2 = 104,
	RobotID_BStandard3 = 105,
	RobotID_BAerial = 106,
	RobotID_BSentry = 107,
	RobotID_BRadar = 109,
} Robot_ID_e;

/* 交互数据ID */
typedef enum
{
	UI_Data_ID_Del = 0x100,
	UI_Data_ID_Draw1 = 0x101,
	UI_Data_ID_Draw2 = 0x102,
	UI_Data_ID_Draw5 = 0x103,
	UI_Data_ID_Draw7 = 0x104,
	UI_Data_ID_DrawChar = 0x110,

	/* 自定义交互数据部分 */
	Communicate_Data_ID = 0x0200,

} Interactive_Data_ID_e;
/* 交互数据长度 */
typedef enum
{
	Interactive_Data_LEN_Head = 6,
	UI_Operate_LEN_Del = 2,
	UI_Operate_LEN_PerDraw = 15,
	UI_Operate_LEN_DrawChar = 15 + 30,

	/* 自定义交互数据部分 */
	// Communicate_Data_LEN = 5,

} Interactive_Data_Length_e;

/****************************自定义交互数据****************************/
/*
	学生机器人间通信 cmd_id 0x0301，内容 ID:0x0200~0x02FF
	自定义交互数据 机器人间通信：0x0301。
	发送频率：上限 10Hz
*/
// 自定义交互数据协议，可更改，更改后需要修改最上方宏定义数据长度的值
typedef struct
{
	uint8_t data[Communicate_Data_LEN]; // 数据段,n需要小于113
} robot_interactive_data_t;

// 机器人交互信息_发送
typedef struct
{
	xFrameHeader FrameHeader;
	uint16_t CmdID;
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
	uint16_t frametail;
} Communicate_SendData_t;
// 机器人交互信息_接收
typedef struct
{
	ext_student_interactive_header_data_t datahead;
	robot_interactive_data_t Data; // 数据段
} Communicate_ReceiveData_t;

/****************************UI交互数据****************************/

/* 图形数据 */
typedef struct
{
	uint8_t graphic_name[3];
	uint32_t operate_tpye : 3;
	uint32_t graphic_tpye : 3;
	uint32_t layer : 4;
	uint32_t color : 4;
	uint32_t start_angle : 9;
	uint32_t end_angle : 9;
	uint32_t width : 10;
	uint32_t start_x : 11;
	uint32_t start_y : 11;
	uint32_t radius : 10;
	uint32_t end_x : 11;
	uint32_t end_y : 11;
} Graph_Data_t;

typedef struct
{
	Graph_Data_t Graph_Control;
	uint8_t show_Data[30];
} String_Data_t; // 打印字符串数据

/* 删除操作 */
typedef enum
{
	UI_Data_Del_NoOperate = 0,
	UI_Data_Del_Layer = 1,
	UI_Data_Del_ALL = 2, // 删除全部图层，后面的参数已经不重要了。
} UI_Delete_Operate_e;

/* 图形配置参数__图形操作 */
typedef enum
{
	UI_Graph_ADD = 1,
	UI_Graph_Change = 2,
	UI_Graph_Del = 3,
} UI_Graph_Operate_e;

/* 图形配置参数__图形类型 */
typedef enum
{
	UI_Graph_Line = 0,		// 直线
	UI_Graph_Rectangle = 1, // 矩形
	UI_Graph_Circle = 2,	// 整圆
	UI_Graph_Ellipse = 3,	// 椭圆
	UI_Graph_Arc = 4,		// 圆弧
	UI_Graph_Float = 5,		// 浮点型
	UI_Graph_Int = 6,		// 整形
	UI_Graph_Char = 7,		// 字符型

} UI_Graph_Type_e;

/* 图形配置参数__图形颜色 */
typedef enum
{
	UI_Color_Main = 0, // 红蓝主色
	UI_Color_Yellow = 1,
	UI_Color_Green = 2,
	UI_Color_Orange = 3,
	UI_Color_Purplish_red = 4, // 紫红色
	UI_Color_Pink = 5,
	UI_Color_Cyan = 6, // 青色
	UI_Color_Black = 7,
	UI_Color_White = 8,

} UI_Graph_Color_e;
/*ID: 0x0305  Byte:  24    选手端小地图接收雷达数据*/
typedef struct
{
	uint16_t hero_position_x; 
	uint16_t hero_position_y; 
	uint16_t engineer_position_x; 
	uint16_t engineer_position_y; 
	uint16_t infantry_3_position_x; 
	uint16_t infantry_3_position_y; 
	uint16_t infantry_4_position_x; 
	uint16_t infantry_4_position_y; 
	uint16_t infantry_5_position_x; 
	uint16_t infantry_5_position_y; 
	uint16_t sentry_position_x; 
	uint16_t sentry_position_y;
} ext_mini_map_radar_receive_t;

#pragma pack()

#endif
