/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 * @version 0.1
 * @date 2022-12-02
 *
 * @copyright Copyright (c) HNU YueLu EC 2022 all rights reserved
 *
 */
#pragma once // 可以用#pragma once代替#ifndef ROBOT_DEF_H(header guard)
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
#define CHASSIS_BOARD //底盘板
// #define GIMBAL_BOARD  //云台板
// #define POWER_PRIORITY        // 功率优先
#define HEALTH_PRIORITY       // 血量优先


#define VISION_USE_VCP  // 使用虚拟串口发送视觉数据
//#define VISION_USE_UART // 使用串口发送视觉数据

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2795  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改 
#define YAW_ECD_GREATER_THAN_2048 1 //0 // ALIGN_ECD值是否大于2048,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 0           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
#define PITCH_MIN_ANGLE 0           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 45    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 10            // 拨盘一圈的装载量
// 机器人底盘修改的参数,单位为mm(毫米)
#define ROBOT_MASS 19.94f                      // 机器人质量(kg)
#define GRAVITY_ACCEL 9.8f                   // 重力加速度(m/s^2)
#define COEF_FRICTION 0.7f                    // 轮子和地胶的摩擦系数
#define ROBOT_INERTIA_Z 457952.923f          // 机器人绕z轴转动惯量（kg*mm2）
#define WHEEL_BASE  404.47f              // 纵向轴距(前进后退方向)
#define TRACK_WIDTH 404.47f             // 横向轮距(左右平移方向)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define RADIUS_WHEEL 52.5f             // 轮子半径
#define REDUCTION_RATIO_WHEEL 19.0f // 电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换
#define LEFT_STEER_ERREOR -66.0f     //左侧舵向电机光电门安装误差
#define RIGHT_STEER_ERREOR 0    // 右侧舵向电机光电门安装误差
#define REDUCTION_RATIO_STEER 8.0f
#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH -1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_FIND_ZERO,         // 零点查找
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 电流零输入
    GIMBAL_FREE_MODE,      // 云台自由运动模式,即与底盘分离(底盘此时应为NO_FOLLOW)反馈值为电机total_angle;似乎可以改为全部用IMU数据?
    GIMBAL_GYRO_MODE,      // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
} gimbal_mode_e;

//云台具体控制模式
typedef enum
{
    GIMBAL_CONTROL_REMOTE,  // 遥控器拨杆控制云台
    GIMBAL_CONTROL_MOUSE,   // 鼠标控制云台
    GIMBAL_CONTROL_VISION   // 视觉控制云台
} GimbalControlMode_e;

typedef enum{
    VISION_OFF,
    VISION_ON
}vision_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;
typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0, // 弹舱盖打开
    LID_CLOSE,    // 弹舱盖关闭
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,  // 停止发射
    LOAD_REVERSE,   // 反转
    LOAD_1_BULLET,  // 单发
    LOAD_3_BULLET,  // 三发
    LOAD_BURSTFIRE, // 连发
} loader_mode_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
} Chassis_Power_Data_s;

// 云台状态枚举
typedef enum
{
    GIMBAL_ALIVE = 0, // 云台正常
    GIMBAL_DEAD,      // 云台死亡
} Gimbal_State_e;

typedef enum
{
    HOLE_PASSING_OFF = 0, // 不在过洞模式
    HOLE_PASSING_ON,      // 在过洞模式
} hole_passing_mode_e;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    int16_t vx;         // 前进方向速度
    int16_t vy;         // 横移方向速度
    float offset_angle; // 底盘和归中位置的夹角
    chassis_mode_e chassis_mode;
    // UI部分
    uint8_t vision_mode : 1;       // 视觉控制模式:(关闭1:开启
    uint8_t hole_passing_mode : 1; // 过洞模式 (0:非过洞1:过洞)
    uint8_t key_shift : 1;         // 用于按住shift键实现超功率,暂未实现
    uint8_t friction_mode : 1;     // 摩擦轮模式 
    uint8_t load_mode : 3;         // 拨盘模式
    uint8_t shoot_rate : 4;        // 射频
} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制参考
    float yaw_ref;                             // 世界系目标yaw角度
    float pitch_down_ref;                      // 下pitch目标角度,仅用于收纳/展开等机构位控
    float pitch_ref;                           // 相对云台基座的目标总体pitch角度
    float pitch_base_relative_zero_offset_deg; // 相对云台基座pitch测量零偏标定值
    float chassis_rotate_wz;

    float pitch_ref_dot; // 相对云台基座的总体pitch目标角速度
    float yaw_ref_dot;   // yaw目标角速度

    float pitch_ref_ddot;                  // 相对云台基座的总体pitch目标角加速度
    float yaw_ref_ddot;                    // yaw目标角加速度
    uint8_t manual_direct_ref_derivatives; // 1:允许更直接使用ref导数(视觉), 0:仍跟随整形ref_dot但对直接导数更保守
    float yaw_total_angle;         // 云台的绝对yaw总角度,来自底盘反馈
    uint8_t follow_complete_flag;  // 跟随完成标志
    uint8_t pitch_control_enabled; // 1:允许pitch电机使能并输出, 0:保持上下pitch失能
    hole_passing_mode_e hole_passing_mode;
    gimbal_mode_e gimbal_mode;

    uint8_t reset_seq; // 重置序号,触发一次自增一次,订阅方通过序号变化执行一次重置动作
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat;
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
    // attitude_t chassis_imu_data;
#endif
    uint8_t robot_level:4;
    uint8_t robot_color:1;
    uint8_t follow_complete_flag:1;
    uint8_t game_status:1;
    uint16_t shooter_17mm_1_barrel_heat;
    uint8_t initial_speed;
    int8_t real_vx;
    int8_t real_vy;

} Chassis_Upload_Data_s;


typedef struct
{
    attitude_t gimbal_imu_data;
    float yaw_motor_single_round_angle;
    float pitch_up_angle;
    float pitch_down_angle;
    float pitch_base_relative_angle; // 相对云台基座的pitch实际测量值
    Gimbal_State_e gimbal_state;     // 云台存活状态
    float roll;                      // 车身roll角,用于判断是否翻车

} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;



#pragma pack() // 开启字节对齐,结束前面的#pragma pack(1)

#endif // !ROBOT_DEF_H