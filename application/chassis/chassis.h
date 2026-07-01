#ifndef CHASSIS_H
#define CHASSIS_H

#include "LK_motor.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "super_cap.h"
#include "light_gate.h"
#include "message_center.h"
#include "referee_task.h"
#include "controller.h"
#include "drv_math.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "general_def.h"
#include "bsp_dwt.h"
#include "referee_UI.h"
#include "arm_math.h"

// 舵向电机校准速度
#define STEER_MOTOR_CALIB_SPEED 500

enum
{
    left = 0,
    right = 1,
};
typedef enum
{
    STEER_CALIB_NONE = 0,
    STEER_CALIB_LEFT_DONE = 1,
    STEER_CALIB_RIGHT_DONE = 2,
    STEER_CALIB_BOTH_DONE = 3
} Steer_Calib_Flag_e; // 舵向电机零点校准状态标志位
typedef enum
{
    ZERO_REVERSE = 0,
    ZERO_FORWARD = 1
} ZeroDirection_e;

typedef struct
{
    LKMotorInstance *motor;   // 目前轮向电机我们只选了翎控
    float Target_Wheel_Omega; // 目标轮向电机的角速度
} Motor_Wheel_s;              // 轮向电机类
typedef struct
{
    DJIMotorInstance *motor;        // 目前舵向电机我们只选了DJI电机
    ZeroDirection_e zero_direction; // 舵向电机零点方向
    float Target_Steer_Angle;       // 目标舵向电机的角度
    float Now_Steer_Angle;          // 当前舵向电机的角度
} Motor_Steer_s;                    // 舵向电机类
typedef struct
{
    float Taget_chassis_vx;
    float Taget_chassis_vy;
    float Taget_chassis_wz;
    float Now_chassis_vx;
    float Now_chassis_vy;
    float Now_chassis_wz;
} Chassis_Velocity_s; // 底盘速度类

/**
 * @brief 底盘应用初始化,请在开启rtos之前调用(目前会被RobotInit()调用)
 *
 */
void ChassisInit();

/**
 * @brief 底盘应用任务,放入实时系统以一定频率运行
 *
 */
void ChassisTask();

#endif // CHASSIS_H