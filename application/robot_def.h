/**
 * @file robot_def.h
 * @brief Shared robot protocol definitions.
 */

#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include <stdint.h>

/* Board selection for this workspace. */
#define CHASSIS_BOARD
/* #define GIMBAL_BOARD */
/* #define ONE_BOARD */

/* Vision transport selection. */
#define VISION_USE_VCP
/* #define VISION_USE_UART */

/* Geometry and calibration constants. */
#define YAW_CHASSIS_ALIGN_ANGLE_DEG 245.66855f
#define YAW_CHASSIS_OFFSET_DIRECTION -1.0f
#define YAW_CHASSIS_OFFSET_COMPENSATION_DEG -115.0f
#define YAW_CHASSIS_FOLLOW_COMPENSATION_DEG 203.0f
//#define YAW_CHASSIS_ROTATE_COMPENSATION_DEG 40.0f
#define YAW_CHASSIS_ROTATE_COMPENSATION_DEG 45.0f
#define PITCH_HORIZON_ECD 3412
#define PITCH_MAX_ANGLE 0
#define PITCH_MIN_ANGLE 0

#define PITCH_DOWN_DEPLOY_REF 57.012f
#define PITCH_UP_HORIZONTAL_JOINT_DEG 62.2f
#define PITCH_UP_GEOMETRY_OFFSET_DEG (PITCH_UP_HORIZONTAL_JOINT_DEG - PITCH_DOWN_DEPLOY_REF)
#define PITCH_CALIB_DEPLOY_PITCH_DOWN_FEEDBACK_DEG 73.54f
#define PITCH_CALIB_DEPLOY_LEVEL_PITCH_UP_FEEDBACK_DEG 116.03f
#define PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG 5.84f
#define PITCH_BASE_RELATIVE_CALIB_TARGET_MEAS_DEG 0.0f
#define PITCH_BASE_RELATIVE_MEAS_BIAS_DEG ((PITCH_CALIB_DEPLOY_LEVEL_PITCH_UP_FEEDBACK_DEG) - (PITCH_CALIB_DEPLOY_PITCH_DOWN_FEEDBACK_DEG) - (PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG))
#define PITCH_BASE_RELATIVE_ZERO_OFFSET_CALIB_RESULT_DEG ((PITCH_BASE_RELATIVE_MEAS_BIAS_DEG) - (PITCH_BASE_RELATIVE_CALIB_TARGET_MEAS_DEG))
#define PITCH_REF_CMD_LIMIT_UPPER_DEG 30.0f
#define PITCH_REF_CMD_LIMIT_LOWER_DEG -15.0f

#define ONE_BULLET_DELTA_ANGLE 45
#define REDUCTION_RATIO_LOADER 36.0f
#define NUM_PER_CIRCLE 10

#define ROBOT_MASS 19.94f
#define GRAVITY_ACCEL 9.8f
#define COEF_FRICTION 0.7f
#define ROBOT_INERTIA_Z 457952.923f

#define WHEEL_BASE 404.47f
#define TRACK_WIDTH 404.47f
#define CENTER_GIMBAL_OFFSET_X 0
#define CENTER_GIMBAL_OFFSET_Y 0
#define RADIUS_WHEEL 52.5f
#define REDUCTION_RATIO_WHEEL 19.0f
#define LEFT_STEER_ERREOR -66.0f
#define RIGHT_STEER_ERREOR 0
#define REDUCTION_RATIO_STEER 8.0f

#define GYRO2GIMBAL_DIR_YAW 1
#define GYRO2GIMBAL_DIR_PITCH -1
#define GYRO2GIMBAL_DIR_ROLL 1

#define PITCH_INERTIA 0.0190f
#define YAW_INERTIA 0.0088f
#define PITCH_REF_MAX_VEL_DEG_S 480.0f
#define PITCH_REF_MAX_ACC_DEG_S2 2000.0f
#define YAW_REF_MAX_VEL_DEG_S 720.0f
#define YAW_REF_MAX_ACC_DEG_S2 1100.0f

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1)

typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

typedef enum 
{
    CHASSIS_ZERO_FORCE = 0,
    CHASSIS_FIND_ZERO,
    CHASSIS_ROTATE,
    CHASSIS_NO_FOLLOW,
    CHASSIS_FOLLOW_GIMBAL_YAW,
} chassis_mode_e;
typedef chassis_mode_e uint8_t;
typedef enum
{
    GIMBAL_ZERO_FORCE = 0,
    GIMBAL_FREE_MODE,
    GIMBAL_GYRO_MODE,
} gimbal_mode_e;

typedef enum 
{
    GIMBAL_CONTROL_REMOTE,
    GIMBAL_CONTROL_MOUSE,
    GIMBAL_CONTROL_VISION,
} GimbalControlMode_e;

typedef enum
{
    VISION_OFF = 0,
    VISION_ON,
} vision_mode_e;

typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,
    FRICTION_ON,
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,
    LID_CLOSE,
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,
    LOAD_REVERSE,
    LOAD_1_BULLET,
    LOAD_3_BULLET,
    LOAD_BURSTFIRE,
} loader_mode_e;

typedef enum
{
    GIMBAL_ALIVE = 0,
    GIMBAL_DEAD,
} Gimbal_State_e;

typedef enum
{
    HOLE_PASSING_OFF = 0,
    HOLE_PASSING_ON,
} hole_passing_mode_e;

typedef struct
{
    float chassis_power_mx;
} Chassis_Power_Data_s;

typedef struct
{
    int16_t vx;
    int16_t vy;
    float offset_angle;
    chassis_mode_e chassis_mode;
    uint8_t vision_mode : 3;
    uint8_t hole_passing_mode : 1;
    uint8_t key_shift : 1;
    uint8_t friction_mode : 1;
    uint8_t load_mode : 3;
    uint8_t shoot_rate : 4;
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw_ref; 
    float pitch_down_ref;
    float pitch_ref;
    float pitch_base_relative_zero_offset_deg;
    float chassis_rotate_wz;

    float pitch_ref_dot;
    float yaw_ref_dot;

    float pitch_ref_ddot;
    float yaw_ref_ddot;
    uint8_t manual_direct_ref_derivatives;
    float yaw_total_angle;
    uint8_t follow_complete_flag;
    uint8_t pitch_control_enabled;
    hole_passing_mode_e hole_passing_mode;
    gimbal_mode_e gimbal_mode;
    uint8_t reset_seq;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    int32_t friction_speed_offset;
    uint16_t rest_heat;
    uint16_t heat_limit;
    uint16_t heat_cooling_rate;
    float shoot_rate;
    float actual_bullet_speed;
    uint8_t robot_level;
    uint8_t game_status;
} Shoot_Ctrl_Cmd_s;

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    /* attitude_t chassis_imu_data; */
#endif
    uint8_t robot_level : 4;
    uint8_t robot_color : 1;
    uint8_t follow_complete_flag : 1;
    uint8_t game_status : 1;
    uint16_t shooter_17mm_1_barrel_heat;
    uint16_t shooter_barrel_heat_limit;
    uint16_t shooter_barrel_cooling_value;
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
    float pitch_base_relative_angle;
    Gimbal_State_e gimbal_state;
    float roll;
} Gimbal_Upload_Data_s;

typedef struct
{
    uint8_t rest_heat;
    Bullet_Speed_e bullet_speed;
    uint32_t bullet_count;
} Shoot_Upload_Data_s;

#pragma pack()

#endif /* ROBOT_DEF_H */