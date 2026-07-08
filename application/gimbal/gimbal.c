#include "gimbal.h"
#include "robot_def.h"
#include "rs_motor.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "vision.h"
#include "DM_IMU.h"
#include "bsp_dwt.h"
#include "math.h" // 正弦测试需要 sinf/cosf
#include <string.h>
#include "FreeRTOS.h" // FreeRTOS 任务接口
#include "task.h"     // 任务时间基准
#include "temp.h"

// ==========================================
// 宏定义
// ==========================================
// 重力补偿常量
#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f           // 下pitch自生重力 (nm)
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f // 上pitch对下pitch重力 (nm)
#define PITCH_UP_GRAVITY_FF 0.9780f               // 上pitch重力 (nm)

// Yaw 摩擦前馈
#define YAW_FRICTION_FEEDFORWARD 0.0f // yaw轴摩擦前馈

// Yaw 速度规划器比例
#define YAW_TARGET_SPEED_PLANNER_RATIO 1.0f

// 控制周期
#define GIMBAL_CONTROL_DT_S 0.002f

// 下 pitch 限速限加速度
#define PITCH_DOWN_REF_MAX_VEL_DEG_S 240.0f
#define PITCH_DOWN_REF_MAX_ACC_DEG_S2 1200.0f

#define PITCH_INERTIA 0.0132f // 上pitch转动惯量，kg*m^2
#define YAW_INERTIA 0.0198f   // yaw转动惯量，kg*m^2

// 注：PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG 依赖于 gimbal_cmd_recv，定义在变量声明之后。

// ==========================================
// 全局变量
// ==========================================

// --- 主要实例 ---
static attitude_t *gimba_IMU_data;        // c板bmi088数据
static RSMotorInstance *yaw_motor;        // yaw电机
static DMMotorInstance *pitch_down_motor; // 下pitch电机
static DMMotorInstance *pitch_up_motor;   // 上pitch电机
static DM_IMU_Instance_s *dm_imu;         // 达秒IMU实例指针

// --- 通信 ---
// 通信对象
static Publisher_t *gimbal_pub;            // gimbal->cmd
static Subscriber_t *gimbal_sub;           // cmd->gimbal
static Subscriber_t *chassis_feedback_sub; // chassis->gimbal
// 消息内容
static Gimbal_Upload_Data_s gimbal_feedback_data;   // gimbal->cmd
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;           // cmd-gimbal
static Chassis_Upload_Data_s chassis_feedback_data; // chassis->gimbal

// 说明:
// - gimbal_cmd_recv.yaw_ref* 采用世界系yaw语义
// - gimbal_cmd_recv.pitch_ref* 采用相对云台基座的pitch语义
// - 发给视觉的裸 pitch / pitch_vel 也统一为相对云台基座的pitch语义

// --- 测量与反馈 ---
static float gimbal_base_relative_pitch_meas; // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)
static float pitch_base_relative_gyro_deg_s;  // 相对云台基座的pitch角速度

// --- 前馈与控制 ---
static float pitch_down_gravity_feedforward; // 用于存储下pitch重力补偿前馈值
static float pitch_up_gravity_feedforward;   // 用于存储上pitch重力补偿前馈值
static float pitch_base_relative_gyro_feedforward, yaw_gy_feedforward;
static float pitch_up_feedforward; // 上pitch速度前馈（由pitch_ref_dot提供）
static float pitch_torque_feedforward, yaw_torque_feedforward;
static float pitch_up_total_feedforward; // 重力补偿前馈与参考加速度力矩前馈之和
static float pitch_ref_dot_deg_s;
static float yaw_ref_dot_deg_s; // 两轴拆分判断，避免手动pitch震荡时同时影响yaw策略
static float pitch_base_relative_gyro_filtered_deg_s;
static uint8_t use_direct_pitch_ref_derivatives; // 上pitch是否优先直接使用 cmd 整形后的 pitch_ref_dot 作为目标速度
static uint8_t use_direct_yaw_ref_derivatives;   // yaw是否优先直接使用 cmd 整形后的 yaw_ref_dot 作为目标速度

// --- 时间基准 ---
static float now_ms;

// --- 可调参数 ---
static float yaw_kp_tunable = 0.12f;
static float yaw_kd_tunable = 0.05f;

// ==========================================
// 依赖变量的宏定义
// ==========================================
#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg)

// ==========================================
// 辅助函数定义
// ==========================================

/**
 * @brief Fallback speed planner，仅在 cmd 未提供有效 ref_dot 时使用。
 */
static float speed_planner(float current_target, float *last_target, float *planned_speed, float max_speed_deg_s, float max_acc_deg_s2)
{
    float diff = current_target - *last_target;
    if (diff > 180.0f)
        diff -= 360.0f;
    if (diff < -180.0f)
        diff += 360.0f;

    float raw_speed = clamp_float(diff / GIMBAL_CONTROL_DT_S, -max_speed_deg_s, max_speed_deg_s);
    float max_speed_step = fabsf(max_acc_deg_s2) * GIMBAL_CONTROL_DT_S;
    *last_target = current_target;

    *planned_speed = step_towards_float(*planned_speed, raw_speed, max_speed_step);
    return *planned_speed;
}

static float calculate_pitch_down_gravity_feedforward(float lower_joint_deg, float upper_joint_deg)
{
    float lower_joint_rad = lower_joint_deg * DEGREE_2_RAD;
    float upper_joint_absolute_rad = (lower_joint_deg + upper_joint_deg - 180.0f) * DEGREE_2_RAD;

    float lower_link_gravity = PITCH_DOWN_SELF_GRAVITY_FF * cosf(lower_joint_rad);
    float upper_assembly_gravity = PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF * cosf(upper_joint_absolute_rad);

    return lower_link_gravity + upper_assembly_gravity;
}

/**
 * @brief 运动学逆解 (IK)：将 base-relative pitch ref 映射到上pitch关节角。
 *
 * gimbal_base_relative_pitch_meas = pitch_up_joint - pitch_down_joint
 *                                   - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - zero_offset
 * 因此若希望 pitch_ref 与 gimbal_base_relative_pitch_meas 处于同一坐标系，则：
 * pitch_up_joint_target = pitch_ref + pitch_down_joint
 *                         + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + zero_offset
 */
static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg)
{
    return pitch_ref_deg + pitch_down_joint_deg + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
}

// ==========================================
// GimbalInit — 云台初始化
// ==========================================

void GimbalInit()
{
    gimba_IMU_data = INS_Init(); // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    IMU_CAN_Init_Config_s dm_imu_config = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
            .rx_id = 0x13,
        },
    };
    dm_imu = DM_IMU_Init(&dm_imu_config);        // 初始化DM_IMU并获取实例指针
    IMU_Mode_Set(dm_imu, DM_IMU_DataType_euler); // 设置IMU工作模式为欧拉角模式
    // YAW,can1,RS05
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = &hcan1,
            .tx_id = 1,
            .rx_id = 0xfd,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,                 // OTHER_FEED
            .speed_feedback_source = OTHER_FEED,                 // OTHER_FEED
            .outer_loop_type = OPEN_LOOP,                        // ANGLE_LOOP
            .close_loop_type = OPEN_LOOP,                        // SPEED_LOOP | ANGLE_LOOP
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE, // c板陀螺仪反馈方向与电机相反！！！
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,        // MOTOR_DIRECTION_REVERSE 修改
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = RS05,
    };

    // 下面的PITCH,can2,dm4310p
    Motor_Init_Config_s pitch_down_config = {
        .can_init_config = {
            .can_handle = &hcan2, // can2
            .tx_id = 1,
            .rx_id = 0x11,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = DM4310,
    };

    // 上面的PITCH,can2,dm4310
    Motor_Init_Config_s pitch_up_config = {
        .can_init_config = {
            .can_handle = &hcan2,
            .tx_id = 2,
            .rx_id = 0x12,
        },
        .controller_param_init_config = {
            .other_speed_feedback_ptr = &pitch_base_relative_gyro_deg_s, //(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_total_feedforward,      // 重力补偿前馈与力矩前馈之和
            .speed_feedforward_ptr = &pitch_up_feedforward,              // 视觉发送的速度前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = DM4310,
    };

    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = RSMotorInit(&yaw_config);
    pitch_down_motor = DMMotorInit(&pitch_down_config);
    pitch_up_motor = DMMotorInit(&pitch_up_config);

    // pitch_down_motor->pos_limit_enable = 1;
    pitch_down_motor->pos_limit_min = 0.0f;  // 下限,单位度    机械限位0度
    pitch_down_motor->pos_limit_max = 75.0f; // 上限,单位度   机械限位80度
    // 按用户要求：取消上pitch关节的本地目标角限位，保留下pitch机械保护。
    // pitch_up_motor->pos_limit_enable = 1;
    // pitch_up_motor->pos_limit_min = -10.0f;
    // pitch_up_motor->pos_limit_max = 90.0f;

    // vision_to_init();
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_feedback_sub = SubRegister("chassis_feedback", sizeof(Chassis_Upload_Data_s)); // 订阅底盘状态数据
}

// ==========================================
// GimbalTask — 云台控制核心任务
// ==========================================

void GimbalTask()
{
    /* --------------------------------------------------------------------------------------------- */
    /* 一：获取数据 */
    /* --------------------------------------------------------------------------------------------- */
    // 获取时间
    static uint8_t last_reset_seq = 0;
    now_ms = DWT_GetTimeline_ms();
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // 获取底盘上报数据，主要用于视觉模式下的坐标变换
    SubGetMessage(chassis_feedback_sub, &chassis_feedback_data);

    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.position - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE;
    pitch_base_relative_gyro_filtered_deg_s = 0.3f * pitch_base_relative_gyro_deg_s + 0.7f * pitch_base_relative_gyro_filtered_deg_s;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);
    /* --------------------------------------------------------------------------------------------- */
    /* 二：处理数据 */
    /* --------------------------------------------------------------------------------------------- */
    /* --------------------------------------------------------------------------------------------- */
    /* 三：计算 */
    /* --------------------------------------------------------------------------------------------- */
    // 共用
    // yaw
    // 上pitch
    // 下pitch
    /* --------------------------------------------------------------------------------------------- */
    /* 四：电机输出 */
    /* --------------------------------------------------------------------------------------------- */

    if (gimbal_cmd_recv.reset_seq != last_reset_seq) // 云台电机复位
    {
        // 清除电机错误保护(尤其是灵足电机老是堵转保护)
        RSMotorSetMode(RS_CMD_CLEAR_ERROR, yaw_motor);

        DMMotorSetMode(DM_CMD_RESET_MODE, pitch_down_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_RESET_MODE, pitch_up_motor);
        DWT_Delay(0.1);
        RSMotorSetMode(RS_CMD_RESET_MODE, yaw_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, pitch_down_motor);
        DWT_Delay(0.1);
        DMMotorSetMode(DM_CMD_MOTOR_MODE, pitch_up_motor);
        DWT_Delay(0.1);
        RSMotorSetMode(RS_CMD_MOTOR_MODE, yaw_motor);
        DWT_Delay(0.1);
        last_reset_seq = gimbal_cmd_recv.reset_seq;
    }

    // 更新重力补偿前馈值
    pitch_down_gravity_feedforward = calculate_pitch_down_gravity_feedforward(
        pitch_down_motor->measure.position,
        pitch_up_motor->measure.position);
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD); // 上pitch重力补偿前馈

    // 提取状态控制相关的局部变量
    float pitch_up_joint_target_deg = pitch_up_motor->measure.position; // 上pitch关节目标角度(由pitch_ref映射得到)
    uint8_t pitch_up_enable_mit = 0;                                    // 是否执行上pitch的MIT力矩输出

    float pitch_down_joint_target_deg = pitch_down_motor->measure.position; // 下pitch关节目标角度(仅用于收纳/展开等机构位姿)
    uint8_t pitch_down_enable_mit = 0;

    float yaw_world_target_deg = yaw_motor->motor_controller.angle_PID.Measure; // 世界系yaw目标角度
    uint8_t yaw_enable_mit = 0;
    uint8_t pitch_control_enabled = gimbal_cmd_recv.pitch_control_enabled;

    // 共享参考字段语义见 robot_def.h 中 Gimbal_Ctrl_Cmd_s 的接口说明。
    // 这里根据模式消费这些参考并完成控制切换。
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        DMMotorStop(pitch_down_motor);
        DMMotorStop(pitch_up_motor);
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        RSMotorEnable(yaw_motor);
        // RSMotorOuterLoop(yaw_motor, ANGLE_LOOP); // 手动MIT不再需要调用传统PID循环
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;
        yaw_enable_mit = 1;

        if (pitch_control_enabled)
        {
            pitch_down_joint_target_deg = gimbal_cmd_recv.pitch_down_ref;
            pitch_down_enable_mit = 1;

            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);

            if (gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
            {
                // 过洞模式下下pitch仍执行机构位姿目标；上pitch继续承接pitch_ref瞄准语义
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(gimbal_cmd_recv.pitch_ref, pitch_down_joint_target_deg);
                pitch_up_enable_mit = 1;
            }
            else
            {
                // GYRO模式核心: yaw_ref跟踪世界系yaw; pitch_ref跟踪相对云台基座的pitch
                // 非过洞状态下下pitch虽然主要保持展开位姿，但实际关节角仍可能与标称展开位有常值偏差；
                // 因此这里按当前下pitch实际角度参与逆解，减少由固定部署位假设引入的常值pitch偏差。
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(gimbal_cmd_recv.pitch_ref, pitch_down_motor->measure.position);
                pitch_up_enable_mit = 1;
            }
        }
        else
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
            pitch_down_enable_mit = 0;
            pitch_up_enable_mit = 0;
        }
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转
    case GIMBAL_FREE_MODE:
        RSMotorEnable(yaw_motor);
        // RSMotorOuterLoop(yaw_motor, ANGLE_LOOP);
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;
        yaw_enable_mit = 1;

        if (pitch_control_enabled)
        {
            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);

            pitch_down_joint_target_deg = gimbal_cmd_recv.pitch_down_ref;
            pitch_down_enable_mit = 1;

            // FREE模式下仍保持相同语义:
            // yaw_ref 是世界系yaw参考; pitch_ref 是相对云台基座的pitch参考
            // 这里同样按当前下pitch实际角度参与逆解，减少固定展开位假设导致的常值pitch偏差。
            pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(gimbal_cmd_recv.pitch_ref, pitch_down_motor->measure.position);
            pitch_up_enable_mit = 1;
        }
        else
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
            pitch_down_enable_mit = 0;
            pitch_up_enable_mit = 0;
        }
        break;
    default:
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    }

    if (yaw_motor->daemon->temp_count == 0 && pitch_down_motor->motor_daemon->temp_count == 0 && pitch_up_motor->motor_daemon->temp_count == 0)
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_DEAD;
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }
    // 当前控制使用双pitch编码器反解得到的 base-relative pitch 角度（即上pitch相对云台基座），避免依赖 DM IMU 的 pitch 姿态。
    // 这里减去的是 base-relative 测量链的机械偏置与零偏；机构几何常量 PITCH_UP_GEOMETRY_OFFSET_DEG 不参与此测量定义。
    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.position - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);

    // 视觉链、控制链、反馈链中的裸 pitch 已统一到 base-relative 语义
    pitch_ref_dot_deg_s = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
    yaw_ref_dot_deg_s = gimbal_cmd_recv.yaw_ref_dot * RAD_2_DEGREE;
    float pitch_ref_ddot_deg_s2 = gimbal_cmd_recv.pitch_ref_ddot * RAD_2_DEGREE;
    float yaw_ref_ddot_deg_s2 = gimbal_cmd_recv.yaw_ref_ddot * RAD_2_DEGREE;
    if (!isfinite(pitch_ref_ddot_deg_s2))
    {
        pitch_ref_ddot_deg_s2 = 0.0f;
    }
    else if (pitch_ref_ddot_deg_s2 > PITCH_REF_MAX_ACC_DEG_S2)
    {
        pitch_ref_ddot_deg_s2 = PITCH_REF_MAX_ACC_DEG_S2;
    }
    else if (pitch_ref_ddot_deg_s2 < -PITCH_REF_MAX_ACC_DEG_S2)
    {
        pitch_ref_ddot_deg_s2 = -PITCH_REF_MAX_ACC_DEG_S2;
    }
    if (!isfinite(yaw_ref_ddot_deg_s2))
    {
        yaw_ref_ddot_deg_s2 = 0.0f;
    }
    else if (yaw_ref_ddot_deg_s2 > YAW_REF_MAX_ACC_DEG_S2)
    {
        yaw_ref_ddot_deg_s2 = YAW_REF_MAX_ACC_DEG_S2;
    }
    else if (yaw_ref_ddot_deg_s2 < -YAW_REF_MAX_ACC_DEG_S2)
    {
        yaw_ref_ddot_deg_s2 = -YAW_REF_MAX_ACC_DEG_S2;
    }
    use_direct_pitch_ref_derivatives = isfinite(pitch_ref_dot_deg_s);
    use_direct_yaw_ref_derivatives = isfinite(yaw_ref_dot_deg_s);

    float pitch_ref_speed_valid = use_direct_pitch_ref_derivatives && fabsf(pitch_ref_dot_deg_s) > 0.01f;
    float yaw_ref_speed_valid = use_direct_yaw_ref_derivatives && fabsf(yaw_ref_dot_deg_s) > 0.01f;

    // Acceleration feedforward uses the identified inertia and the shared physical accel limit.
    pitch_base_relative_gyro_feedforward = -gimba_IMU_data->Gyro[1] * RAD_2_DEGREE;
    yaw_gy_feedforward = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE + (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : 0.0f);
    pitch_up_feedforward = pitch_ref_speed_valid ? pitch_ref_dot_deg_s : 0.0f;
    pitch_torque_feedforward = PITCH_INERTIA * (pitch_ref_ddot_deg_s2 * DEGREE_2_RAD);
    yaw_torque_feedforward = 0.0f;
    pitch_up_total_feedforward = pitch_up_gravity_feedforward + pitch_torque_feedforward;

    if (yaw_ref_speed_valid)
    {
        if (yaw_ref_dot_deg_s > 0.0f)
        {
            yaw_torque_feedforward += YAW_FRICTION_FEEDFORWARD;
        }
        else if (yaw_ref_dot_deg_s < 0.0f)
        {
            yaw_torque_feedforward -= YAW_FRICTION_FEEDFORWARD;
        }
    }
    else if (fabsf(yaw_gy_feedforward) > 0.01f)
    {
        yaw_torque_feedforward += (yaw_gy_feedforward > 0.0f) ? YAW_FRICTION_FEEDFORWARD : -YAW_FRICTION_FEEDFORWARD;
    }

    yaw_torque_feedforward += YAW_INERTIA * (yaw_ref_ddot_deg_s2 * DEGREE_2_RAD);

    // 上Pitch MIT 阻抗控制

    if (pitch_up_enable_mit)
    {
        // 1. 速度规划器 (解决RC模式下无目标速度的问题)
        static float last_motor2_target_deg_raw = 0.0f;
        static float planned_target_speed = 0.0f;

        uint8_t pitch_direct_derivative_mode =
            (gimbal_cmd_recv.manual_direct_ref_derivatives && use_direct_pitch_ref_derivatives) ? 1u : 0u;
        float target_speed;
        if (pitch_direct_derivative_mode)
        {
            target_speed = pitch_ref_dot_deg_s;
            last_motor2_target_deg_raw = pitch_up_joint_target_deg;
            planned_target_speed = pitch_ref_dot_deg_s;
        }
        else
        {
            float target_speed_planner = speed_planner(pitch_up_joint_target_deg, &last_motor2_target_deg_raw, &planned_target_speed,
                                                       PITCH_REF_MAX_VEL_DEG_S, PITCH_REF_MAX_ACC_DEG_S2);
            target_speed = pitch_ref_speed_valid ? pitch_ref_dot_deg_s : target_speed_planner;
        }

        // 2. 调用封装好的 MIT 阻抗控制公式
        float mit_kp = 0.115f;
        float mit_kd = 0.012f;

        // 角度环改用编码器关节角，速度环继续使用 IMU 的 pitch 角速度，避免动态欧拉角误差进入位置误差项。
        float pitch_up_joint_meas_deg = pitch_up_motor->measure.position;

        // pitch_up_total_feedforward 已通过 DM 电机控制器的 current_feedforward_ptr 注入，
        // 这里的 MIT 力矩只保留位置/速度误差项，避免前馈被重复叠加后在向下运动时顶出异响和振荡。
        float mit_torque_cmd = calculate_mit_torque(
            pitch_up_joint_meas_deg, pitch_up_joint_target_deg,
            pitch_base_relative_gyro_filtered_deg_s, target_speed, // 使用滤波后的 IMU pitch 角速度
            mit_kp, mit_kd, 0.0f);

        if (target_speed >= 0.0f)
        {
            mit_torque_cmd += 0.12f;
        }
        else
        {
            mit_torque_cmd += 0.04f;
        }

        // 3. 覆盖发送目标力矩
        // DMMotorSetRef(pitch_up_motor, mit_torque_cmd);
        DMMotorSetRef(pitch_up_motor, 0);
    }

    // Yaw MIT 阻抗控制

    if (yaw_enable_mit)
    {
        // 1. 速度规划器 (解决RC模式下无目标速度的问题)
        static float last_yaw_target_deg = 0.0f;
        static float planned_target_speed_yaw = 0.0f;

        float target_speed_planner_yaw = speed_planner(yaw_world_target_deg, &last_yaw_target_deg, &planned_target_speed_yaw,
                                                       YAW_REF_MAX_VEL_DEG_S, YAW_REF_MAX_ACC_DEG_S2);
        target_speed_planner_yaw *= YAW_TARGET_SPEED_PLANNER_RATIO;

        // 视觉直通模式下，严格使用 cmd 下发的 yaw_ref_dot（即使瞬时为 0）；
        // 其余模式保持原有策略：只有 ref_dot 缺失/清零时回退本地 planner。
        uint8_t yaw_direct_derivative_mode = ((gimbal_cmd_recv.manual_direct_ref_derivatives && use_direct_yaw_ref_derivatives)) ? 1u : 0u;
        float target_speed_yaw = yaw_direct_derivative_mode
                                     ? yaw_ref_dot_deg_s
                                     : (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : target_speed_planner_yaw);

        float yaw_rate_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;

        // 2. 准备 MIT 公式参数
        float mit_kp_yaw = yaw_kp_tunable;
        float mit_kd_yaw = yaw_kd_tunable;

        // 注意 IMU 反馈极性可能与电机相反，确保减去的是同向真实角速度
        // yaw_ref / yaw_ref_dot / yaw_ref_ddot 均以世界系yaw定义
        float mit_torque_cmd_yaw = calculate_mit_torque(
            gimba_IMU_data->YawTotalAngle, yaw_world_target_deg,
            yaw_rate_deg_s, target_speed_yaw,
            mit_kp_yaw, mit_kd_yaw, yaw_torque_feedforward);

        // 3. 输出给 RS 电机 (确保外环是开环/力矩模式)
        // RSMotorSetRef(yaw_motor, mit_torque_cmd_yaw);
        RSMotorSetRef(yaw_motor, 0);
    }

    // 下Pitch (连杆二) MIT 阻抗控制

    if (pitch_down_enable_mit)
    {
        // 速度规划器 (先计算规划目标速度，再进行限幅)
        static float last_motor1_target_deg_raw = 0.0f;
        static float planned_target_speed_m1 = 0.0f;

        float target_speed_planner_m1 = speed_planner(pitch_down_joint_target_deg, &last_motor1_target_deg_raw, &planned_target_speed_m1,
                                                      PITCH_DOWN_REF_MAX_VEL_DEG_S, PITCH_DOWN_REF_MAX_ACC_DEG_S2);

        // 1. 限位保护 (非常重要，防止超行程)
        if (pitch_down_joint_target_deg > pitch_down_motor->pos_limit_max)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_max;
        if (pitch_down_joint_target_deg < pitch_down_motor->pos_limit_min)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_min;

        // 下pitch主要执行 pitch_down_ref 对应的机构位姿目标，一般不直接使用视觉pitch动态前馈
        float target_speed_m1 = target_speed_planner_m1;

        // 添加由于上pitch运动带来的反作用力矩（或惯性耦合）前馈补偿
        // 使用滤波后的陀螺仪速度，更加平滑且物理意义更强
        float upper_pitch_dynamic_coupling = 0.015f * pitch_base_relative_gyro_filtered_deg_s;
        float total_feedforward_m1 = pitch_down_gravity_feedforward - upper_pitch_dynamic_coupling;

        // 2. 计算力矩
        float mit_kp_m1 = 0.7;  // 需要调试
        float mit_kd_m1 = 0.04; // 需要调试
        float mit_torque_cmd_m1 = calculate_mit_torque(
            pitch_down_motor->measure.position, pitch_down_joint_target_deg,
            pitch_down_motor->measure.velocity, target_speed_m1,
            mit_kp_m1, mit_kd_m1, total_feedforward_m1);

        // 3. 输出
        // DMMotorSetRef(pitch_down_motor, mit_torque_cmd_m1);
        DMMotorSetRef(pitch_down_motor, 0);
    }

    /* --------------------------------------------------------------------------------------------- */
    /* 五：发送消息 */
    /* --------------------------------------------------------------------------------------------- */
    // 发给视觉的云台姿态数据：裸 pitch / pitch_vel 已统一为"上pitch相对云台基座"
    VisionSetAltitude(gimba_IMU_data->Yaw, gimbal_base_relative_pitch_meas, dm_imu->IMU_Driver_Data.roll, pitch_down_motor->measure.position);
    VisionSetGimbalSpeed(pitch_base_relative_gyro_deg_s / RAD_2_DEGREE, gimba_IMU_data->Gyro[2], gimba_IMU_data->Gyro[0]);

    // gimbal->cmd
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.position;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    gimbal_feedback_data.pitch_base_relative_angle = gimbal_base_relative_pitch_meas;
    gimbal_feedback_data.roll = dm_imu->IMU_Driver_Data.roll;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
