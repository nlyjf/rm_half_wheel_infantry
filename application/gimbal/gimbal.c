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
#include "debug_uart6.h" // 引入 UART6 上位机发送支持
#include "math.h"        // 重力补偿需要 cosf
#include "mit_controller.h"
#include <string.h>
#include "FreeRTOS.h" // FreeRTOS 任务接口
#include "task.h"     // 任务时间基准
#include "axis.h"

static float calib_debug_acc_deg_s2;
static float calib_debug_torque_nm;

/********************************************************************** */
/***************************** 外部原始数据 **************************** */
/********************************************************************** */
// 实例结构体
static attitude_t *gimba_IMU_data;        // 云台IMU数据
static DM_IMU_Instance_s *dm_imu;         // DM系列IMU实例（外部IMU）
static RSMotorInstance *yaw_motor;        // yaw轴电机
static DMMotorInstance *pitch_down_motor; // 下pitch电机
static DMMotorInstance *pitch_up_motor;   // 上pitch电机
// 发布接收和对应信息
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
static Axis_t yaw_axis, pitch_up_axis, pitch_down_axis;
/********************************************************************** */
/******************************* 中间变量 ****************************** */
/********************************************************************** */
// 说明:
// gimbal_cmd_recv.yaw_ref* 采用世界系yaw语义
// gimbal_cmd_recv.pitch_ref* 采用相对云台基座的pitch语义
// 发给视觉的裸 pitch / pitch_vel 也统一为相对云台基座的pitch语义
float pitch_v_base;            // 相对云台基座的pitch角速度测量值 (°/s)，DM IMU
static float pitch_down_ff_g;  // 用于存储下pitch重力补偿前馈值
static float pitch_up_ff_g;    // 用于存储上pitch重力补偿前馈值
static float roll;             // 当前发送给视觉的roll角度
static float pitch_x_base;     // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)
static float yaw_x_ref_dbg;    // yaw目标位置调试变量 (°)
static float yaw_x_fb_dbg;     // yaw角度反馈调试变量 (°，已校正极性)
static float pitch_v_base_lpf; // 相对基座pitch角速度一阶低通滤波值 (°/s)
static float pitch_v_ff;       // pitch速度前馈，前者对应相对云台基座pitch
static float yaw_v_ff;         // yaw速度前馈，前者对应相对云台基座pitch
static float pitch_up_v_ff;    // 上pitch速度前馈（由pitch_ref_dot提供）
// feedforward computed inside Axis_t now
static uint8_t pitch_v_ref_valid; // 上pitch是否优先直接使用 cmd 整形后的 pitch_ref_dot 作为目标速度
static uint8_t yaw_v_ref_valid;   // yaw是否优先直接使用 cmd 整形后的 yaw_ref_dot 作为目标速度
static float pitch_v_ref;         // pitch参考速度解包 (°/s)，来自cmd整形后的pitch_ref_dot
static float yaw_v_ref;           // yaw参考速度解包 (°/s)，两轴拆分判断避免手动pitch震荡时同时影响yaw策略
static float calib_debug_freq_hz; // 扫频当前频率 (Hz)，供调试输出
/********************************************************************** */
/**************************** 实际数据宏定义 *************************** */
/********************************************************************** */
// yaw
#define YAW_TARGET_SPEED_PLANNER_RATIO 1.0f            // yaw速度规划器输出比例系数
#define YAW_MIT_KP 0.4f                                // yaw MIT阻抗控制位置增益 Kp（0.8）
#define YAW_MIT_KD 0.025f                              // yaw MIT阻抗控制速度增益 Kd（0.03/0.022）
#define YAW_IDENTIFIED_INERTIA 0.019f                  // yaw轴辨识转动惯量 (kg·m²)，2026-05-09 1-15Hz扫频
#define YAW_FF_SCALE 1.35f                             // yaw惯性前馈比例，先按最新开环数据上调
#define YAW_COULOMB_FF 0.0f                            // yaw库仑摩擦前馈 (Nm)，符号待二次验证
#define YAW_VISCOUS_FF 0.014f                          // yaw粘性摩擦前馈 (Nm/(rad/s))
#define YAW_DYNAMIC_FRICTION_FEEDFORWARD 0.0f          // yaw旧动摩擦前馈，改用库仑+粘性接口
#define YAW_STATIC_FRICTION_KICK 0.07f                 // yaw静摩擦突破冲击力矩 (Nm)
#define YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S 2.0f // yaw静摩擦判定实际速度阈值 (°/s)
#define YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S 8.0f   // yaw静摩擦判定参考速度阈值 (°/s)
#define YAW_STATIC_FRICTION_KICK_DURATION_S 0.06f      // yaw静摩擦冲击持续时间 (s)
#define YAW_STATIC_FRICTION_STUCK_CONFIRM_S 0.03f      // yaw卡滞确认时间 (s)
#define YAW_STATIC_FRICTION_RETRY_COOLDOWN_S 0.12f     // yaw静摩擦重试冷却时间 (s)
#define YAW_TORQUE_DIR (-1.0f)                         // yaw电机力矩方向: 使yaw_ref增大对应逆时针
#define YAW_VEL_ALPHA 1.0f                             // YAW轴速度低通滤波系数
#ifndef YAW_FRICTION_FEEDFORWARD
#define YAW_FRICTION_FEEDFORWARD 0.0f // yaw摩擦前馈默认 (Nm)，外部可覆盖
#endif
// yaw调参参数
#define YAW_CALIBRATE OFF                  // yaw标定
#define YAW_MODIFY OFF                     // yaw调参
#define YAW_CALIB_SWEEP_AMP_NM 0.8f        // yaw扫频正弦力矩幅值 (Nm)
#define YAW_CALIB_SWEEP_FREQ_START_HZ 1.5f // yaw扫频起始频率 (Hz)
#define YAW_CALIB_SWEEP_FREQ_END_HZ 1.5f   // yaw扫频结束频率 (Hz)
#define YAW_CALIB_SWEEP_DURATION_S 15.0f   // yaw扫频总时长 (s)
#define YAW_CALIB_START_DELAY_S 2.0f       // 使能后延时(s)再开始扫频，等云台稳定
#define YAW_CALIB_DEBUG_PERIOD_MS 1U       // VOFA记录周期，实际受任务周期限制
#define YAW_TUNE_FREQ_HZ 1.5f              // yaw正弦位置指令频率 (Hz)
#define YAW_TUNE_AMPLITUDE_DEG 30.0f       // yaw正弦位置指令幅值 (°)
// 上pitch
#define PITCH_UP_GRAVITY_FF 0.88f // 上pitch重力补偿系数 (Nm)，扫频标定值
#define PITCH_COULOMB_FF 0.040f   // 上pitch库仑摩擦前馈 (Nm)，扫频分析显示<0.01，留小值补偿
#define PITCH_VISCOUS_FF 0.020f   // 上pitch粘性摩擦前馈 (Nm/(rad/s))
#define PITCH_FF_SCALE 1.00f      // 惯性前馈比例，0.0~1.0
#define PITCH_UP_MIT_KP 0.9f      // 正常模式（非测试）pitch MIT位置增益 Kp
#define PITCH_UP_MIT_KD 0.022f    // 正常模式（非测试）pitch MIT速度增益 Kd

#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg) // base-relative pitch零偏 (°)，来自cmd标定
// 上pitch调参参数
#define PITCH_UP_CALIBRATE OFF                  // 上pitch标定
#define PITCH_UP_CALIB_STEP 2                   // 标定子步骤: 1=重力标定, 2=扫频辨识
#define PITCH_UP_CALIB_TORQUE_TEST_NM 0.948f    // 重力标定固定测试力矩 (Nm)
#define PITCH_UP_CALIB_SWEEP_AMP_NM 0.5f        // 扫频正弦力矩幅值 (Nm)
#define PITCH_UP_CALIB_SWEEP_FREQ_START_HZ 1.0f // 扫频起始频率 (Hz)
#define PITCH_UP_CALIB_SWEEP_FREQ_END_HZ 20.0f  // 扫频结束频率 (Hz)
#define PITCH_UP_CALIB_SWEEP_DURATION_S 30.0f   // 扫频总时长 (s)
#define PITCH_UP_CALIB_START_DELAY_S 5.0f       // 使能后延时(s)再开始扫频，等云台稳定
#define PITCH_UP_MODIFY OFF                     // 上pitch调参: 正弦位置跟踪+前馈,调Kd/Kp
#define PITCH_UP_TUNE_FREQ_HZ 1.0f              // 正弦位置指令频率 (Hz)
#define PITCH_UP_TUNE_AMPLITUDE_DEG 5.0f        // 正弦位置指令幅值 (°)
#define PITCH_UP_MAP_WITH_PITCH_DOWN_REF 0      // 上pitch映射时是否使用下pitch参考位置（0=使用实测位置）
// 下pitch
#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f               // 下pitch自身重力前馈力矩 (Nm)
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f     // 下pitch承载上装配体总重力前馈力矩 (Nm)
#define PITCH_DOWN_REF_MAX_VEL_DEG_S 240.0f           // 下pitch参考最大速度 (°/s)
#define PITCH_DOWN_REF_MAX_ACC_DEG_S2 1200.0f         // 下pitch参考最大加速度 (°/s²)
#define PITCH_DOWN_MIT_KP 0.00f                       // 下pitch的kp
#define PITCH_DOWN_MIT_KD 0.01f                       // 下pitch的kd
#define PITCH_DOWN_FEEDFORWARD_ENABLE 1               // 下pitch前馈使能（重力补偿+速度耦合）
#define PITCH_DOWN_TORQUE_DIR (1.0f)                  // 下pitch力矩方向系数，反相时取-1.0
#define PITCH_DOWN_UPPER_VEL_COUPLING_FF_GAIN 0.0f    // 下pitch承载上装配体速度耦合前馈增益
#define PITCH_DOWN_UPPER_ONE_DIR_GAIN 1.0f            // 下pitch受上pitch力矩单向增益
#define PITCH_DOWN_PITCH_UP_TORQUE_COUPLING_GAIN 0.0f // 上pitch反应力矩前馈增益，0=关闭
#define PITCH_DOWN_DEADBAND_DEG 2.0f                  // 速度规划死区 (°)，此范围内 vel_ref=0
#define PITCH_DOWN_DECEL_START_DEG 15.0f              // 减速开始距离 (°)，线性减速段起点
#define PITCH_DOWN_UPHOLD_TORQUE_NM 2.0f              // 维持直立的偏置力矩 (Nm)
// 调试宏
#define ON 1  // 调试开
#define OFF 0 // 调试关

// 辅助函数: 运动学逆解 (IK)
static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg)
{
    // 这里使用的是 base-relative pitch 坐标定义：
    // pitch_x_base = pitch_up_joint - pitch_down_joint - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - zero_offset
    // 注意：电机 total_angle 在臂上仰时减小，因此目标应减去 pitch_ref
    return pitch_down_joint_deg + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG + pitch_ref_deg;
}

static float calculate_pitch_down_ff_g(float lower_joint_deg, float upper_joint_deg)
{
    float lower_joint_rad = lower_joint_deg * DEGREE_2_RAD;
    float upper_joint_absolute_rad = (lower_joint_deg + upper_joint_deg - 180.0f) * DEGREE_2_RAD;

    float lower_link_gravity = PITCH_DOWN_SELF_GRAVITY_FF * cosf(lower_joint_rad);
    float upper_assembly_gravity = -PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF * cosf(upper_joint_absolute_rad);

    return lower_link_gravity + upper_assembly_gravity;
}

#define YAW_CALIB_MODE_TORQUE_CHIRP 1
#define YAW_CALIB_MODE_VEL_SINE_TORQUE 2
#ifndef YAW_CALIB_MODE
#define YAW_CALIB_MODE YAW_CALIB_MODE_VEL_SINE_TORQUE
#endif
#define YAW_CALIB_VEL_SINE_AMP_DEG_S 90.0f
#define YAW_CALIB_VEL_SINE_FREQ_HZ 1.5f
#define YAW_CALIB_OPEN_TORQUE_LIMIT_NM 1.2f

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
            .angle_feedback_source = OTHER_FEED,                // OTHER_FEED
            .speed_feedback_source = OTHER_FEED,                // OTHER_FEED
            .outer_loop_type = OPEN_LOOP,                       // ANGLE_LOOP
            .close_loop_type = OPEN_LOOP,                       // SPEED_LOOP | ANGLE_LOOP
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL, // 取消倒置，避免正反馈或干扰
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,       // MOTOR_DIRECTION_REVERSE 修改
            .feedforward_flag = FEEDFORWARD_NONE,               // 禁用底层前馈，避免解引用 NULL 导致输出乱发散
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
            .feedforward_flag = FEEDFORWARD_NONE,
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
            .other_speed_feedback_ptr = &pitch_v_base,              //(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_axis.ff_torque_nm, // 轴模块计算的总前馈
            .speed_feedforward_ptr = &pitch_up_v_ff,                // 视觉发送的速度前馈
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

#if YAW_CALIBRATE == ON || YAW_MODIFY == ON || PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
    // 调参/标定模式只发送5路，周期由宏控制，避免VOFA数据过密
    DebugUart6_Init(5, YAW_CALIB_DEBUG_PERIOD_MS, 0);
#else
    // 正常模式保留原12路调试输出
    DebugUart6_Init(12, 2, 0);
#endif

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

    // === 初始化轴模块 ===
    {
        // Yaw轴: IMU反馈, 动摩擦+静摩擦突破, 环绕使能
        AxisPhysics_t yaw_phys = {
            .inertia_kgm2 = YAW_IDENTIFIED_INERTIA,
            .ff_scale = YAW_FF_SCALE,
            .coulomb_nm = YAW_COULOMB_FF,
            .viscous_nm_per_rad_s = YAW_VISCOUS_FF,
            .dynamic_friction_nm = YAW_DYNAMIC_FRICTION_FEEDFORWARD,
            .static_kick_nm = YAW_STATIC_FRICTION_KICK,
            .static_speed_thresh_deg_s = YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S,
            .static_ref_thresh_deg_s = YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S,
            .static_kick_duration_s = YAW_STATIC_FRICTION_KICK_DURATION_S,
            .static_stuck_confirm_s = YAW_STATIC_FRICTION_STUCK_CONFIRM_S,
            .static_kick_cooldown_s = YAW_STATIC_FRICTION_RETRY_COOLDOWN_S,
        };
        AxisControl_t yaw_ctrl = {
            .mit_kp = YAW_MIT_KP,
            .mit_kd = YAW_MIT_KD,
            .max_vel_deg_s = YAW_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = YAW_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 1,
            .speed_planner_ratio = YAW_TARGET_SPEED_PLANNER_RATIO,
        };
        Axis_Init(&yaw_axis, &yaw_phys, &yaw_ctrl, NULL);

        // Pitch Up轴: 编码器反馈, 重力+库仑+粘性摩擦, 惯性前馈
        AxisPhysics_t pu_phys = {
            .gravity_nm = PITCH_UP_GRAVITY_FF,
            .inertia_kgm2 = PITCH_INERTIA,
            .ff_scale = PITCH_FF_SCALE,
            .coulomb_nm = PITCH_COULOMB_FF,
            .viscous_nm_per_rad_s = PITCH_VISCOUS_FF,
        };
        AxisControl_t pu_ctrl = {
            .mit_kp = PITCH_UP_MIT_KP,
            .mit_kd = PITCH_UP_MIT_KD,
            .max_vel_deg_s = PITCH_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = PITCH_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 0,
            .speed_planner_ratio = 1.0f,
        };
        Axis_Init(&pitch_up_axis, &pu_phys, &pu_ctrl, NULL);

        // Pitch Down轴: 编码器反馈, 无摩擦/惯性前馈, 位置限幅
        AxisPhysics_t pd_phys = {0};
        AxisControl_t pd_ctrl = {
            .mit_kp = PITCH_DOWN_MIT_KP,
            .mit_kd = PITCH_DOWN_MIT_KD,
            .max_vel_deg_s = PITCH_DOWN_REF_MAX_VEL_DEG_S,
            .max_acc_deg_s2 = PITCH_DOWN_REF_MAX_ACC_DEG_S2,
            .wrap_enable = 0,
            .speed_planner_ratio = 1.0f,
        };
        AxisLimit_t pd_lim = {
            .enable = 1,
            .min_deg = 0.0f,
            .max_deg = 75.0f,
        };
        Axis_Init(&pitch_down_axis, &pd_phys, &pd_ctrl, &pd_lim);
    }
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
// 代码顺序改为：获取原始数据 → 共同数据计算(含导数) → 复位处理 → 模式切换 → yaw计算/测试计算 → pitch_up计算/测试计算 → pitch_down计算/测试计算 →输出
void GimbalTask()
{
    /********************************************************************** */
    /*************************** 获取原始数据 ****************************** */
    /********************************************************************** */
    static uint8_t last_reset_seq = 0;
    float now_s = DWT_GetTimeline_ms() * 0.001f;
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);

    /********************************************************************** */
    /************************ 共同数据计算(含导数) ************************* */
    /********************************************************************** */
    pitch_x_base = pitch_up_motor->measure.total_angle - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    while (pitch_x_base > 180.0f)
    {
        pitch_x_base -= 360.0f;
    }
    while (pitch_x_base < -180.0f)
    {
        pitch_x_base += 360.0f;
    }

    pitch_v_base = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE;
    pitch_v_base_lpf = 0.3f * pitch_v_base + 0.7f * pitch_v_base_lpf;
    pitch_up_ff_g = PITCH_UP_GRAVITY_FF * cosf(pitch_x_base * DEGREE_2_RAD);

    roll = dm_imu->IMU_Driver_Data.roll;

    pitch_down_ff_g = calculate_pitch_down_ff_g(
        pitch_down_motor->measure.position,
        pitch_up_motor->measure.total_angle);

    pitch_v_ref = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
    yaw_v_ref = gimbal_cmd_recv.yaw_ref_dot * RAD_2_DEGREE;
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
    pitch_v_ref_valid = isfinite(pitch_v_ref);
    yaw_v_ref_valid = isfinite(yaw_v_ref);

    float pitch_ref_speed_valid = pitch_v_ref_valid && fabsf(pitch_v_ref) > 0.01f;
    float yaw_ref_speed_valid = yaw_v_ref_valid && fabsf(yaw_v_ref) > 0.01f;

    pitch_v_ff = -gimba_IMU_data->Gyro[1] * RAD_2_DEGREE;
    yaw_v_ff = (gimba_IMU_data->Gyro[2] * RAD_2_DEGREE) + (yaw_ref_speed_valid ? yaw_v_ref : 0.0f);
    pitch_up_v_ff = pitch_ref_speed_valid ? pitch_v_ref : 0.0f;

    /********************************************************************** */
    /***************************** 复位处理 ******************************** */
    /********************************************************************** */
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

    if (yaw_motor->daemon->temp_count == 0 && pitch_down_motor->motor_daemon->temp_count == 0 && pitch_up_motor->motor_daemon->temp_count == 0)
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_DEAD;
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }

    /********************************************************************** */
    /***************************** 模式切换 ******************************** */
    /********************************************************************** */
    float pitch_up_joint_target_deg = pitch_up_motor->measure.total_angle;
    uint8_t pitch_up_enable_mit = 0;
    float pitch_down_joint_target_deg = pitch_down_motor->measure.position;
    uint8_t pitch_down_enable_mit = 0;
    float yaw_world_target_deg = yaw_motor->motor_controller.angle_PID.Measure;
    uint8_t yaw_enable_mit = 0;

    uint8_t pitch_control_enabled = gimbal_cmd_recv.pitch_control_enabled;

    switch (gimbal_cmd_recv.gimbal_mode)
    {
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        DMMotorStop(pitch_down_motor);
        DMMotorStop(pitch_up_motor);
        yaw_enable_mit = 0;
        pitch_down_enable_mit = 0;
        pitch_up_enable_mit = 0;
        break;
    case GIMBAL_GYRO_MODE:
        RSMotorEnable(yaw_motor);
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
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                    gimbal_cmd_recv.pitch_ref,
                    PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
                pitch_up_enable_mit = 1;
            }
            else
            {
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                    gimbal_cmd_recv.pitch_ref,
                    PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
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
    case GIMBAL_FREE_MODE:
        RSMotorEnable(yaw_motor);
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;
        yaw_enable_mit = 1;

        if (pitch_control_enabled)
        {
            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);

            pitch_down_joint_target_deg = gimbal_cmd_recv.pitch_down_ref;
            pitch_down_enable_mit = 1;

            pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(
                gimbal_cmd_recv.pitch_ref,
                PITCH_UP_MAP_WITH_PITCH_DOWN_REF ? pitch_down_joint_target_deg : pitch_down_motor->measure.position);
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

    /********************************************************************** */
    /****************************** yaw计算 ******************************** */
    /********************************************************************** */

    // float upper_pitch_dynamic_coupling = PITCH_DOWN_UPPER_VEL_COUPLING_FF_GAIN * pitch_v_base_lpf; // 上pitch耦合力矩，当前保持为0

    if (yaw_enable_mit)
    {
#if YAW_CALIBRATE == ON
#if YAW_CALIB_MODE == YAW_CALIB_MODE_VEL_SINE_TORQUE
        // === 速度正弦辨识 - 由目标速度解析得到目标加速度，再由轴模型计算力矩 ===
        static float yaw_vel_sine_start_s = 0.0f;
        static float yaw_vel_sine_pos_start_deg = 0.0f;
        if (yaw_vel_sine_start_s == 0.0f)
        {
            yaw_vel_sine_start_s = now_s;
            yaw_vel_sine_pos_start_deg = gimba_IMU_data->YawTotalAngle;
        }

        float t_local = now_s - yaw_vel_sine_start_s;
        float pos_ref_deg = yaw_vel_sine_pos_start_deg;
        float vel_ref_deg_s = 0.0f;
        float acc_ref_deg_s2 = 0.0f;
        float inst_freq_hz = 0.0f;

        if (t_local >= YAW_CALIB_START_DELAY_S)
        {
            float t_test = t_local - YAW_CALIB_START_DELAY_S;
            float omega = 2.0f * 3.14159265f * YAW_CALIB_VEL_SINE_FREQ_HZ;
            float phase = omega * t_test;
            inst_freq_hz = YAW_CALIB_VEL_SINE_FREQ_HZ;
            pos_ref_deg = yaw_vel_sine_pos_start_deg + (YAW_CALIB_VEL_SINE_AMP_DEG_S / omega) * (1.0f - cosf(phase));
            vel_ref_deg_s = YAW_CALIB_VEL_SINE_AMP_DEG_S * sinf(phase);
            acc_ref_deg_s2 = YAW_CALIB_VEL_SINE_AMP_DEG_S * omega * cosf(phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_SetReference(&yaw_axis, pos_ref_deg, vel_ref_deg_s, acc_ref_deg_s2);
        Axis_Update(&yaw_axis, now_s);
        if (yaw_axis.total_torque_nm > YAW_CALIB_OPEN_TORQUE_LIMIT_NM)
            yaw_axis.total_torque_nm = YAW_CALIB_OPEN_TORQUE_LIMIT_NM;
        else if (yaw_axis.total_torque_nm < -YAW_CALIB_OPEN_TORQUE_LIMIT_NM)
            yaw_axis.total_torque_nm = -YAW_CALIB_OPEN_TORQUE_LIMIT_NM;

        yaw_x_ref_dbg = vel_ref_deg_s;
        yaw_x_fb_dbg = yaw_axis.vel_fb_deg_s;
        calib_debug_acc_deg_s2 = acc_ref_deg_s2;
        calib_debug_torque_nm = yaw_axis.total_torque_nm;
#else
        // === 扫频辨识 - chirp 力矩 ===
        // 施加纯变频正弦力矩，关闭所有前馈和阻抗控制
        static float yaw_calib_sweep_start_s = 0.0f;
        static float yaw_calib_sweep_phase = 0.0f;
        static float yaw_calib_sweep_last_now = 0.0f;

        if (yaw_calib_sweep_start_s == 0.0f)
        {
            yaw_calib_sweep_start_s = now_s;
            yaw_calib_sweep_phase = 0.0f;
            yaw_calib_sweep_last_now = now_s;
        }

        float t_local = now_s - yaw_calib_sweep_start_s;
        float sweep_torque = 0.0f;
        float inst_freq_hz = 0.0f;

        // 延迟期间保持静止（零力矩）
        if (t_local < YAW_CALIB_START_DELAY_S)
        {
            sweep_torque = 0.0f;
            inst_freq_hz = 0.0f;
        }
        else
        {
            float t_sweep = t_local - YAW_CALIB_START_DELAY_S;
            if (t_sweep > YAW_CALIB_SWEEP_DURATION_S)
                t_sweep = YAW_CALIB_SWEEP_DURATION_S;

            inst_freq_hz = YAW_CALIB_SWEEP_FREQ_START_HZ + (YAW_CALIB_SWEEP_FREQ_END_HZ - YAW_CALIB_SWEEP_FREQ_START_HZ) * (t_sweep / YAW_CALIB_SWEEP_DURATION_S);

            float dt = now_s - yaw_calib_sweep_last_now;
            if (dt > 0.001f)
            {
                yaw_calib_sweep_phase += 2.0f * 3.14159265f * inst_freq_hz * dt;
                yaw_calib_sweep_last_now = now_s;
            }

            sweep_torque = YAW_CALIB_SWEEP_AMP_NM * sinf(yaw_calib_sweep_phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        // 直接设置输出，绕过Axis_Update的所有前馈计算
        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.friction_ff_nm = 0.0f;
        yaw_axis.inertia_ff_nm = 0.0f;
        yaw_axis.ff_torque_nm = 0.0f;
        yaw_axis.impedance_torque_nm = 0.0f;
        yaw_axis.total_torque_nm = sweep_torque; // 纯chirp力矩

        yaw_x_ref_dbg = yaw_axis.pos_fb_deg;
        yaw_x_fb_dbg = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        calib_debug_acc_deg_s2 = 0.0f;
        calib_debug_torque_nm = yaw_axis.total_torque_nm;

#endif
#elif YAW_MODIFY == ON
        // === 位置跟踪调参 - 正弦位置指令 ===
        static float yaw_tune_start_s = 0.0f;
        static float yaw_vel_lpf = 0.0f; // 速度低通滤波
        if (yaw_tune_start_s == 0.0f)
        {
            yaw_tune_start_s = now_s;
            yaw_vel_lpf = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        }

        float tune_t = now_s - yaw_tune_start_s;
        float omega = 2.0f * 3.14159265f * YAW_TUNE_FREQ_HZ;
        float tune_pos_ref = YAW_TUNE_AMPLITUDE_DEG * sinf(omega * tune_t);
        float tune_vel_ref = YAW_TUNE_AMPLITUDE_DEG * omega * cosf(omega * tune_t);
        float tune_acc_ref = -YAW_TUNE_AMPLITUDE_DEG * omega * omega * sinf(omega * tune_t);

        // 速度低通滤波 (alpha=0.2, fc~60Hz)
        float yaw_vel_raw = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_vel_lpf = YAW_VEL_ALPHA * yaw_vel_raw + (1.0f - YAW_VEL_ALPHA) * yaw_vel_lpf;

        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = yaw_vel_lpf;
        yaw_axis.extra_ff_nm = 0.0f;
        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_SetReference(&yaw_axis, tune_pos_ref, tune_vel_ref, tune_acc_ref);
        Axis_Update(&yaw_axis, now_s);

        yaw_x_ref_dbg = tune_vel_ref;                     // 设定速度 (°/s)
        yaw_x_fb_dbg = yaw_axis.vel_fb_deg_s;             // 实际速度 (°/s)
        calib_debug_acc_deg_s2 = tune_acc_ref;            // 设定加速度 (°/s²)
        calib_debug_torque_nm = yaw_axis.total_torque_nm; // 输出力矩 (Nm)

#else // 正常控制
        yaw_axis.pos_fb_deg = gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
        yaw_world_target_deg = gimbal_cmd_recv.yaw_ref;

        uint8_t yaw_direct_derivative_mode =
            ((gimbal_cmd_recv.manual_direct_ref_derivatives && yaw_v_ref_valid) ? 1u : 0u);
        float vel_ref = yaw_direct_derivative_mode ? yaw_v_ref
                                                   : (yaw_ref_speed_valid ? yaw_v_ref : NAN);

        Axis_SetReference(&yaw_axis, yaw_world_target_deg,
                          vel_ref, yaw_ref_ddot_deg_s2);

        // 动摩擦前馈（仅在正常控制模式下启用）
        float yaw_extra_friction = 0.0f;
        if (!yaw_ref_speed_valid && fabsf(yaw_v_ff) > 0.01f)
        {
            yaw_extra_friction = (yaw_v_ff > 0.0f) ? YAW_DYNAMIC_FRICTION_FEEDFORWARD : -YAW_DYNAMIC_FRICTION_FEEDFORWARD;
        }
        yaw_axis.extra_ff_nm = yaw_extra_friction;

        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
        Axis_Update(&yaw_axis, now_s);

        yaw_x_ref_dbg = yaw_world_target_deg;
        yaw_x_fb_dbg = yaw_axis.pos_fb_deg;
#endif
        // === 极性验证测试：覆盖所有影响CAN发送的量，施加固定力矩 ===
        // 关闭阻抗控制，清零前馈，仅施加测试力矩
        // yaw_axis.impedance_torque_nm = 0.0f; // 清零阻抗力矩
        // yaw_axis.ff_torque_nm = 0.0f;        // 清零前馈力矩
        // yaw_axis.total_torque_nm = 0.1f;     // 施加0.1Nm正力矩测试
        // 确定了，发送+0.1nm，云台逆时针转动
        // 手动逆时针转动云台发生如下变化：
        // 1. yaw_motor.measure.position减小（0-360）
        // 2. yaw_motor.measure.total_angle始终为0
        // 3. gimba_IMU_data.YawTotalAngle增大（无范围）
    }

    /********************************************************************** */
    /******************** pitch_up计算/测试计算 **************************** */
    /********************************************************************** */

    if (pitch_up_enable_mit)
    {
#if PITCH_UP_CALIBRATE == ON
#if PITCH_UP_CALIB_STEP == 1
        // === Step 1: 重力标定 - 固定小力矩 ===
        // 关闭重力前馈，施加固定测试力矩。若 PITCH_UP_GRAVITY_FF * cos(pitch_x_base) 正确抵消重力，
        // 则云台静止（或极缓慢漂移）；否则匀速转动。用户据此调整宏。
        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.control.mit_kp = 0.0f;
        pitch_up_axis.control.mit_kd = 0.0f; // 微弱阻尼
        Axis_SetReference(&pitch_up_axis, pitch_up_axis.pos_fb_deg, NAN, 0.0f);
        pitch_up_axis.extra_ff_nm = (float)PITCH_UP_CALIB_TORQUE_TEST_NM;
        Axis_Update(&pitch_up_axis, now_s);
#elif PITCH_UP_CALIB_STEP == 2
        // === Step 2: 扫频辨识 - chirp 力矩 ===
        // 重力前馈保持，叠加变频正弦力矩。PC端记录响应做频响分析，辨识惯量/摩擦。
        static float calib_sweep_start_s = 0.0f;
        static float calib_sweep_phase = 0.0f;
        static float calib_sweep_last_now = 0.0f;

        if (calib_sweep_start_s == 0.0f)
        {
            calib_sweep_start_s = now_s;
            calib_sweep_phase = 0.0f;
            calib_sweep_last_now = now_s;
        }

        float t_local = now_s - calib_sweep_start_s;
        float sweep_torque = 0.0f;
        float inst_freq_hz = 0.0f;

        if (t_local >= PITCH_UP_CALIB_START_DELAY_S)
        {
            float t_sweep = t_local - PITCH_UP_CALIB_START_DELAY_S;
            if (t_sweep > PITCH_UP_CALIB_SWEEP_DURATION_S)
                t_sweep = PITCH_UP_CALIB_SWEEP_DURATION_S;

            inst_freq_hz = PITCH_UP_CALIB_SWEEP_FREQ_START_HZ + (PITCH_UP_CALIB_SWEEP_FREQ_END_HZ - PITCH_UP_CALIB_SWEEP_FREQ_START_HZ) * (t_sweep / PITCH_UP_CALIB_SWEEP_DURATION_S);

            float dt = now_s - calib_sweep_last_now;
            if (dt > 0.001f)
            {
                calib_sweep_phase += 2.0f * 3.14159265f * inst_freq_hz * dt;
                calib_sweep_last_now = now_s;
            }

            sweep_torque = PITCH_UP_CALIB_SWEEP_AMP_NM * sinf(calib_sweep_phase);
        }
        calib_debug_freq_hz = inst_freq_hz;

        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.control.mit_kp = 0.0f;
        pitch_up_axis.control.mit_kd = 0.0f;
        Axis_SetReference(&pitch_up_axis, pitch_up_axis.pos_fb_deg, NAN, 0.0f);
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g + sweep_torque;
        Axis_Update(&pitch_up_axis, now_s);
#endif
#elif PITCH_UP_MODIFY == ON
        // === Step 3: 位置跟踪调参 - 正弦位置指令 ===
        // 生成正弦位置参考，求导得速度/加速度前馈。先调 Kd（阻尼），再调 Kp（刚度）。
        static float tune_start_s = 0.0f;
        if (tune_start_s == 0.0f)
            tune_start_s = now_s;

        float tune_t = now_s - tune_start_s;
        float omega = 2.0f * 3.14159265f * PITCH_UP_TUNE_FREQ_HZ;
        float tune_pos_ref = PITCH_UP_TUNE_AMPLITUDE_DEG * sinf(omega * tune_t);
        float tune_vel_ref = PITCH_UP_TUNE_AMPLITUDE_DEG * omega * cosf(omega * tune_t);
        float tune_acc_ref = -PITCH_UP_TUNE_AMPLITUDE_DEG * omega * omega * sinf(omega * tune_t);

        pitch_up_axis.pos_fb_deg = pitch_x_base; // 使用base-relative位置反馈
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g;
        pitch_up_axis.control.mit_kp = PITCH_UP_MIT_KP;
        pitch_up_axis.control.mit_kd = PITCH_UP_MIT_KD;
        Axis_SetReference(&pitch_up_axis, tune_pos_ref, tune_vel_ref, tune_acc_ref);
        Axis_Update(&pitch_up_axis, now_s);
#else // 正常控制
        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_v_base_lpf;
        pitch_up_axis.extra_ff_nm = pitch_up_ff_g;

        uint8_t direct_mode = (gimbal_cmd_recv.manual_direct_ref_derivatives && pitch_v_ref_valid);
        float vel_ref = direct_mode ? pitch_v_ref
                                    : (pitch_ref_speed_valid ? pitch_v_ref : NAN);

        Axis_SetReference(&pitch_up_axis, pitch_up_joint_target_deg,
                          vel_ref, pitch_ref_ddot_deg_s2);

        pitch_up_axis.control.mit_kp = PITCH_UP_MIT_KP;
        pitch_up_axis.control.mit_kd = PITCH_UP_MIT_KD;
        Axis_Update(&pitch_up_axis, now_s);
#endif
    }

    /********************************************************************** */
    /******************* pitch_down计算/测试计算 *************************** */
    /********************************************************************** */
    if (pitch_down_enable_mit)
    {
        pitch_down_axis.pos_fb_deg = pitch_down_motor->measure.position;
        pitch_down_axis.vel_fb_deg_s = pitch_down_motor->measure.velocity;

        if (!isfinite(pitch_down_joint_target_deg))
            pitch_down_joint_target_deg = pitch_down_motor->measure.position;
        if (pitch_down_joint_target_deg > pitch_down_motor->pos_limit_max)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_max;
        if (pitch_down_joint_target_deg < pitch_down_motor->pos_limit_min)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_min;

        // --- 速度规划：关于位置误差的分段线性函数 ---
        //   |err| > DECEL_START(15°) : vel_ref = sign(err) * MAX_VEL(240°/s)    巡航
        //   2° < |err| ≤ 15°        : vel_ref = 线性斜坡 MAX_VEL → 0           减速
        //   |err| ≤ 2°              : vel_ref = 0                               死区
        float pd_err = pitch_down_joint_target_deg - pitch_down_axis.pos_fb_deg;
        float pd_abs_err = fabsf(pd_err);
        float pd_vel_ref = 0.0f;
        if (pd_abs_err > PITCH_DOWN_DEADBAND_DEG)
        {
            float ratio = (pd_abs_err - PITCH_DOWN_DEADBAND_DEG) / (PITCH_DOWN_DECEL_START_DEG - PITCH_DOWN_DEADBAND_DEG);
            if (ratio > 1.0f)
                ratio = 1.0f;
            pd_vel_ref = (pd_err > 0.0f ? 1.0f : -1.0f) * PITCH_DOWN_REF_MAX_VEL_DEG_S * ratio;
        }

        // 维持直立偏置 + 上pitch反应力矩前馈（反作用力补偿）
        // 过洞模式关闭前馈
        if (gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
        {
            pitch_down_axis.extra_ff_nm = 0.0f;
        }
        else
        {
            // 单向耦合：仅当上pitch输出负力矩时（向下压），下pitch需要补偿
            float pitch_up_coupling = pitch_up_axis.total_torque_nm;
            if (pitch_up_coupling > 0.0f)
                pitch_up_coupling = 0.0f; // 单向：只取负值
            pitch_down_axis.extra_ff_nm = PITCH_DOWN_UPHOLD_TORQUE_NM - PITCH_DOWN_PITCH_UP_TORQUE_COUPLING_GAIN * pitch_up_axis.total_torque_nm - PITCH_DOWN_UPPER_ONE_DIR_GAIN * pitch_up_coupling;
        }

        // vel_ref 为有限值，绕过 Axis 的时间基速度规划器
        Axis_SetReference(&pitch_down_axis, pitch_down_joint_target_deg, pd_vel_ref, 0.0f);

        pitch_down_axis.control.mit_kp = PITCH_DOWN_MIT_KP;
        pitch_down_axis.control.mit_kd = PITCH_DOWN_MIT_KD;
        Axis_Update(&pitch_down_axis, now_s);
    }
    else
    {
        pitch_down_axis.extra_ff_nm = 0.0f;
    }

    /********************************************************************** */
    /******************************** 输出 ********************************* */
    /********************************************************************** */
    // === 发送给视觉 ===
    VisionSetAltitude(gimba_IMU_data->Yaw, pitch_x_base,
                      roll, pitch_down_motor->measure.position);
    VisionSetGimbalSpeed(pitch_v_base / RAD_2_DEGREE, gimba_IMU_data->Gyro[2], gimba_IMU_data->Gyro[0]);

    // === 发送给底盘 ===
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.yaw_single_angle = yaw_motor->measure.position;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.total_angle;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    gimbal_feedback_data.pitch_base_relative_angle = pitch_x_base;
    gimbal_feedback_data.roll = roll;
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    // === 发送给电机setref ===
    // yaw
    if (yaw_enable_mit)
    {
        // 临时安全策略: yaw保持使能但不输出力矩, 避免当前控制逻辑导致疯转。
        RSMotorSetRef(yaw_motor, 0.0f);
    }

    // pitch_up
    if (pitch_up_enable_mit)
    {
#if PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
        // 标定/调参模式自动使能输出（阻抗+前馈，有效力矩 = impedance + ff）
        DMMotorSetRef(pitch_up_motor, pitch_up_axis.impedance_torque_nm);
#else
        DMMotorSetRef(pitch_up_motor, pitch_up_axis.impedance_torque_nm);
#endif
    }

    // pitch_down
    if (pitch_down_enable_mit)
    {
        float pitch_down_cmd = pitch_down_axis.total_torque_nm;
        if (!isfinite(pitch_down_cmd))
            pitch_down_cmd = 0.0f;
        DMMotorSetRef(pitch_down_motor, PITCH_DOWN_TORQUE_DIR * pitch_down_cmd);
        // DMMotorSetRef(pitch_down_motor, 0.001); // 测试了，当前输出正的电流值，云台向上
    }
    else
    {
        DMMotorSetRef(pitch_down_motor, 0.0f);
    }

    // === 调试输出及其他处理 ===
    float dbg_floats[12] = {0};
    {
#if YAW_CALIBRATE == ON
#if YAW_CALIB_MODE == YAW_CALIB_MODE_VEL_SINE_TORQUE
        dbg_floats[0] = yaw_x_ref_dbg;          // 设定速度 (°/s)
        dbg_floats[1] = yaw_x_fb_dbg;           // 实际速度 (°/s)
        dbg_floats[2] = calib_debug_acc_deg_s2; // 设定加速度 (°/s²)
        dbg_floats[3] = calib_debug_torque_nm;  // 输出力矩 (Nm)
        dbg_floats[4] = DWT_GetTimeline_ms();   // 时间戳 (ms)
#else
        dbg_floats[0] = yaw_axis.pos_fb_deg;      // 位置响应 (°)
        dbg_floats[1] = yaw_axis.vel_fb_deg_s;    // 速度响应 (°/s)
        dbg_floats[2] = yaw_axis.total_torque_nm; // 总输出力矩 (Nm)
        dbg_floats[3] = calib_debug_freq_hz;      // 当前扫频频率 (Hz)
        dbg_floats[4] = DWT_GetTimeline_ms();     // 时间戳 (ms)
#endif
#elif YAW_MODIFY == ON
        dbg_floats[0] = yaw_x_ref_dbg;          // 设定速度 (°/s)
        dbg_floats[1] = yaw_x_fb_dbg;           // 实际速度 (°/s)
        dbg_floats[2] = calib_debug_acc_deg_s2; // 设定加速度 (°/s²)
        dbg_floats[3] = calib_debug_torque_nm;  // 输出力矩 (Nm)
        dbg_floats[4] = DWT_GetTimeline_ms();   // 时间戳 (ms)
#elif PITCH_UP_CALIBRATE == ON
#if PITCH_UP_CALIB_STEP == 1
        dbg_floats[0] = pitch_x_base;                  // 平衡位置
        dbg_floats[1] = pitch_v_base_lpf;              // 速度（静止应为0）
        dbg_floats[2] = PITCH_UP_CALIB_TORQUE_TEST_NM; // 施加测试力矩
        dbg_floats[3] = pitch_up_axis.total_torque_nm; // 总输出力矩
#elif PITCH_UP_CALIB_STEP == 2
        dbg_floats[0] = pitch_x_base;                              // 位置响应
        dbg_floats[1] = pitch_v_base_lpf;                          // 速度响应
        dbg_floats[2] = pitch_up_axis.extra_ff_nm - pitch_up_ff_g; // chirp输入力矩
        dbg_floats[3] = pitch_up_axis.total_torque_nm;             // 总输出力矩
        dbg_floats[4] = calib_debug_freq_hz;                       // 当前扫频频率 (Hz)
#endif
#elif PITCH_UP_MODIFY == ON
        dbg_floats[0] = pitch_up_axis.pos_ref_deg;   // 设定位置
        dbg_floats[1] = pitch_x_base;                // 实际位置
        dbg_floats[2] = pitch_up_axis.vel_ref_deg_s; // 设定速度
        dbg_floats[3] = pitch_v_base_lpf;            // 实际速度
#else
        dbg_floats[0] = yaw_x_ref_dbg;            // 设定位置 (°)
        dbg_floats[1] = yaw_x_fb_dbg;             // 实际位置 (°)
        dbg_floats[2] = yaw_axis.vel_ref_deg_s;   // 设定速度 (°/s)
        dbg_floats[3] = yaw_axis.vel_fb_deg_s;    // 实际速度 (°/s)
        dbg_floats[4] = yaw_axis.total_torque_nm; // 总输出力矩 (Nm)
#endif
    }
#if YAW_CALIBRATE == ON || YAW_MODIFY == ON || PITCH_UP_CALIBRATE == ON || PITCH_UP_MODIFY == ON
    DebugUart6_SetFloats(dbg_floats, 5);
#else
    DebugUart6_SetFloats(dbg_floats, 12);
#endif
    static uint32_t last_debug_uart6_ms = 0U;
    uint32_t now_ms = DWT_GetTimeline_ms();
    uint16_t debug_period_ms = DebugUart6_GetPeriodMs();
    if (debug_period_ms == 0U || (uint32_t)(now_ms - last_debug_uart6_ms) >= debug_period_ms)
    {
        last_debug_uart6_ms = now_ms;
        DebugUart6_SendOnce();
    }
}
