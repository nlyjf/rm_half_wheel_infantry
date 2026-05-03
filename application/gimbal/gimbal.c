#include "gimbal.h"
#include "robot_def.h"
#include "rs_motor.h"
#include "dmmotor.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "message_center.h"
#include "general_def.h"
#include "bmi088.h"
#include "vision.h"
#include "DM_IMU.h"
#include "bsp_dwt.h"
#include "debug_uart6.h" // 引入 UART6 上位机发送支持
#include "math.h"        // 正弦测试需要 sinf/cosf
#include "sys_id.h"      // 系统辨识扫频接口
#include "mit_controller.h"
#include <string.h>
#include "FreeRTOS.h" // FreeRTOS 任务接口
#include "task.h"     // 任务时间基准
#include "axis.h"

/********************************************************************** */
/***************************** 外部原始数据 **************************** */
/********************************************************************** */
// 实例结构体
static attitude_t *gimba_IMU_data;        // 云台IMU数据
static DM_IMU_Instance_s *dm_imu;         // DM系列IMU实例（外部IMU）
static BMI088Instance *bmi088;            // 云台BMI088 IMU实例（板载IMU）
static RSMotorInstance *yaw_motor;        // yaw轴电机
static DMMotorInstance *pitch_down_motor; // 下pitch电机
static DMMotorInstance *pitch_up_motor;   // 上pitch电机
// 发布接收和对应信息
static Publisher_t *gimbal_pub;                     // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                    // cmd控制消息订阅者
static Subscriber_t *chassis_feedback_sub;          // 底盘状态数据订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data;   // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;           // 来自cmd的控制信息
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘反馈数据（用于视觉坐标变换）
// 轴变量？？？
static Axis_t yaw_axis, pitch_up_axis, pitch_down_axis;
/********************************************************************** */
/******************************* 中间变量 ****************************** */
/********************************************************************** */
// 说明:
// gimbal_cmd_recv.yaw_ref* 采用世界系yaw语义
// gimbal_cmd_recv.pitch_ref* 采用相对云台基座的pitch语义
// 发给视觉的裸 pitch / pitch_vel 也统一为相对云台基座的pitch语义
float pitch_base_relative_angle_deg;                  // 相对云台基座的pitch角度测量值 (°)，编码器反解
float pitch_base_relative_gyro_deg_s;                 // 相对云台基座的pitch角速度测量值 (°/s)，DM IMU
static float pitch_down_gravity_feedforward;          // 用于存储下pitch重力补偿前馈值
static float pitch_up_gravity_feedforward;            // 用于存储上pitch重力补偿前馈值
static float vision_pitch_base_relative_deg;          // 当前发送给视觉的总体 pitch（上pitch相对云台基座）
static float vision_roll;                             // 当前发送给视觉的roll角度
static float gimbal_base_relative_pitch_meas;         // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)
static float yaw_ref;                                 // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)
static float yaw_measure;                             // yaw PID调试变量
static float yaw_pout;                                // yaw PID调试变量
static float yaw_dout;                                // yaw PID调试变量
static float yaw_out;                                 // yaw PID调试变量
static float pitch_base_relative_ref_dbg;             // pitch参考调试变量
static float pitch_base_relative_measure_dbg;         // pitch测量调试变量
static float pitch_base_relative_pout_dbg;            // pitch PID调试变量
static float pitch_base_relative_dout_dbg;            // pitch PID调试变量
static float pitch_base_relative_out_dbg;             // pitch PID调试变量
static float yaw_target_pos_dbg_deg;                  // yaw目标位置调试变量 (°)
static float yaw_angle_feedback_dbg_deg;              // yaw角度反馈调试变量 (°，已校正极性)
static float pitch_base_relative_gyro_filtered_deg_s; // 相对基座pitch角速度一阶低通滤波值 (°/s)
static uint8_t hole_passing_ready = 0;                // 过洞模式完成标志
static float pitch_base_relative_gyro_feedforward;    // pitch速度前馈，前者对应相对云台基座pitch
static float yaw_gy_feedforward;                      // yaw速度前馈，前者对应相对云台基座pitch
static float pitch_up_feedforward;                    // 上pitch速度前馈（由pitch_ref_dot提供）
// feedforward computed inside Axis_t now
static uint8_t use_direct_pitch_ref_derivatives; // 上pitch是否优先直接使用 cmd 整形后的 pitch_ref_dot 作为目标速度
static uint8_t use_direct_yaw_ref_derivatives;   // yaw是否优先直接使用 cmd 整形后的 yaw_ref_dot 作为目标速度
static float pitch_ref_dot_deg_s;                // pitch参考速度解包 (°/s)，来自cmd整形后的pitch_ref_dot
static float yaw_ref_dot_deg_s;                  // yaw参考速度解包 (°/s)，两轴拆分判断避免手动pitch震荡时同时影响yaw策略
/********************************************************************** */
/******************************* 测试数据 ****************************** */
/********************************************************************** */
static float sine_value;                    // 正弦测试瞬时值 sin(phase)
static float now_ms;                        // 当前时间戳 (ms)，DWT计时
static float yaw_test_center_deg;           // yaw本地正弦测试中心角度 (°)
static uint8_t yaw_test_center_initialized; // yaw测试中心是否已初始化
static uint8_t yaw_local_sine_test_active;  // yaw本地多profile正弦测试是否激活
static uint8_t yaw_sine_test_profile_index; // yaw正弦测试当前profile索引
static float yaw_1hz_test_start_s;          // yaw 1Hz测试启动时刻 (s)
static uint8_t yaw_1hz_test_active;         // yaw 1Hz测试是否激活
static float yaw_1hz_test_center_deg;       // yaw 1Hz测试中心角度 (°)
static float yaw_sine_test_profile_start_s; // yaw正弦测试当前profile启动时刻 (s)
static float yaw_sweep_vel_ref_dps;         // yaw扫频模式瞬时速度参考 (°/s)，供debug输出
static uint8_t pitch_2hz_test_active;       // pitch 2Hz测试是否激活
static float pitch_2hz_test_start_s;        // pitch 2Hz测试启动时刻 (s)
static float pitch_2hz_test_center_deg;     // pitch 2Hz测试中心角度 (°)
/********************************************************************** */
/**************************** 实际数据宏定义 *************************** */
/********************************************************************** */
// yaw
#define YAW_TARGET_SPEED_PLANNER_RATIO 1.0f            // yaw速度规划器输出比例系数
#define YAW_MIT_KP 0.05f                               // yaw MIT阻抗控制位置增益 K
#define YAW_MIT_KD 0.02f                               // yaw MIT阻抗控制速度增益 Kd
#define YAW_IDENTIFIED_INERTIA 0.006f                  // yaw轴辨识转动惯量 (kg·m²)
#define YAW_DYNAMIC_FRICTION_FEEDFORWARD 0.059f        // yaw动摩擦前馈力矩 (Nm)
#define YAW_STATIC_FRICTION_KICK 0.059f                // yaw静摩擦突破冲击力矩 (Nm)
#define YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S 2.0f // yaw静摩擦判定实际速度阈值 (°/s)
#define YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S 8.0f   // yaw静摩擦判定参考速度阈值 (°/s)
#define YAW_STATIC_FRICTION_KICK_DURATION_S 0.06f      // yaw静摩擦冲击持续时间 (s)
#define YAW_STATIC_FRICTION_STUCK_CONFIRM_S 0.03f      // yaw卡滞确认时间 (s)
#define YAW_STATIC_FRICTION_RETRY_COOLDOWN_S 0.12f     // yaw静摩擦重试冷却时间 (s)
#ifndef YAW_FRICTION_FEEDFORWARD
#define YAW_FRICTION_FEEDFORWARD 0.0f // yaw摩擦前馈默认 (Nm)，外部可覆盖
#endif
// 上pitch
#define PITCH_UP_GRAVITY_FF 0.8850f // 上pitch重力补偿系数 (Nm)，扫频标定值
#define PITCH_COULOMB_FF 0.02f      // 上pitch库仑摩擦前馈 (Nm)，扫频分析显示<0.01，留小值补偿
#define PITCH_VISCOUS_FF 0.02f      // 上pitch粘性摩擦前馈 (Nm/(rad/s))
#define PITCH_FF_SCALE 1.00f        // 惯性前馈比例，0.0~1.0
#define PITCH_UP_MIT_KP 0.05f       // 正常模式（非测试）pitch MIT位置增益 Kp
#define PITCH_UP_MIT_KD 0.025f      // 正常模式（非测试）pitch MIT速度增益 Kd

#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg) // base-relative pitch零偏 (°)，来自cmd标定
// 下pitchF
#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f           // 下pitch自身重力前馈力矩 (Nm)
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f // 下pitch承载上装配体总重力前馈力矩 (Nm)
#define PITCH_DOWN_REF_MAX_VEL_DEG_S 240.0f       // 下pitch参考最大速度 (°/s)
#define PITCH_DOWN_REF_MAX_ACC_DEG_S2 1200.0f     // 下pitch参考最大加速度 (°/s²)
/********************************************************************** */
/****************************** 测试宏定义 ***************************** */
/********************************************************************** */
#define YAW_LOCAL_SINE_TEST_ENABLE 0                // 本地yaw多profile正弦扫频测试使能 (当前禁用，改用1Hz kd测试)
#define YAW_LOCAL_SINE_TEST_CYCLES_PER_PROFILE 3.0f // 每个profile扫频的正弦周期数
// === Yaw 位置轨迹扫频（轨迹跟踪测试） ===
// SysId 输出作为位置参考: pos_ref = A*sin(2*pi*f(t)*t)
// 解析法求导得 vel_ref, acc_ref（避免数值求导噪声）
// tau_ff = J * acc_ref, kp=kd=0 纯前馈控制
// 对比 vel_ref 与 IMU 实际速度评估跟踪效果
// 幅值 0.04 rad (~2.3deg): 5Hz tau~0.24Nm, ~27Hz 饱和到 +-5.5Nm
#define YAW_TORQUE_SWEEP_ENABLE 0    // yaw位置轨迹扫频使能 (当前禁用，改用1Hz kd测试)
#define YAW_SWEEP_POS_AMP_RAD 0.04f  // yaw扫频位置正弦幅值 (rad)，约2.3°
#define YAW_SWEEP_FREQ_START_HZ 1.0f // yaw扫频起始频率 (Hz)
#define YAW_SWEEP_FREQ_END_HZ 80.0f  // yaw扫频终止频率 (Hz)
#define YAW_SWEEP_DURATION_S 60.0f   // yaw扫频持续时间 (s)
// === Yaw 1Hz fixed sine + kd test ===
#define YAW_1HZ_KD_TEST_ENABLE 0 // yaw 1Hz正弦+KD测试使能 (当前禁用)
#define YAW_1HZ_KD_AMP_DEG 5.0f  // yaw 1Hz测试正弦振幅 (°)
#define YAW_1HZ_KD_FREQ_HZ 1.0f  // yaw 1Hz测试频率 (Hz)
#define YAW_1HZ_KD_MIT_KP 0.05f  // yaw 1Hz测试MIT位置增益 Kp
#define YAW_1HZ_KD_MIT_KD 0.02f  // yaw 1Hz测试MIT速度增益 Kd
// === Pitch 2Hz sine + kd test ===
#define PITCH_2HZ_KD_TEST_ENABLE 0 // pitch 2Hz正弦+KD测试使能 (当前禁用)
#define PITCH_2HZ_KD_AMP_DEG 8.0f  // pitch 2Hz测试正弦振幅 (°)
#define PITCH_2HZ_KD_FREQ_HZ 2.0f  // pitch 2Hz测试频率 (Hz)
#define PITCH_2HZ_KD_MIT_KP 0.024f // pitch 2Hz测试MIT位置增益 Kp
#define PITCH_2HZ_KD_MIT_KD 0.025f // pitch 2Hz测试MIT速度增益 Kd
// === Pitch Up 扭矩扫频（惯量/摩擦辨识） ===
// 在重力补偿基础上叠加变频正弦扭矩, SysId 输出 = excitation + gravity_comp
#define PITCH_UP_SWEEP_ENABLE 0           // 上pitch扭矩扫频使能 (当前禁用)
#define PITCH_UP_SWEEP_AMP_NM 0.40f       // 上pitch扫频激励幅值 (Nm)
#define PITCH_UP_SWEEP_FREQ_START_HZ 1.0f // 上pitch扫频起始频率 (Hz)
#define PITCH_UP_SWEEP_FREQ_END_HZ 20.0f  // 上pitch扫频终止频率 (Hz)
#define PITCH_UP_SWEEP_DURATION_S 30.0f   // 上pitch扫频持续时间 (s)

static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg);

typedef struct
{
    float amplitude_deg;
    float frequency_hz;
} YawSineTestProfile_s;

// 辅助函数: 运动学逆解 (IK)
static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg)
{
    // 这里使用的是 base-relative pitch 坐标定义：
    // gimbal_base_relative_pitch_meas = pitch_up_joint - pitch_down_joint - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - zero_offset
    // 因此若希望 pitch_ref 与 gimbal_base_relative_pitch_meas 处于同一坐标系，则：
    // pitch_up_joint_target = pitch_ref + pitch_down_joint + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + zero_offset
    return pitch_ref_deg + pitch_down_joint_deg + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
}

static float calculate_pitch_down_gravity_feedforward(float lower_joint_deg, float upper_joint_deg)
{
    float lower_joint_rad = lower_joint_deg * DEGREE_2_RAD;
    float upper_joint_absolute_rad = (lower_joint_deg + upper_joint_deg - 180.0f) * DEGREE_2_RAD;

    float lower_link_gravity = PITCH_DOWN_SELF_GRAVITY_FF * cosf(lower_joint_rad);
    float upper_assembly_gravity = PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF * cosf(upper_joint_absolute_rad);

    return lower_link_gravity + upper_assembly_gravity;
}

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
        .controller_param_init_config = {
            // .angle_PID = {
            //     .Kp = 15,  //15
            //     .Ki = 50,   //0
            //     .Kd = 0.01,  //0.01
            //     .DeadBand = 0.01,
            //     .CoefA = 10,
            //     .CoefB = 1,
            //     // .Output_LPF_RC = 1/1000.0f/(2*3.1416f), // 一阶低通滤波，截止频率1000Hz
            //     .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 100,
            //     .MaxOut = 700,
            // },
            // .speed_PID = {
            //     .Kp = 0.03,  // 0.05  0.03
            //     .Ki = 0, //
            //     .Kd = 0, //0.00001
            //     .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 5.5,
            //     .MaxOut = 2,//5.5 3 降低yaw速度环输出上限,为了防止yaw老是堵转过流
            // },
            // .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,//c板yaw逆时针为正//&gimbal_cmd_recv.yaw_total_angle
            // // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            // .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //c板yaw角速度单位为rad/s
            // .speed_feedforward_ptr = &yaw_gy_feedforward,
            // .current_feedforward_ptr = &yaw_torque_feedforward,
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
        .controller_param_init_config = {
            // .angle_PID = {
            //     .Kp = 25,   //16      50
            //     .Ki = 0,    //0       0
            //     .Kd = 0.05,  //0.05   0.05
            //     .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 100,
            //     .MaxOut = 300,
            // },
            // .speed_PID = {
            //     .Kp = 0.025,   //0.02
            //     .Ki = 0,       //0
            //     .Kd = 0.00005,       //0.00005
            //     .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 2,
            //     .MaxOut = 6,
            // },
            // // .other_angle_feedback_ptr = &pitch_re,//&gimba_IMU_data->Pitch,//&pitch_re,
            // // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            // // .other_speed_feedback_ptr =&gy_re,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            // .current_feedforward_ptr = &pitch_down_gravity_feedforward, // 重力补偿前馈
            // .speed_feedforward_ptr = &pitch_base_relative_gyro_feedforward,//补偿小陀螺时相对云台基座pitch漂移现象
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
            // .angle_PID = {
            //     .Kp = 40,    //5          50   20
            //     .Ki = 10,     //10          0
            //     .Kd = 0.05, //0.15 0.01   0.05
            //     .DeadBand = 0.01,
            //     .CoefA = 10.0f,
            //     .CoefB = 1.0f,
            //     .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 100,
            //     .MaxOut = 300,
            // },
            // .speed_PID = {
            //     .Kp = 0.02,   // 0.03  0.02
            //     .Ki = 0,      // 0
            //     .Kd = 0,      // 0
            //     .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
            //     .IntegralLimit = 2,
            //     .MaxOut = 6,
            // },
            // .other_angle_feedback_ptr = &pitch_base_relative_angle_deg,//&gimba_IMU_data->Pitch,//&pitch_re,
            .other_speed_feedback_ptr = &pitch_base_relative_gyro_deg_s, //(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_axis.ff_torque_nm,      // 轴模块计算的总前馈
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

    // 初始化上位机发送支持 (2个float，发送无接收)
    DebugUart6_Init(4, 2, 0);

    // pitch_down_motor->pos_limit_enable = 1;
    pitch_down_motor->pos_limit_min = 0.0f;  // 下限,单位度    机械限位0度
    pitch_down_motor->pos_limit_max = 75.0f; // 上限,单位度   机械限位80度
    // 按用户要求：取消上pitch关节的本地目标角限位，保留下pitch机械保护。
    // pitch_up_motor->pos_limit_enable = 1;
    // pitch_up_motor->pos_limit_min = -10.0f;
    // pitch_up_motor->pos_limit_max = 90.0f;

    // === 初始化 pitch up 扭矩扫频（sys_id） ===
    {
        SysId_Config_t sys_cfg = {
            .start_freq = PITCH_UP_SWEEP_FREQ_START_HZ,
            .end_freq = PITCH_UP_SWEEP_FREQ_END_HZ,
            .amplitude = PITCH_UP_SWEEP_AMP_NM,
            .duration = PITCH_UP_SWEEP_DURATION_S,
            .sample_rate = 500.0f,
            .max_angle = 90.0f * DEGREE_2_RAD,
            .min_angle = -60.0f * DEGREE_2_RAD,
            .start_angle = 0.0f,
        };
        SysId_Init(&sys_cfg);
    }

    // vision_to_init();
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_feedback_sub = SubRegister("chassis_feedback", sizeof(Chassis_Upload_Data_s)); // 订阅底盘状态数据

    // === 初始化轴模块 ===
    {
        // Yaw轴: IMU反馈, 动摩擦+静摩擦突破, 环绕使能
        AxisPhysics_t yaw_phys = {
            .inertia_kgm2 = YAW_IDENTIFIED_INERTIA,
            .ff_scale = 0.0f,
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
            .mit_kp = 0.001f,
            .mit_kd = 0.001f,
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
void GimbalTask()
{
    /********************************************************************** */
    /***************************** 获取所有数据 **************************** */
    /********************************************************************** */
    /********************************************************************** */
    /***************************** 计算yaw **************************** */
    /********************************************************************** */
    /********************************************************************** */
    /***************************** 计算上pitch **************************** */
    /********************************************************************** */
    /********************************************************************** */
    /***************************** 发送给视觉 **************************** */
    /********************************************************************** */
    /********************************************************************** */
    /***************************** 发送给底盘 **************************** */
    /********************************************************************** */
    /********************************************************************** */
    /***************************** 发送给xx **************************** */
    /********************************************************************** */

    static uint8_t last_reset_seq = 0;
    now_ms = DWT_GetTimeline_ms();
    float now_s = now_ms * 0.001f;
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // 获取底盘上报数据，主要用于视觉模式下的坐标变换
    SubGetMessage(chassis_feedback_sub, &chassis_feedback_data);
#if !YAW_TORQUE_SWEEP_ENABLE
    // ApplyYawLocalSineTest();
#endif

#if YAW_1HZ_KD_TEST_ENABLE
    {
        uint8_t in_test_mode = (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
                                gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE);
        if (!in_test_mode)
        {
            yaw_1hz_test_active = 0;
            yaw_1hz_test_start_s = 0.0f;
        }
        else
        {
            if (!yaw_1hz_test_active)
            {
                yaw_1hz_test_center_deg = gimba_IMU_data->YawTotalAngle;
                yaw_1hz_test_start_s = now_ms * 0.001f;
                yaw_1hz_test_active = 1;
            }

            float t = now_ms * 0.001f - yaw_1hz_test_start_s;
            float omega = 2.0f * 3.14159265f * YAW_1HZ_KD_FREQ_HZ;
            float phase = omega * t;
            float sin_v = sinf(phase);
            float cos_v = cosf(phase);

            float pos_ref_deg = yaw_1hz_test_center_deg + YAW_1HZ_KD_AMP_DEG * sin_v;
            float vel_ref_deg_s = YAW_1HZ_KD_AMP_DEG * omega * cos_v;
            float acc_ref_deg_s2 = -YAW_1HZ_KD_AMP_DEG * omega * omega * sin_v;

            gimbal_cmd_recv.yaw_ref = pos_ref_deg;
            gimbal_cmd_recv.yaw_ref_dot = vel_ref_deg_s * DEGREE_2_RAD;
            gimbal_cmd_recv.yaw_ref_ddot = acc_ref_deg_s2 * DEGREE_2_RAD;

            yaw_local_sine_test_active = 1;
        }
    }
#endif

    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.total_angle - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_angle_deg = gimbal_base_relative_pitch_meas;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE;
    pitch_base_relative_gyro_filtered_deg_s = 0.3f * pitch_base_relative_gyro_deg_s + 0.7f * pitch_base_relative_gyro_filtered_deg_s;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);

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
        // DMMotorSetMode(DM_CMD_CLEAR_ERROR, pitch_down_motor);
        // DMMotorSetMode(DM_CMD_CLEAR_ERROR, pitch_up_motor);
        yaw_test_center_initialized = 0;
        last_reset_seq = gimbal_cmd_recv.reset_seq;
    }

    // 现已切换为主动模式，不再需要发送请求
    //  IMU_Data_Request(dm_imu); // DM_IMU数据更新

    // 视觉侧的裸 pitch 语义已统一为“上 pitch 相对云台基座”
    vision_pitch_base_relative_deg = gimbal_base_relative_pitch_meas;
    vision_roll = dm_imu->IMU_Driver_Data.roll;
    // 更新重力补偿前馈值
    pitch_down_gravity_feedforward = calculate_pitch_down_gravity_feedforward(
        pitch_down_motor->measure.position,
        pitch_up_motor->measure.total_angle);
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD); // 上pitch重力补偿前馈

    // 提取状态控制相关的局部变量
    float pitch_up_joint_target_deg = pitch_up_motor->measure.total_angle; // 上pitch关节目标角度(由pitch_ref映射得到)
    uint8_t pitch_up_enable_mit = 0;                                       // 是否执行上pitch的MIT力矩输出

    float pitch_down_joint_target_deg = pitch_down_motor->measure.position; // 下pitch关节目标角度(仅用于收纳/展开等机构位姿)
    uint8_t pitch_down_enable_mit = 0;

    float yaw_world_target_deg = yaw_motor->motor_controller.angle_PID.Measure; // 世界系yaw目标角度
    uint8_t yaw_enable_mit = 0;
    yaw_target_pos_dbg_deg = 0.0f;
    yaw_angle_feedback_dbg_deg = gimba_IMU_data->YawTotalAngle;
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
                hole_passing_ready = 0; // 非过洞模式,重置过洞准备标志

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
        hole_passing_ready = 0; // 重置过洞完成标志
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }
    // 当前控制使用双pitch编码器反解得到的 base-relative pitch 角度（即上pitch相对云台基座），避免依赖 DM IMU 的 pitch 姿态。
    // 这里减去的是 base-relative 测量链的机械偏置与零偏。
    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.total_angle - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_angle_deg = gimbal_base_relative_pitch_meas;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE; // 相对云台基座的pitch角速度当前仍使用DM IMU
    vision_pitch_base_relative_deg = gimbal_base_relative_pitch_meas;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);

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
    float yaw_rate_for_friction_ff_deg_s = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
    yaw_gy_feedforward = yaw_rate_for_friction_ff_deg_s + (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : 0.0f);
    pitch_up_feedforward = pitch_ref_speed_valid ? pitch_ref_dot_deg_s : 0.0f;
    // 摩擦/惯性前馈移至轴模块 Axis_Update 中计算

#if PITCH_UP_SWEEP_ENABLE
    // === Pitch Up 扭矩扫频（状态机，SysId_Update 在轴控制块中执行） ===
    {
        static uint32_t pitch_up_sweep_delay_ms = 0;
        uint8_t in_sweep_mode = (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
                                 gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE);
        if (!in_sweep_mode)
        {
            pitch_up_sweep_delay_ms = 0;
            if (SysId_GetState() != SYSID_STATE_IDLE)
                SysId_Stop();
        }
        else
        {
            SysId_State_e s = SysId_GetState();
            if (s == SYSID_STATE_IDLE || s == SYSID_STATE_DONE)
            {
                pitch_up_sweep_delay_ms = now_ms;
                SysId_SetState(SYSID_STATE_PREPARE);
            }
            if (s == SYSID_STATE_PREPARE)
            {
                if (now_ms - pitch_up_sweep_delay_ms >= 5000)
                {
                    SysId_SetState(SYSID_STATE_SWEEP);
                }
            }
        }
    }
#endif
#if PITCH_2HZ_KD_TEST_ENABLE
    // === Pitch 2Hz sine + kd test ===
    {
        uint8_t in_test_mode = (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
                                gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE);
        if (!in_test_mode)
        {
            pitch_2hz_test_active = 0;
            pitch_2hz_test_start_s = 0.0f;
        }
        else
        {
            if (!pitch_2hz_test_active)
            {
                pitch_2hz_test_center_deg = gimbal_base_relative_pitch_meas;
                pitch_2hz_test_start_s = now_s;
                pitch_2hz_test_active = 1;
            }

            float t = now_s - pitch_2hz_test_start_s;
            float omega = 2.0f * 3.14159265f * PITCH_2HZ_KD_FREQ_HZ;
            float phase = omega * t;
            float sin_v = sinf(phase);
            float cos_v = cosf(phase);

            float pos_ref_deg = pitch_2hz_test_center_deg + PITCH_2HZ_KD_AMP_DEG * sin_v;
            float vel_ref_deg_s = PITCH_2HZ_KD_AMP_DEG * omega * cos_v;
            float acc_ref_deg_s2 = -PITCH_2HZ_KD_AMP_DEG * omega * omega * sin_v;

            gimbal_cmd_recv.pitch_ref = pos_ref_deg;
            gimbal_cmd_recv.pitch_ref_dot = vel_ref_deg_s * DEGREE_2_RAD;
            gimbal_cmd_recv.pitch_ref_ddot = acc_ref_deg_s2 * DEGREE_2_RAD;
            gimbal_cmd_recv.manual_direct_ref_derivatives = 1;
            // 重新提取使后续轴控制使用测试模式值
            pitch_ref_dot_deg_s = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
        }
    }
#endif
#if YAW_TORQUE_SWEEP_ENABLE
    // === Yaw 位置轨迹扫频 ===
    {
        static uint32_t sweep_start_delay_ms = 0;
        uint8_t in_sweep_mode = (gimbal_cmd_recv.gimbal_mode == GIMBAL_GYRO_MODE ||
                                 gimbal_cmd_recv.gimbal_mode == GIMBAL_FREE_MODE);
        if (!in_sweep_mode)
        {
            sweep_start_delay_ms = 0;
            if (SysId_GetState() != SYSID_STATE_IDLE)
                SysId_Stop();
        }
        else
        {
            SysId_State_e s = SysId_GetState();
            if (s == SYSID_STATE_IDLE || s == SYSID_STATE_DONE)
            {
                sweep_start_delay_ms = now_ms;
                SysId_SetState(SYSID_STATE_PREPARE);
            }
            if (s == SYSID_STATE_PREPARE)
            {
                if (now_ms - sweep_start_delay_ms >= 5000)
                {
                    SysId_SetState(SYSID_STATE_SWEEP);
                    s = SysId_GetState();
                }
            }

            if (s == SYSID_STATE_SWEEP)
            {
                float pos_ref = SysId_Update(
                    gimba_IMU_data->Yaw * DEGREE_2_RAD,
                    gimba_IMU_data->Gyro[2],
                    0.0f,
                    MIT_CONTROL_DT_S);

                SysId_Instance_t *id = SysId_GetInstance();
                float t = id->current_time;
                float f0 = YAW_SWEEP_FREQ_START_HZ;
                float k = (YAW_SWEEP_FREQ_END_HZ - f0) / YAW_SWEEP_DURATION_S;
                float phase = 2.0f * 3.14159265f * (f0 * t + 0.5f * k * t * t);
                float omega = 2.0f * 3.14159265f * id->current_freq;
                float alpha_chirp = 2.0f * 3.14159265f * k;

                float c = cosf(phase);
                float s_ = sinf(phase);
                float vel_ref = YAW_SWEEP_POS_AMP_RAD * c * omega;
                float acc_ref = YAW_SWEEP_POS_AMP_RAD * (-s_ * omega * omega + c * alpha_chirp);

                float torque = YAW_IDENTIFIED_INERTIA * acc_ref;
                if (torque > 5.5f)
                    torque = 5.5f;
                if (torque < -5.5f)
                    torque = -5.5f;

                yaw_sweep_vel_ref_dps = vel_ref * RAD_2_DEGREE;
                yaw_axis.extra_ff_nm = torque;
                gimbal_cmd_recv.yaw_ref = pos_ref * RAD_2_DEGREE;
                yaw_ref_dot_deg_s = vel_ref * RAD_2_DEGREE;
                yaw_ref_ddot_deg_s2 = acc_ref * RAD_2_DEGREE;
            }
            else
            {
                yaw_axis.extra_ff_nm = 0.0f;
            }
        }
    }
#else
    // === Yaw 额外前馈（陀螺前馈摩擦，无有效 ref_dot 时） ===
    {
        float yaw_extra_friction = 0.0f;
        if (!yaw_ref_speed_valid && fabsf(yaw_gy_feedforward) > 0.01f)
        {
            yaw_extra_friction = (yaw_gy_feedforward > 0.0f) ? YAW_DYNAMIC_FRICTION_FEEDFORWARD : -YAW_DYNAMIC_FRICTION_FEEDFORWARD;
        }
        yaw_axis.extra_ff_nm = yaw_extra_friction;
    }
#endif

    // ================================================================
    // Pitch Up MIT 控制（通过轴模块）
    // ================================================================
    if (pitch_up_enable_mit)
    {
        pitch_up_axis.pos_fb_deg = pitch_up_motor->measure.total_angle;
        pitch_up_axis.vel_fb_deg_s = pitch_base_relative_gyro_filtered_deg_s;
        pitch_up_axis.extra_ff_nm = pitch_up_gravity_feedforward;

        uint8_t direct_mode = (gimbal_cmd_recv.manual_direct_ref_derivatives && use_direct_pitch_ref_derivatives);
        float vel_ref = direct_mode ? pitch_ref_dot_deg_s
                                    : (pitch_ref_speed_valid ? pitch_ref_dot_deg_s : NAN);

        Axis_SetReference(&pitch_up_axis, pitch_up_joint_target_deg,
                          vel_ref, pitch_ref_ddot_deg_s2);

        pitch_up_axis.control.mit_kp = PITCH_UP_MIT_KP;
        pitch_up_axis.control.mit_kd = PITCH_UP_MIT_KD;
#if PITCH_2HZ_KD_TEST_ENABLE
        if (pitch_2hz_test_active)
        {
            pitch_up_axis.control.mit_kp = PITCH_2HZ_KD_MIT_KP;
            pitch_up_axis.control.mit_kd = PITCH_2HZ_KD_MIT_KD;
        }
#endif
        Axis_Update(&pitch_up_axis, now_s);

#if PITCH_UP_SWEEP_ENABLE
        if (SysId_GetState() == SYSID_STATE_SWEEP)
        {
            float excitation_cmd = SysId_Update(
                gimbal_base_relative_pitch_meas * DEGREE_2_RAD,
                pitch_base_relative_gyro_filtered_deg_s * DEGREE_2_RAD,
                0.0f, MIT_CONTROL_DT_S);
            pitch_up_axis.ff_torque_nm = pitch_up_gravity_feedforward + excitation_cmd;
            pitch_up_axis.total_torque_nm = pitch_up_axis.impedance_torque_nm + pitch_up_axis.ff_torque_nm;
        }
#endif
        DMMotorSetRef(pitch_up_motor, pitch_up_axis.impedance_torque_nm);
    }

    // ================================================================
    // Yaw MIT 控制（通过轴模块）
    // ================================================================
    if (yaw_enable_mit)
    {
        yaw_axis.pos_fb_deg = -gimba_IMU_data->YawTotalAngle;
        yaw_axis.vel_fb_deg_s = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;

        uint8_t yaw_direct_derivative_mode =
            ((gimbal_cmd_recv.manual_direct_ref_derivatives && use_direct_yaw_ref_derivatives) || yaw_local_sine_test_active) ? 1u : 0u;
        float vel_ref = yaw_direct_derivative_mode ? yaw_ref_dot_deg_s
                                                   : (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : NAN);

        Axis_SetReference(&yaw_axis, yaw_world_target_deg,
                          vel_ref, yaw_ref_ddot_deg_s2);

#if YAW_TORQUE_SWEEP_ENABLE
        if (SysId_GetState() == SYSID_STATE_SWEEP)
        {
            yaw_axis.control.mit_kp = 0.0f;
            yaw_axis.control.mit_kd = 0.0f;
        }
        else
        {
            yaw_axis.control.mit_kp = YAW_MIT_KP;
            yaw_axis.control.mit_kd = YAW_MIT_KD;
        }
#else
        yaw_axis.control.mit_kp = YAW_MIT_KP;
        yaw_axis.control.mit_kd = YAW_MIT_KD;
#endif
#if YAW_1HZ_KD_TEST_ENABLE
        if (yaw_1hz_test_active)
        {
            yaw_axis.control.mit_kp = YAW_1HZ_KD_MIT_KP;
            yaw_axis.control.mit_kd = YAW_1HZ_KD_MIT_KD;
        }
#endif
        Axis_Update(&yaw_axis, now_s);

        yaw_target_pos_dbg_deg = yaw_world_target_deg;
        yaw_angle_feedback_dbg_deg = yaw_axis.pos_fb_deg;

        // === Debug UART ===
        float dbg_floats[4];
#if YAW_TORQUE_SWEEP_ENABLE
        {
            SysId_Instance_t *id = SysId_GetInstance();
            dbg_floats[0] = id->current_freq;
            dbg_floats[1] = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;
            dbg_floats[2] = yaw_sweep_vel_ref_dps;
            dbg_floats[3] = yaw_motor->measure.torque;
        }
#else
#if PITCH_UP_SWEEP_ENABLE
        if (SysId_GetState() != SYSID_STATE_IDLE)
        {
            SysId_Instance_t *id = SysId_GetInstance();
            dbg_floats[0] = pitch_up_motor->measure.total_angle;
            dbg_floats[1] = pitch_base_relative_gyro_filtered_deg_s;
            dbg_floats[2] = pitch_up_axis.ff_torque_nm;
            dbg_floats[3] = id->current_freq;
        }
        else
#endif
#if YAW_1HZ_KD_TEST_ENABLE
            if (yaw_1hz_test_active)
        {
            dbg_floats[0] = gimbal_cmd_recv.yaw_ref;
            dbg_floats[1] = yaw_angle_feedback_dbg_deg;
            dbg_floats[2] = yaw_axis.vel_ref_deg_s;
            dbg_floats[3] = yaw_axis.vel_fb_deg_s;
        }
        else
#endif
#if PITCH_2HZ_KD_TEST_ENABLE
            if (pitch_2hz_test_active)
        {
            dbg_floats[0] = gimbal_cmd_recv.pitch_ref;
            dbg_floats[1] = gimbal_base_relative_pitch_meas;
            dbg_floats[2] = pitch_ref_dot_deg_s;
            dbg_floats[3] = pitch_base_relative_gyro_filtered_deg_s;
        }
        else
#endif
        {
            dbg_floats[0] = yaw_axis.vel_ref_deg_s;
            dbg_floats[1] = yaw_axis.vel_fb_deg_s;
            dbg_floats[2] = yaw_axis.total_torque_nm;
            dbg_floats[3] = yaw_motor->measure.torque;
        }
#endif
        DebugUart6_SetFloats(dbg_floats, 4);
        DebugUart6_SendOnce();

        RSMotorSetRef(yaw_motor, yaw_axis.total_torque_nm);
    }

    // ================================================================
    // Pitch Down MIT 控制（通过轴模块 + 重力/耦合前馈）
    // ================================================================
    if (pitch_down_enable_mit)
    {
        pitch_down_axis.pos_fb_deg = pitch_down_motor->measure.position;
        pitch_down_axis.vel_fb_deg_s = pitch_down_motor->measure.velocity;

        if (pitch_down_joint_target_deg > pitch_down_motor->pos_limit_max)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_max;
        if (pitch_down_joint_target_deg < pitch_down_motor->pos_limit_min)
            pitch_down_joint_target_deg = pitch_down_motor->pos_limit_min;

        Axis_SetReference(&pitch_down_axis, pitch_down_joint_target_deg, NAN, 0.0f);

        pitch_down_axis.control.mit_kp = 0.001f;
        pitch_down_axis.control.mit_kd = 0.001f;
        Axis_Update(&pitch_down_axis, now_s);

        float upper_pitch_dynamic_coupling = 0.015f * pitch_base_relative_gyro_filtered_deg_s;
        float total_feedforward = pitch_down_gravity_feedforward - upper_pitch_dynamic_coupling;
        float mit_cmd = pitch_down_axis.impedance_torque_nm + total_feedforward;

        DMMotorSetRef(pitch_down_motor, mit_cmd);
    }

    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.yaw_single_angle = yaw_motor->measure.position;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.total_angle;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    gimbal_feedback_data.pitch_base_relative_angle = gimbal_base_relative_pitch_meas;
    gimbal_feedback_data.roll = vision_roll;

    // 发给视觉的云台姿态数据：裸 pitch / pitch_vel 已统一为“上pitch相对云台基座”
    VisionSetAltitude(gimba_IMU_data->Yaw, vision_pitch_base_relative_deg,
                      vision_roll, pitch_down_motor->measure.position);
    VisionSetGimbalSpeed(pitch_base_relative_gyro_deg_s / RAD_2_DEGREE, gimba_IMU_data->Gyro[2], gimba_IMU_data->Gyro[0]);
    // VisionSetGimbalSpeed(pitch_base_relative_gyro_deg_s, gimba_IMU_data->Gyro[0] );
    // 推送给application层的云台状态消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    yaw_measure = yaw_motor->motor_controller.angle_PID.Measure;
    yaw_ref = yaw_motor->motor_controller.angle_PID.Ref;
    yaw_pout = yaw_motor->motor_controller.angle_PID.Pout;
    yaw_dout = yaw_motor->motor_controller.angle_PID.Dout;
    yaw_out = yaw_motor->motor_controller.angle_PID.Output;

    pitch_base_relative_measure_dbg = gimbal_base_relative_pitch_meas;
    pitch_base_relative_ref_dbg = gimbal_cmd_recv.pitch_ref;
    pitch_base_relative_pout_dbg = pitch_up_motor->motor_controller.angle_PID.Pout;
    pitch_base_relative_dout_dbg = pitch_up_motor->motor_controller.angle_PID.Dout;
    pitch_base_relative_out_dbg = pitch_up_motor->motor_controller.angle_PID.Output;
}
