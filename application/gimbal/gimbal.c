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
#include <string.h>
#include "FreeRTOS.h" // FreeRTOS 任务接口
#include "task.h"     // 任务时间基准

static attitude_t *gimba_IMU_data;                         // 云台IMU数据
static RSMotorInstance *yaw_motor;                         // yaw轴电机
static DMMotorInstance *pitch_down_motor, *pitch_up_motor; // 2个pitch电机
float pitch_base_relative_angle_deg;                       // 相对云台基座的pitch角度测量值 (°)，编码器反解
float pitch_base_relative_gyro_deg_s;                      // 相对云台基座的pitch角速度测量值 (°/s)，DM IMU
static Publisher_t *gimbal_pub;                            // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                           // cmd控制消息订阅者
static Subscriber_t *chassis_feedback_sub;                 // 底盘状态数据订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data;          // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;                  // 来自cmd的控制信息
static Chassis_Upload_Data_s chassis_feedback_data;        // 底盘反馈数据（用于视觉坐标变换）
static BMI088Instance *bmi088;                             // 云台BMI088 IMU实例（板载IMU）
static DM_IMU_Instance_s *dm_imu;                          // DM系列IMU实例（外部IMU）
static float pitch_down_gravity_feedforward;               // 用于存储下pitch重力补偿前馈值
static float pitch_up_gravity_feedforward;                 // 用于存储上pitch重力补偿前馈值
static float vision_pitch_base_relative_deg;               // 当前发送给视觉的总体 pitch（上pitch相对云台基座）
static float vision_roll;                                  // 当前发送给视觉的roll角度

// 说明:
// gimbal_cmd_recv.yaw_ref* 采用世界系yaw语义
// gimbal_cmd_recv.pitch_ref* 采用相对云台基座的pitch语义
// 发给视觉的裸 pitch / pitch_vel 也统一为相对云台基座的pitch语义
// 若仍需引用 FK 末端姿态 pitch，必须显式写成 fk_pose_pitch_*
static float gimbal_base_relative_pitch_meas; // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)

static float yaw_ref, yaw_measure, yaw_pout, yaw_dout, yaw_out;                                       // yaw PID调试变量
static float pitch_base_relative_ref_dbg, pitch_base_relative_measure_dbg;                            // pitch参考/测量调试变量
static float pitch_base_relative_pout_dbg, pitch_base_relative_dout_dbg, pitch_base_relative_out_dbg; // pitch PID调试变量
static float yaw_target_pos_dbg_deg;                                                                  // yaw目标位置调试变量 (°)
static float yaw_angle_feedback_dbg_deg;                                                              // yaw角度反馈调试变量 (°，已校正极性)

static float sine_value; // 正弦测试瞬时值 sin(phase)
static float now_ms;     // 当前时间戳 (ms)，DWT计时

static uint8_t hole_passing_ready = 0;                                 // 过洞模式完成标志
static float pitch_base_relative_gyro_feedforward, yaw_gy_feedforward; // pitch/yaw速度前馈，前者对应相对云台基座pitch
static float pitch_up_feedforward;                                     // 上pitch速度前馈（由pitch_ref_dot提供）
static float pitch_torque_feedforward, yaw_torque_feedforward;         // pitch 和 yaw 力矩前馈
static float pitch_up_total_feedforward;                               // 重力补偿前馈与参考加速度力矩前馈之和
static uint8_t use_direct_pitch_ref_derivatives;                       // 上pitch是否优先直接使用 cmd 整形后的 pitch_ref_dot 作为目标速度
static uint8_t use_direct_yaw_ref_derivatives;                         // yaw是否优先直接使用 cmd 整形后的 yaw_ref_dot 作为目标速度
static float pitch_ref_dot_deg_s;                                      // pitch参考速度解包 (°/s)，来自cmd整形后的pitch_ref_dot
static float yaw_ref_dot_deg_s;                                        // yaw参考速度解包 (°/s)，两轴拆分判断避免手动pitch震荡时同时影响yaw策略
static float pitch_base_relative_gyro_filtered_deg_s;                  // 相对基座pitch角速度一阶低通滤波值 (°/s)
static float yaw_test_center_deg;                                      // yaw本地正弦测试中心角度 (°)
static uint8_t yaw_test_center_initialized;                            // yaw测试中心是否已初始化
static uint8_t yaw_local_sine_test_active;                             // yaw本地多profile正弦测试是否激活
static uint8_t yaw_sine_test_profile_index;                            // yaw正弦测试当前profile索引
static float yaw_1hz_test_start_s;                                     // yaw 1Hz测试启动时刻 (s)
static uint8_t yaw_1hz_test_active;                                    // yaw 1Hz测试是否激活
static float yaw_1hz_test_center_deg;                                  // yaw 1Hz测试中心角度 (°)
static float yaw_sine_test_profile_start_s;                            // yaw正弦测试当前profile启动时刻 (s)
static float yaw_static_kick_until_s;                                  // yaw静摩擦冲击持续截止时刻 (s)
static float yaw_static_kick_cooldown_until_s;                         // yaw静摩擦冲击冷却截止时刻 (s)
static float yaw_sweep_vel_ref_dps;                                    // yaw扫频模式瞬时速度参考 (°/s)，供debug输出
static float yaw_static_stuck_since_s;                                 // yaw卡滞开始时刻 (s)
static uint8_t pitch_2hz_test_active;                                  // pitch 2Hz测试是否激活
static float pitch_2hz_test_start_s;                                   // pitch 2Hz测试启动时刻 (s)
static float pitch_2hz_test_center_deg;                                // pitch 2Hz测试中心角度 (°)
static int8_t yaw_static_kick_dir;                                     // yaw静摩擦冲击方向 (+1正转/-1反转)

#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f           // 下pitch自身重力前馈力矩 (Nm)
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f // 下pitch承载上装配体总重力前馈力矩 (Nm)
#define PITCH_UP_GRAVITY_FF 0.8850f               // 上pitch重力补偿系数 (Nm)，扫频标定值
#define PITCH_COULOMB_FF 0.02f                    // 库仑摩擦前馈 (Nm)，扫频分析显示<0.01，留小值补偿
#define PITCH_VISCOUS_FF 0.02f                    // 粘性摩擦前馈 (Nm/(rad/s))
#ifndef YAW_FRICTION_FEEDFORWARD
#define YAW_FRICTION_FEEDFORWARD 0.0f // yaw摩擦前馈默认 (Nm)，外部可覆盖
#endif
#define YAW_TARGET_SPEED_PLANNER_RATIO 1.0f            // yaw速度规划器输出比例系数
#define YAW_MIT_KP 0.05f                               // yaw MIT阻抗控制位置增益 Kp
#define YAW_MIT_KD 0.02f                               // yaw MIT阻抗控制速度增益 Kd
#define YAW_IDENTIFIED_INERTIA 0.006f                  // yaw轴辨识转动惯量 (kg·m²)
#define YAW_DYNAMIC_FRICTION_FEEDFORWARD 0.059f        // yaw动摩擦前馈力矩 (Nm)
#define YAW_STATIC_FRICTION_KICK 0.059f                // yaw静摩擦突破冲击力矩 (Nm)
#define YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S 2.0f // yaw静摩擦判定实际速度阈值 (°/s)
#define YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S 8.0f   // yaw静摩擦判定参考速度阈值 (°/s)
#define YAW_STATIC_FRICTION_KICK_DURATION_S 0.06f      // yaw静摩擦冲击持续时间 (s)
#define YAW_STATIC_FRICTION_STUCK_CONFIRM_S 0.03f      // yaw卡滞确认时间 (s)
#define YAW_STATIC_FRICTION_RETRY_COOLDOWN_S 0.12f     // yaw静摩擦重试冷却时间 (s)
#define YAW_LOCAL_SINE_TEST_ENABLE 0                   // 本地yaw多profile正弦扫频测试使能 (当前禁用，改用1Hz kd测试)
#define YAW_LOCAL_SINE_TEST_CYCLES_PER_PROFILE 3.0f    // 每个profile扫频的正弦周期数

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
#define PITCH_FF_SCALE 1.00f       // 惯性前馈比例，0.0~1.0
#define PITCH_UP_MIT_KP 0.05f      // 正常模式（非测试）pitch MIT位置增益 Kp
#define PITCH_UP_MIT_KD 0.025f     // 正常模式（非测试）pitch MIT速度增益 Kd

// === Pitch Up 扭矩扫频（惯量/摩擦辨识） ===
// 在重力补偿基础上叠加变频正弦扭矩, SysId 输出 = excitation + gravity_comp
#define PITCH_UP_SWEEP_ENABLE 0           // 上pitch扭矩扫频使能 (当前禁用)
#define PITCH_UP_SWEEP_AMP_NM 0.40f       // 上pitch扫频激励幅值 (Nm)
#define PITCH_UP_SWEEP_FREQ_START_HZ 1.0f // 上pitch扫频起始频率 (Hz)
#define PITCH_UP_SWEEP_FREQ_END_HZ 20.0f  // 上pitch扫频终止频率 (Hz)
#define PITCH_UP_SWEEP_DURATION_S 30.0f   // 上pitch扫频持续时间 (s)

#define GIMBAL_CONTROL_DT_S 0.002f                                                                // 云台控制周期 (s)，500Hz
#define PITCH_DOWN_REF_MAX_VEL_DEG_S 240.0f                                                       // 下pitch参考最大速度 (°/s)
#define PITCH_DOWN_REF_MAX_ACC_DEG_S2 1200.0f                                                     // 下pitch参考最大加速度 (°/s²)
#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg) // base-relative pitch零偏 (°)，来自cmd标定
#define PITCH_UP_DH_SLOPE 1.0f                                                                    // 上pitch DH角度映射斜率
// DH 偏置继续使用机构几何常量；不要与 base-relative pitch 标定偏置混用。
#define PITCH_UP_DH_OFFSET_DEG (PITCH_UP_GEOMETRY_OFFSET_DEG - 180.0f) // 上pitch DH角度映射偏置 (°)

static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg);
static void ApplyYawLocalSineTest(void);

typedef struct
{
    float amplitude_deg;
    float frequency_hz;
} YawSineTestProfile_s;

static const YawSineTestProfile_s yaw_sine_test_profiles[] = {
    {5.0f, 0.3f},
    {5.0f, 0.5f},
    {5.0f, 0.8f},
    {8.0f, 0.5f},
    {12.0f, 0.5f},
};

#define YAW_SINE_TEST_PROFILE_COUNT (sizeof(yaw_sine_test_profiles) / sizeof(yaw_sine_test_profiles[0]))

// ==========================================
// DH运动学正解计算所需变量
// ==========================================
static float dh_q1_rad, dh_q2_rad, dh_q3_rad;
static float fk_pos_x, fk_pos_y, fk_pos_z;
static float fk_pose_pitch_deg; // FK 正解得到的末端姿态 pitch，仅用于显式 FK/pose 语义场景

// 辅助函数: 计算单个DH矩阵并与累乘矩阵相乘，提取位置
static void calculate_forward_kinematics(float q1, float q2, float q3, float *x, float *y, float *z, float *calc_pose_pitch_deg)
{
    // DH参数表 [theta, d, a, alpha]
    // 1: [q1, 0.0505, 0, -pi/2]
    // 2: [q2, 0, 0.128, 0]
    // 3: [q3, 0, 0.209, 0]

    // 由于 alpha2=0, alpha3=0，解析解非常简单，不需要做完整的4x4矩阵乘法
    // 连杆2末端位置 (在基座坐标系)
    float x2 = 0.128f * cosf(q1) * cosf(q2);
    float y2 = 0.128f * sinf(q1) * cosf(q2);
    float z2 = 0.0505f - 0.128f * sinf(q2); // 注意坐标系定义，这里采用简化投影

    // 完整 T03 矩阵推导 (仅位置)
    // T01
    float c1 = cosf(q1), s1 = sinf(q1);
    // T12
    float c2 = cosf(q2), s2 = sinf(q2);
    // T23
    float c3 = cosf(q3), s3 = sinf(q3);

    float c23 = cosf(q2 + q3);
    float s23 = sinf(q2 + q3);

    *x = c1 * (0.209f * c23 + 0.128f * c2);
    *y = s1 * (0.209f * c23 + 0.128f * c2);
    *z = 0.0505f - (0.209f * s23 + 0.128f * s2); // 根据DH定义，alpha=-pi/2导致Z轴翻转

    // 计算末端姿态 pitch（FK/pose 语义，不再占用裸 pitch 命名）
    // 根据IMU反馈极性，直接取正和即可
    *calc_pose_pitch_deg = (q2 + q3) * RAD_2_DEGREE;
}

// 辅助函数: 运动学逆解 (IK)
static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg)
{
    // 这里使用的是 base-relative pitch 坐标定义，不是机构几何常量 PITCH_UP_GEOMETRY_OFFSET_DEG：
    // gimbal_base_relative_pitch_meas = pitch_up_joint - pitch_down_joint - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - zero_offset
    // 因此若希望 pitch_ref 与 gimbal_base_relative_pitch_meas 处于同一坐标系，则：
    // pitch_up_joint_target = pitch_ref + pitch_down_joint + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + zero_offset
    return pitch_ref_deg + pitch_down_joint_deg + PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG + PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
}

static void ApplyYawLocalSineTest(void)
{
#if YAW_LOCAL_SINE_TEST_ENABLE
    yaw_local_sine_test_active = 0;
    if (gimbal_cmd_recv.manual_direct_ref_derivatives)
    {
        return;
    }

    if (gimbal_cmd_recv.gimbal_mode != GIMBAL_GYRO_MODE && gimbal_cmd_recv.gimbal_mode != GIMBAL_FREE_MODE)
    {
        yaw_test_center_initialized = 0;
        yaw_sine_test_profile_index = 0;
        return;
    }

    const YawSineTestProfile_s *profile = &yaw_sine_test_profiles[yaw_sine_test_profile_index];
    const float now_s = now_ms * 0.001f;
    const float omega_cmd = 2.0f * 3.1415926f * profile->frequency_hz;
    float omega = omega_cmd;
    if (profile->amplitude_deg > 1e-6f)
    {
        float omega_limit = sqrtf(YAW_REF_MAX_ACC_DEG_S2 / profile->amplitude_deg);
        if (isfinite(omega_limit) && omega_limit > 0.0f && omega > omega_limit)
        {
            omega = omega_limit;
        }
    }

    if (!yaw_test_center_initialized)
    {
        yaw_test_center_deg = gimba_IMU_data->YawTotalAngle;
        yaw_sine_test_profile_start_s = now_s;
        yaw_test_center_initialized = 1;
    }

    float elapsed_s = now_s - yaw_sine_test_profile_start_s;
    float phase = omega * elapsed_s;
    if (phase >= 2.0f * 3.1415926f * YAW_LOCAL_SINE_TEST_CYCLES_PER_PROFILE)
    {
        yaw_sine_test_profile_index++;
        if (yaw_sine_test_profile_index >= YAW_SINE_TEST_PROFILE_COUNT)
        {
            yaw_sine_test_profile_index = 0;
        }

        profile = &yaw_sine_test_profiles[yaw_sine_test_profile_index];
        yaw_test_center_deg = gimba_IMU_data->YawTotalAngle;
        yaw_sine_test_profile_start_s = now_s;
        elapsed_s = 0.0f;
        omega = 2.0f * 3.1415926f * profile->frequency_hz;
        phase = 0.0f;
    }

    sine_value = sinf(phase);
    gimbal_cmd_recv.yaw_ref = yaw_test_center_deg + profile->amplitude_deg * sine_value;
    gimbal_cmd_recv.yaw_ref_dot = profile->amplitude_deg * omega * cosf(phase) * DEGREE_2_RAD;
    {
        float yaw_ref_ddot_deg_s2 = -profile->amplitude_deg * omega * omega * sine_value;
        if (yaw_ref_ddot_deg_s2 > YAW_REF_MAX_ACC_DEG_S2)
        {
            yaw_ref_ddot_deg_s2 = YAW_REF_MAX_ACC_DEG_S2;
        }
        else if (yaw_ref_ddot_deg_s2 < -YAW_REF_MAX_ACC_DEG_S2)
        {
            yaw_ref_ddot_deg_s2 = -YAW_REF_MAX_ACC_DEG_S2;
        }
        gimbal_cmd_recv.yaw_ref_ddot = yaw_ref_ddot_deg_s2 * DEGREE_2_RAD;
    }
    yaw_local_sine_test_active = 1;
#else
    yaw_local_sine_test_active = 0;
#endif
}

// 辅助函数: 手动 MIT 阻抗控制力矩计算
static float calculate_mit_torque(float measure_pos, float target_pos, float measure_vel, float target_vel, float kp, float kd, float t_ff)
{
    float pos_error = target_pos - measure_pos;
    float vel_error = target_vel - measure_vel;
    return (kp * pos_error) + (kd * vel_error) + t_ff;
}

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static float step_towards_float(float current, float target, float max_step)
{
    if (target > current + max_step)
        return current + max_step;
    if (target < current - max_step)
        return current - max_step;
    return target;
}

// Fallback planner used only when cmd does not provide a valid ref_dot.
static float speed_planner(float current_target, float *last_target, float *planned_speed,
                           float max_speed_deg_s, float max_acc_deg_s2)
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
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    static uint8_t last_reset_seq = 0;
    now_ms = DWT_GetTimeline_ms();
    // 获取云台控制数据
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    // 获取底盘上报数据，主要用于视觉模式下的坐标变换
    SubGetMessage(chassis_feedback_sub, &chassis_feedback_data);
#if !YAW_TORQUE_SWEEP_ENABLE
    ApplyYawLocalSineTest();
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
    // 这里减去的是 base-relative 测量链的机械偏置与零偏；机构几何常量 PITCH_UP_GEOMETRY_OFFSET_DEG 不参与此测量定义。
    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.total_angle - pitch_down_motor->measure.position - PITCH_BASE_RELATIVE_CALIB_MECH_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_angle_deg = gimbal_base_relative_pitch_meas;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE; // 相对云台基座的pitch角速度当前仍使用DM IMU
    vision_pitch_base_relative_deg = gimbal_base_relative_pitch_meas;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);

    // 视觉链、控制链、反馈链中的裸 pitch 已统一到 base-relative 语义；
    // 若要看末端姿态 pitch，请显式使用 fk_pose_pitch_deg。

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
    // 摩擦前馈：库仑(方向相关) + 粘性(比例速度)
    float pitch_vel_ref_deg_s = pitch_up_feedforward;
    float pitch_friction_ff = 0.0f;
    if (pitch_vel_ref_deg_s > 1.0f)
        pitch_friction_ff = PITCH_COULOMB_FF + PITCH_VISCOUS_FF * (pitch_vel_ref_deg_s * DEGREE_2_RAD);
    else if (pitch_vel_ref_deg_s < -1.0f)
        pitch_friction_ff = -PITCH_COULOMB_FF + PITCH_VISCOUS_FF * (pitch_vel_ref_deg_s * DEGREE_2_RAD);
    // 惯性 + 摩擦前馈
    pitch_torque_feedforward = PITCH_FF_SCALE * PITCH_INERTIA * (pitch_ref_ddot_deg_s2 * DEGREE_2_RAD) + pitch_friction_ff;
    yaw_torque_feedforward = 0.0f;
    pitch_up_total_feedforward = pitch_up_gravity_feedforward + pitch_torque_feedforward;

#if PITCH_UP_SWEEP_ENABLE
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
                    s = SysId_GetState();
                }
            }

            if (s == SYSID_STATE_SWEEP)
            {
                float excitation_cmd = SysId_Update(
                    gimbal_base_relative_pitch_meas * DEGREE_2_RAD,
                    pitch_base_relative_gyro_filtered_deg_s * DEGREE_2_RAD,
                    0.0f, // 重力补偿已在 pitch_up_gravity_feedforward 中独立处理
                    GIMBAL_CONTROL_DT_S);

                // 覆盖总前馈: 重力补偿 + 扫频激励
                pitch_up_total_feedforward = pitch_up_gravity_feedforward + excitation_cmd;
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
                pitch_2hz_test_start_s = now_ms * 0.001f;
                pitch_2hz_test_active = 1;
            }

            float t = now_ms * 0.001f - pitch_2hz_test_start_s;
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

            // Recompute derivatives & torque FF (computed before test at ~L740)
            pitch_ref_dot_deg_s = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
            float test_accel_deg_s2 = gimbal_cmd_recv.pitch_ref_ddot * RAD_2_DEGREE;
            pitch_torque_feedforward = PITCH_FF_SCALE * PITCH_INERTIA * (test_accel_deg_s2 * DEGREE_2_RAD);
            pitch_up_total_feedforward = pitch_up_gravity_feedforward + pitch_torque_feedforward;
        }
    }
#endif
#if YAW_TORQUE_SWEEP_ENABLE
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
                    GIMBAL_CONTROL_DT_S);

                // 解析法求速度/加速度参考 (chirp 信号精确导数)
                // θ(t) = 2π * (f0*t + 0.5*k*t²), ω(t) = 2π * f(t), α_chirp = 2π * k
                // vel = A*cos(θ)*ω, acc = -A*sin(θ)*ω² + A*cos(θ)*α_chirp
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
                yaw_torque_feedforward = torque;
            }
        }
    }
#else
    if (yaw_ref_speed_valid)
    {
        float now_s = now_ms * 0.001f;
        float yaw_ref_speed_abs_deg_s = fabsf(yaw_ref_dot_deg_s);
        if (yaw_ref_speed_abs_deg_s > YAW_STATIC_FRICTION_REF_THRESHOLD_DEG_S)
        {
            int8_t yaw_ref_dir = (yaw_ref_dot_deg_s > 0.0f) ? 1 : -1;
            uint8_t yaw_static_stuck = fabsf(yaw_rate_for_friction_ff_deg_s) < YAW_STATIC_FRICTION_SPEED_THRESHOLD_DEG_S;
            if (yaw_static_stuck)
            {
                if (yaw_static_stuck_since_s <= 0.0f)
                {
                    yaw_static_stuck_since_s = now_s;
                }

                uint8_t yaw_static_confirmed = (now_s - yaw_static_stuck_since_s) >= YAW_STATIC_FRICTION_STUCK_CONFIRM_S;
                uint8_t yaw_static_direction_changed = yaw_ref_dir != yaw_static_kick_dir;
                uint8_t yaw_static_retry_ready = now_s >= yaw_static_kick_cooldown_until_s;
                if ((yaw_static_direction_changed || yaw_static_confirmed) && yaw_static_retry_ready)
                {
                    yaw_static_kick_dir = yaw_ref_dir;
                    yaw_static_kick_until_s = now_s + YAW_STATIC_FRICTION_KICK_DURATION_S;
                    yaw_static_kick_cooldown_until_s = now_s + YAW_STATIC_FRICTION_KICK_DURATION_S + YAW_STATIC_FRICTION_RETRY_COOLDOWN_S;
                }
            }
            else
            {
                yaw_static_stuck_since_s = 0.0f;
            }

            float yaw_friction_ff = YAW_DYNAMIC_FRICTION_FEEDFORWARD;
            if (yaw_static_kick_dir == yaw_ref_dir && now_s < yaw_static_kick_until_s)
            {
                yaw_friction_ff = YAW_STATIC_FRICTION_KICK;
            }

            yaw_torque_feedforward += yaw_ref_dir * yaw_friction_ff;
        }
        else
        {
            yaw_static_kick_dir = 0;
            yaw_static_kick_until_s = 0.0f;
            yaw_static_kick_cooldown_until_s = 0.0f;
            yaw_static_stuck_since_s = 0.0f;
        }
    }
    else if (fabsf(yaw_gy_feedforward) > 0.01f)
    {
        yaw_static_kick_dir = 0;
        yaw_static_kick_until_s = 0.0f;
        yaw_static_kick_cooldown_until_s = 0.0f;
        yaw_static_stuck_since_s = 0.0f;
        yaw_torque_feedforward += (yaw_gy_feedforward > 0.0f) ? YAW_DYNAMIC_FRICTION_FEEDFORWARD : -YAW_DYNAMIC_FRICTION_FEEDFORWARD;
    }
    else
    {
        yaw_static_kick_dir = 0;
        yaw_static_kick_until_s = 0.0f;
        yaw_static_kick_cooldown_until_s = 0.0f;
        yaw_static_stuck_since_s = 0.0f;
    }

    yaw_torque_feedforward += YAW_IDENTIFIED_INERTIA * (yaw_ref_ddot_deg_s2 * DEGREE_2_RAD);
#endif

    // ==========================================================
    // 速度规划器 (共用辅助函数逻辑，去除限幅对速度规划的影响)
    // ==========================================================
    if (pitch_up_enable_mit)
    {
        // 1. 速度规划器 (解决RC模式下无目标速度的问题)
        // 应该基于原始的 target_deg 计算，避免限幅后产生的异常冲激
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

        // 3. 调用封装好的 MIT 阻抗控制公式
        float mit_kp = PITCH_UP_MIT_KP;
        float mit_kd = PITCH_UP_MIT_KD;
#if PITCH_2HZ_KD_TEST_ENABLE
        if (pitch_2hz_test_active)
        {
            mit_kp = PITCH_2HZ_KD_MIT_KP;
            mit_kd = PITCH_2HZ_KD_MIT_KD;
        }
#endif

        // 角度环改用编码器关节角，速度环继续使用 IMU 的 pitch 角速度，避免动态欧拉角误差进入位置误差项。
        float pitch_up_joint_meas_deg = pitch_up_motor->measure.total_angle;

        // pitch_up_total_feedforward 已通过 DM 电机控制器的 current_feedforward_ptr 注入，
        // 这里的 MIT 力矩只保留位置/速度误差项，避免前馈被重复叠加后在向下运动时顶出异响和振荡。
        float mit_torque_cmd = calculate_mit_torque(
            pitch_up_joint_meas_deg, pitch_up_joint_target_deg,
            pitch_base_relative_gyro_filtered_deg_s, target_speed, // 使用滤波后的 IMU pitch 角速度
            mit_kp, mit_kd, 0.0f);

        // 重力前馈已修正至真实值(0.830 Nm)，不需摩擦偏置补偿
        // 扫频期间尤其要避免额外DC力矩扰动

        // 4. 覆盖发送目标力矩
        DMMotorSetRef(pitch_up_motor, mit_torque_cmd);
    }

    // ==========================================================
    // ==========================================================
    // Yaw 运动学限位保护与 MIT 控制执行
    // ==========================================================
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
        uint8_t yaw_direct_derivative_mode =
            ((gimbal_cmd_recv.manual_direct_ref_derivatives && use_direct_yaw_ref_derivatives) || yaw_local_sine_test_active) ? 1u : 0u;
        float target_speed_yaw = yaw_direct_derivative_mode
                                     ? yaw_ref_dot_deg_s
                                     : (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : target_speed_planner_yaw);

        float yaw_rate_deg_s = gimba_IMU_data->Gyro[2] * RAD_2_DEGREE;

        // 2. 准备 MIT 公式参数
        float mit_kp_yaw = YAW_MIT_KP;
        float mit_kd_yaw = YAW_MIT_KD;
#if YAW_1HZ_KD_TEST_ENABLE
        if (yaw_1hz_test_active)
        {
            mit_kp_yaw = YAW_1HZ_KD_MIT_KP;
            mit_kd_yaw = YAW_1HZ_KD_MIT_KD;
        }
#endif

        // 注意 IMU 反馈极性可能与电机相反，确保减去的是同向真实角速度
        // yaw_ref / yaw_ref_dot / yaw_ref_ddot 均以世界系yaw定义
        // IMU Gyro[2] 与电机方向相反，YawTotalAngle 同理，取反修正
        float mit_measure_vel_yaw = -yaw_rate_deg_s;
        float mit_measure_pos_yaw = -gimba_IMU_data->YawTotalAngle;
        float mit_torque_cmd_yaw = calculate_mit_torque(
            mit_measure_pos_yaw, yaw_world_target_deg,
            mit_measure_vel_yaw, target_speed_yaw,
            mit_kp_yaw, mit_kd_yaw, yaw_torque_feedforward);
        yaw_target_pos_dbg_deg = yaw_world_target_deg;
        yaw_angle_feedback_dbg_deg = mit_measure_pos_yaw;

        // === YAW 轴速度环正弦测试 ===
        // 启用 kd 参数进行速度环调试
        // 注意：如果电机单向旋转，可能是IMU极性与电机极性不一致
        float sine_velocity_cmd = target_speed_yaw;
        float yaw_rate_corrected = -yaw_rate_deg_s;
#if 0
        float current_time_s = now_ms * 0.001f;
        float test_amplitude_vel = 30.0f;  // 正弦速度幅值 (°/s)
        float test_freq_hz = 0.5f;         // 频率 Hz，降低频率便于观察
        float sine_velocity_cmd = test_amplitude_vel * sinf(2.0f * 3.14159265f * test_freq_hz * current_time_s);

        // MIT速度环参数
        mit_kp_yaw = 0.0f;    // 位置环kp暂时关闭
        mit_kd_yaw = 0.5f;   // 速度环kd

        // IMU Gyro[2] 极性校正
        // 如果电机正转时 IMU Gyro[2] 为负，需要取反
        // 当前假设：IMU Gyro[2] 与电机正转方向相反，所以取反
        float yaw_rate_corrected = -yaw_rate_deg_s;  // 极性校正后的角速度

        // 重新计算MIT力矩指令（使用正弦速度作为目标速度）
        // 公式: torque = kd * (target_vel - measure_vel)
        mit_torque_cmd_yaw = calculate_mit_torque(
            gimba_IMU_data->YawTotalAngle, yaw_world_target_deg,  // 位置项（kp=0时不生效）
            yaw_rate_corrected, sine_velocity_cmd,                 // 速度项（kd生效，使用校正后的角速度）
            mit_kp_yaw, mit_kd_yaw, 0.0f                           // 前馈暂时关闭
        );

        // ========================================
        // 使用 debug_uart6 发送速度设定值和速度反馈值
#endif
        float dbg_floats[4];
#if YAW_TORQUE_SWEEP_ENABLE
        {
            SysId_Instance_t *id = SysId_GetInstance();
            dbg_floats[0] = id->current_freq;                        // 当前扫频频率 (Hz)
            dbg_floats[1] = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE; // 实际速度 (°/s)
            dbg_floats[2] = yaw_sweep_vel_ref_dps;                   // 瞬时速度参考 (°/s)
            dbg_floats[3] = yaw_motor->measure.torque;               // 电机反馈力矩 (Nm)
        }
#else
#if PITCH_UP_SWEEP_ENABLE
        if (SysId_GetState() != SYSID_STATE_IDLE)
        {
            SysId_Instance_t *id = SysId_GetInstance();
            dbg_floats[0] = pitch_up_motor->measure.total_angle;     // 上pitch编码器原始角度 (deg)，避免下pitch运动污染
            dbg_floats[1] = pitch_base_relative_gyro_filtered_deg_s; // 上pitch IMU速度 (°/s)
            dbg_floats[2] = pitch_up_total_feedforward;              // 总前馈力矩 (Nm)
            dbg_floats[3] = id->current_freq;                        // 扫频频率 (Hz)，非扫频时为0
        }
        else
#endif
#if YAW_1HZ_KD_TEST_ENABLE
            if (yaw_1hz_test_active)
        {
            dbg_floats[0] = gimbal_cmd_recv.yaw_ref;    // 位置设定 (deg)
            dbg_floats[1] = yaw_angle_feedback_dbg_deg; // 位置反馈 (deg, 已校正极性)
            dbg_floats[2] = sine_velocity_cmd;          // 速度设定 (deg/s)
            dbg_floats[3] = yaw_rate_corrected;         // 速度反馈 (deg/s)
        }
        else
#endif
#if PITCH_2HZ_KD_TEST_ENABLE
            if (pitch_2hz_test_active)
        {
            dbg_floats[0] = gimbal_cmd_recv.pitch_ref;               // 位置设定 (deg)
            dbg_floats[1] = gimbal_base_relative_pitch_meas;         // 位置反馈 (deg)
            dbg_floats[2] = pitch_ref_dot_deg_s;                     // 速度设定 (deg/s)
            dbg_floats[3] = pitch_base_relative_gyro_filtered_deg_s; // 速度反馈 (deg/s)
        }
        else
#endif
        {
            dbg_floats[0] = sine_velocity_cmd;         // 发送设定的速度值 (°/s)
            dbg_floats[1] = yaw_rate_corrected;        // IMU反馈的实际角速度 (°/s，已校正极性)
            dbg_floats[2] = mit_torque_cmd_yaw;        // 发送的力矩指令 (Nm)
            dbg_floats[3] = yaw_motor->measure.torque; // 电机反馈力矩 (Nm)
        }
#endif
        DebugUart6_SetFloats(dbg_floats, 4); // 写入缓存
        DebugUart6_SendOnce();               // 触发 UART 发送

        // 5. 输出给 RS 电机 (确保外环是开环/力矩模式)
        RSMotorSetRef(yaw_motor, mit_torque_cmd_yaw);
    }

    // ==========================================================
    // 下Pitch (连杆二) 运动学限位保护与 MIT 控制执行
    // ==========================================================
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
        // 也就是说，下pitch当前只服务于收纳/展开/过洞等姿态状态机，而不是视觉主瞄准闭环。
        float target_speed_m1 = target_speed_planner_m1;

        // 添加由于上pitch运动带来的反作用力矩（或惯性耦合）前馈补偿
        // 上pitch加速时会给下pitch一个相反的力矩
        // 使用平滑的上Pitch目标速度作为前馈耦合，代替带有严重微分噪声的编码器速度(measure.velocity)
        // 避免下Pitch产生高频抖动并将震动传导给IMU
        // 声明外部变量(如果作用域在上面)，或者直接使用
        float upper_pitch_dynamic_coupling = 0.015f * pitch_base_relative_gyro_filtered_deg_s; // 改用滤波后的陀螺仪速度，更加平滑且物理意义更强
        float total_feedforward_m1 = pitch_down_gravity_feedforward - upper_pitch_dynamic_coupling;

        // 3. 计算力矩
        float mit_kp_m1 = 0.0; // 需要调试
        float mit_kd_m1 = 0.0; // 需要调试
        float mit_torque_cmd_m1 = calculate_mit_torque(
            pitch_down_motor->measure.position, pitch_down_joint_target_deg,
            pitch_down_motor->measure.velocity, target_speed_m1,
            mit_kp_m1, mit_kd_m1, total_feedforward_m1);

        // 4. 输出
        DMMotorSetRef(pitch_down_motor, mit_torque_cmd_m1);
    }

    // ==========================================================
    // 1. 获取传感器原始数据
    float motor1_deg = pitch_down_motor->measure.position;  // 下Pitch
    float motor2_deg = pitch_up_motor->measure.total_angle; // 上Pitch
    float imu_yaw_rad = gimba_IMU_data->Yaw;                // Yaw 弧度

    // 2. 将电机角度转换为 DH 角度 (物理映射)
    dh_q1_rad = imu_yaw_rad;

    // 下Pitch: 收纳时连杆向后平躺为 180度，电机抬起角度增加
    float q_dh2_deg = 180.0f - motor1_deg;
    dh_q2_rad = q_dh2_deg * DEGREE_2_RAD;

    // 上Pitch: 与 IK 共用同一套标定参数，避免只改一边导致 FK/IK 不一致
    float q_dh3_deg = PITCH_UP_DH_SLOPE * motor2_deg + PITCH_UP_DH_OFFSET_DEG;
    dh_q3_rad = q_dh3_deg * DEGREE_2_RAD;

    // 3. 计算正解末端坐标和解析出来的末端姿态 pitch（FK/pose 语义）
    calculate_forward_kinematics(dh_q1_rad, dh_q2_rad, dh_q3_rad, &fk_pos_x, &fk_pos_y, &fk_pos_z, &fk_pose_pitch_deg);

    // fk_pose_pitch_deg 仅保留给显式 FK/pose 调试；
    // gimbal_base_relative_pitch_meas 已在前面按“编码器反解 + 独立零偏”计算，这里不要再覆盖。
    (void)fk_pose_pitch_deg;

    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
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
