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
#include "math.h"           // 添加math库支持sinf函数
#include <string.h>
#include "FreeRTOS.h"      // 添加FreeRTOS头文件
#include "task.h"          // 添加task头文件以使用xTaskGetTickCount和portTICK_PERIOD_MS
#include "sys_id.h"        // 添加系统辨识模块
#include "debug_uart6.h"   // 串口发送模块


static attitude_t *gimba_IMU_data; // 云台IMU数据
static RSMotorInstance *yaw_motor;
static DMMotorInstance *pitch_down_motor,*pitch_up_motor;
float pitch_base_relative_angle_deg, pitch_base_relative_gyro_deg_s;
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Subscriber_t *chassis_feedback_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息
static Chassis_Upload_Data_s chassis_feedback_data;
static BMI088Instance *bmi088; // 云台IMU
static DM_IMU_Instance_s *dm_imu; // DM_IMU实例指针
static float pitch_down_gravity_feedforward; // 用于存储下pitch重力补偿前馈值
static float pitch_up_gravity_feedforward;;  // 用于存储上pitch重力补偿前馈值
static float vision_pitch_base_relative_deg;  // 当前发送给视觉的总体 pitch（上pitch相对云台基座）
static float vision_roll;   // 当前发送给视觉的roll角度

// 说明:
// - gimbal_cmd_recv.yaw_ref* 采用世界系yaw语义
// - gimbal_cmd_recv.pitch_ref* 采用相对云台基座的pitch语义
// - 发给视觉的裸 pitch / pitch_vel 也统一为相对云台基座的pitch语义
// - 若仍需引用 FK 末端姿态 pitch，必须显式写成 fk_pose_pitch_*
static float gimbal_base_relative_pitch_meas; // 相对云台基座的pitch测量值(当前由双pitch编码器角度反解)

static float yaw_ref,yaw_measure,yaw_pout,yaw_dout,yaw_out;
static float pitch_base_relative_ref_dbg, pitch_base_relative_measure_dbg;
static float pitch_base_relative_pout_dbg, pitch_base_relative_dout_dbg, pitch_base_relative_out_dbg;

static float sine_value;
static float now_ms;

static uint8_t hole_passing_ready = 0;//过洞模式完成标志
static float pitch_base_relative_gyro_feedforward, yaw_gy_feedforward;    // pitch/yaw速度前馈，前者对应相对云台基座pitch
static float pitch_up_feedforward; // 上pitch速度前馈（由pitch_ref_dot提供）
static float pitch_torque_feedforward,yaw_torque_feedforward;//pitch和yaw力矩前馈（由ref_ddot提供）
static float pitch_up_total_feedforward; //重力补偿前馈与参考加速度力矩前馈之和
static uint8_t use_direct_pitch_ref_derivatives; // 上pitch是否优先直接使用 cmd 整形后的 pitch_ref_dot 作为目标速度
static uint8_t use_direct_yaw_ref_derivatives;   // yaw是否优先直接使用 cmd 整形后的 yaw_ref_dot 作为目标速度
static float pitch_ref_dot_deg_s;
static float yaw_ref_dot_deg_s; // 两轴拆分判断，避免手动pitch震荡时同时影响yaw策略。
static float pitch_base_relative_gyro_filtered_deg_s;

#define PITCH_DOWN_SELF_GRAVITY_FF 1.6f
#define PITCH_DOWN_UPPER_ASSEMBLY_GRAVITY_FF 6.0f
#define PITCH_UP_GRAVITY_FF 0.525f
#define PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG (gimbal_cmd_recv.pitch_base_relative_zero_offset_deg)
#define PITCH_UP_DH_SLOPE 1.0f
#define PITCH_UP_DH_OFFSET_DEG (PITCH_UP_IK_OFFSET_DEG - 180.0f)

static float map_pitch_ref_to_pitch_up_joint(float pitch_ref_deg, float pitch_down_joint_deg);
static float map_pitch_ref_to_pitch_up_joint_deployed(float pitch_ref_deg);


// ==========================================
// DH运动学正解计算所需变量
// ==========================================
static float dh_q1_rad, dh_q2_rad, dh_q3_rad;
static float fk_pos_x, fk_pos_y, fk_pos_z;
static float fk_pose_pitch_deg; // FK 正解得到的末端姿态 pitch，仅用于显式 FK/pose 语义场景

// 辅助函数: 计算单个DH矩阵并与累乘矩阵相乘，提取位置
static void calculate_forward_kinematics(float q1, float q2, float q3, float* x, float* y, float* z, float* calc_pose_pitch_deg)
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
    // 统一 FK/IK 标定关系：
    // fk_pitch = (180 - pitch_down_joint) + (PITCH_UP_DH_SLOPE * pitch_up_joint + PITCH_UP_DH_OFFSET_DEG)
    // 当前 slope 固定为 1.0，因此：
    // pitch_up_joint = pitch_ref + pitch_down_joint + PITCH_UP_IK_OFFSET_DEG
    return pitch_ref_deg + pitch_down_joint_deg + PITCH_UP_IK_OFFSET_DEG;
}
static float map_pitch_ref_to_pitch_up_joint_deployed(float pitch_ref_deg)
{
    // 用户已经确认：展开状态附近下pitch基本固定、上pitch可覆盖全部瞄准区间。
    // 因此在非过洞/展开状态下，优先使用固定展开位姿 PITCH_DOWN_DEPLOY_REF 进行映射，
    // 进一步削弱下pitch在主瞄准链中的参与。
    return pitch_ref_deg + PITCH_DOWN_DEPLOY_REF + PITCH_UP_IK_OFFSET_DEG;
}

// 辅助函数: 手动 MIT 阻抗控制力矩计算
static float calculate_mit_torque(float measure_pos, float target_pos, float measure_vel, float target_vel, float kp, float kd, float t_ff)
{
    float pos_error = target_pos - measure_pos;
    float vel_error = target_vel - measure_vel;
    return (kp * pos_error) + (kd * vel_error) + t_ff;
}

// 辅助函数: 速度规划器 (一阶低通滤波)
static float speed_planner(float current_target, float* last_target, float* planned_speed)
{
    // 这里最短路径求差对于Yaw有意义，对于Pitch直接求差也可以
    float diff = current_target - *last_target;
    if(diff > 180.0f) diff -= 360.0f;
    if(diff < -180.0f) diff += 360.0f;

    float raw_speed = diff * 500.0f; // 500Hz调用频率
    *last_target = current_target;

    // 0.05的低通滤波系数
    *planned_speed = 0.05f * raw_speed + 0.95f * (*planned_speed);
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
    gimba_IMU_data = INS_Init();                  // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    IMU_CAN_Init_Config_s dm_imu_config = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 3,
            .rx_id = 0x13,
        },
    };
    dm_imu = DM_IMU_Init(&dm_imu_config);        // 初始化DM_IMU并获取实例指针
    IMU_Mode_Set(dm_imu,DM_IMU_DataType_euler); // 设置IMU工作模式为欧拉角模式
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
            .angle_feedback_source = OTHER_FEED,//OTHER_FEED
            .speed_feedback_source = OTHER_FEED,//OTHER_FEED 
            .outer_loop_type = OPEN_LOOP, //ANGLE_LOOP
            .close_loop_type = OPEN_LOOP, //SPEED_LOOP | ANGLE_LOOP
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE, //c板陀螺仪反馈方向与电机相反！！！
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE 修改
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = RS05,
    };

    // 下面的PITCH,can2,dm4310p
    Motor_Init_Config_s pitch_down_config = {
        .can_init_config = {
            .can_handle = &hcan2, //can2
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
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag=FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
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
            .other_speed_feedback_ptr =&pitch_base_relative_gyro_deg_s,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_total_feedforward, // 重力补偿前馈与力矩前馈之和
            .speed_feedforward_ptr = &pitch_up_feedforward,//视觉发送的速度前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag=FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_AND_SPEED_FEEDFORWARD,
        },
        .motor_type = DM4310,
    };
    
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = RSMotorInit(&yaw_config);
    pitch_down_motor = DMMotorInit(&pitch_down_config);
    pitch_up_motor = DMMotorInit(&pitch_up_config);

    // pitch_down_motor->pos_limit_enable = 1;
    pitch_down_motor->pos_limit_min = 0.0f; // 下限,单位度    机械限位0度
    pitch_down_motor->pos_limit_max = 75.0f;  // 上限,单位度   机械限位80度
    // 按用户要求：取消上pitch关节的本地目标角限位，保留下pitch机械保护。
    // pitch_up_motor->pos_limit_enable = 1;
    // pitch_up_motor->pos_limit_min = -10.0f;
    // pitch_up_motor->pos_limit_max = 90.0f;

    // ==========================================
    // 初始化系统辨识模块 (上Pitch轴)
    // ==========================================
    SysId_Config_t sysid_cfg = {
        .start_freq = 0.5f,      // 起始频率 0.5 Hz
        .end_freq = 80.0f,       // 结束频率 80 Hz
        .amplitude = 0.4f,       // 幅值（单位：N.m），这里给 DM4310 1.0 N.m
        .duration = 20.0f,       // 扫频时间 20 秒
        .start_angle = 0.0f,    // 在上Pitch 30度的地方进行平衡辨识
        .max_angle = 30.0f,      // 最大允许角度 60度
        .min_angle = -30.0f        // 最小允许角度 0度
    };
    SysId_Init(&sysid_cfg);

    // 初始化串口6，发送3个float (时间, 力矩指令, 角速度响应)，不启用接收
    DebugUart6_Init(3, 2, 0);

    //vision_to_init();
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    chassis_feedback_sub = SubRegister("chassis_feedback", sizeof(Chassis_Upload_Data_s)); // 订阅底盘状态数据
}


/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{    
    static uint8_t last_reset_seq = 0;
    static float last_log_ms = 0.0f;
    now_ms = DWT_GetTimeline_ms();
    if ((now_ms - last_log_ms) >= 1000.0f)
    {
        LOGINFO("[GIMBAL] timestamp: %.3f ms", now_ms);
        last_log_ms = now_ms;
    }
    // 获取云台控制数据    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    //获取底盘上报数据
    SubGetMessage(chassis_feedback_sub, &chassis_feedback_data); // 获取底盘状态数据，主要是为了获取底盘的yaw角度用于视觉模式下的坐标变换

    if (gimbal_cmd_recv.reset_seq != last_reset_seq)  // 云台电机复位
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
        last_reset_seq = gimbal_cmd_recv.reset_seq;
    }

    //现已切换为主动模式，不再需要发送请求
    // IMU_Data_Request(dm_imu); // DM_IMU数据更新

    // 视觉侧的裸 pitch 语义已统一为“上 pitch 相对云台基座”
    vision_pitch_base_relative_deg = gimbal_base_relative_pitch_meas;
    vision_roll = dm_imu->IMU_Driver_Data.roll;
    // 更新重力补偿前馈值
    pitch_down_gravity_feedforward = calculate_pitch_down_gravity_feedforward(
        pitch_down_motor->measure.position,
        pitch_up_motor->measure.position
    );
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD); // 上pitch重力补偿前馈

    // 提取状态控制相关的局部变量
    float pitch_up_joint_target_deg = pitch_up_motor->measure.position; // 上pitch关节目标角度(由pitch_ref映射得到)
    uint8_t pitch_up_enable_mit = 0; // 是否执行上pitch的MIT力矩输出

    float pitch_down_joint_target_deg = pitch_down_motor->measure.position; // 下pitch关节目标角度(仅用于收纳/展开等机构位姿)
    uint8_t pitch_down_enable_mit = 0;

    float yaw_world_target_deg = yaw_motor->motor_controller.angle_PID.Measure; // 世界系yaw目标角度
    uint8_t yaw_enable_mit = 0;
    uint8_t pitch_control_enabled = gimbal_cmd_recv.pitch_control_enabled;

    // 根据控制模式进行参考切换和过渡:
    // - yaw_ref / yaw_ref_dot / yaw_ref_ddot 对应世界系yaw参考轨迹
    // - pitch_ref / pitch_ref_dot / pitch_ref_ddot 对应相对云台基座的pitch参考轨迹
    // - pitch_down_ref 仅用于下pitch收纳/展开等机构位姿控制
    // gimbal层只消费这些参考，不再区分其来源是视觉还是人工控制。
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
        SysId_Stop(); // 零力模式强制停掉系统辨识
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

            if(gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
            {
                // 过洞模式下下pitch仍执行机构位姿目标；上pitch继续承接pitch_ref瞄准语义
                pitch_up_joint_target_deg = map_pitch_ref_to_pitch_up_joint(gimbal_cmd_recv.pitch_ref, pitch_down_joint_target_deg);
                pitch_up_enable_mit = 1;
            }
            else
            {
                hole_passing_ready = 0;//非过洞模式,重置过洞准备标志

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

    if(yaw_motor->daemon->temp_count == 0&&pitch_down_motor->motor_daemon->temp_count == 0
       &&pitch_up_motor->motor_daemon->temp_count == 0)
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_DEAD;
        hole_passing_ready = 0;     //重置过洞完成标志
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }
    // 当前控制使用双pitch编码器反解得到的 base-relative pitch 角度（即上pitch相对云台基座），避免依赖 DM IMU 的 pitch 姿态。
    // 其中独立零偏用于把“水平姿态”对齐到 0 度，不影响 IK 常量本身。
    gimbal_base_relative_pitch_meas = pitch_up_motor->measure.position - pitch_down_motor->measure.position
                                      - PITCH_UP_IK_OFFSET_DEG - PITCH_BASE_RELATIVE_ZERO_OFFSET_DEG;
    pitch_base_relative_angle_deg = gimbal_base_relative_pitch_meas;
    pitch_base_relative_gyro_deg_s = -(dm_imu->IMU_Driver_Data.gyro[1]) * RAD_2_DEGREE; // 相对云台基座的pitch角速度当前仍使用DM IMU
    vision_pitch_base_relative_deg = gimbal_base_relative_pitch_meas;
    pitch_up_gravity_feedforward = PITCH_UP_GRAVITY_FF * cosf(gimbal_base_relative_pitch_meas * DEGREE_2_RAD);

    // 视觉链、控制链、反馈链中的裸 pitch 已统一到 base-relative 语义；
    // 若要看末端姿态 pitch，请显式使用 fk_pose_pitch_deg。

    // 对陀螺仪原始角速度进行一阶低通滤波，减少传入速度环的高频噪声
    pitch_base_relative_gyro_filtered_deg_s = 0.3f * pitch_base_relative_gyro_deg_s + 0.7f * pitch_base_relative_gyro_filtered_deg_s;

    pitch_ref_dot_deg_s = gimbal_cmd_recv.pitch_ref_dot * RAD_2_DEGREE;
    yaw_ref_dot_deg_s = gimbal_cmd_recv.yaw_ref_dot * RAD_2_DEGREE;
    if (0)
    {
        pitch_ref_dot_deg_s = 0.0f;
    }

    use_direct_pitch_ref_derivatives = isfinite(pitch_ref_dot_deg_s);
    use_direct_yaw_ref_derivatives = isfinite(yaw_ref_dot_deg_s);

    float trusted_pitch_ref_ddot = (gimbal_cmd_recv.manual_direct_ref_derivatives && isfinite(gimbal_cmd_recv.pitch_ref_ddot))
                                       ? gimbal_cmd_recv.pitch_ref_ddot
                                       : 0.0f;
    float trusted_yaw_ref_ddot = (gimbal_cmd_recv.manual_direct_ref_derivatives && isfinite(gimbal_cmd_recv.yaw_ref_ddot))
                                     ? gimbal_cmd_recv.yaw_ref_ddot
                                     : 0.0f;
    float pitch_ref_speed_valid = use_direct_pitch_ref_derivatives && fabsf(pitch_ref_dot_deg_s) > 0.01f;
    float yaw_ref_speed_valid = use_direct_yaw_ref_derivatives && fabsf(yaw_ref_dot_deg_s) > 0.01f;

    // pitch_ref_dot / pitch_ref_ddot 对应相对云台基座的pitch参考导数；yaw_ref* 对应世界系yaw参考导数。
    // cmd 负责整形后发布连续轨迹，gimbal 优先跟随其 ref_dot；仅对 ref_ddot 保持更保守的策略开关。
    pitch_base_relative_gyro_feedforward = -gimba_IMU_data->Gyro[1] * RAD_2_DEGREE;
    yaw_gy_feedforward = -gimba_IMU_data->Gyro[2] * RAD_2_DEGREE + (yaw_ref_speed_valid ? yaw_ref_dot_deg_s : 0.0f);
    pitch_up_feedforward = pitch_ref_speed_valid ? pitch_ref_dot_deg_s : 0.0f;
    pitch_torque_feedforward = trusted_pitch_ref_ddot * PITCH_INERTIA;
    yaw_torque_feedforward = -trusted_yaw_ref_ddot * YAW_INERTIA;
    pitch_up_total_feedforward = pitch_up_gravity_feedforward + pitch_torque_feedforward;


    // ==========================================================
    // 速度规划器 (共用辅助函数逻辑，去除限幅对速度规划的影响)
    // ==========================================================
    if (pitch_up_enable_mit)
    {
        // === 系统辨识接管区 ===
        SysId_State_e sysid_state = SysId_GetState();

        if (sysid_state == SYSID_STATE_SWEEP)
        {
            // 在这里获取接管系统的开环下发力矩
            // 传入: 当前角度, 当前角速度(陀螺仪), 当前计算的重力补偿前馈, dt时间
            float dt_s = 0.002f; // 500Hz调用，周期 2ms
            float sysid_open_loop_torque = SysId_Update(
                pitch_base_relative_angle_deg, // 传入相对云台基座的pitch角度
                pitch_base_relative_gyro_filtered_deg_s, // 陀螺仪 pitch 角速度
                pitch_up_gravity_feedforward, // 只给静态重力补偿
                dt_s
            );

            // 直接覆盖发出
            DMMotorSetRef(pitch_up_motor, sysid_open_loop_torque);

            // 通过串口发数据给 VOFA+
            float send_data[3];
            SysId_Instance_t* inst = SysId_GetInstance();
            send_data[0] = inst->current_time;         // x 轴: 时间 (s)
            send_data[1] = sysid_open_loop_torque;     // y1 轴: 下发指令力矩
            send_data[2] = pitch_base_relative_gyro_filtered_deg_s;          // y2 轴: 陀螺仪实际速度 (rad/s 还是 degree/s 看你的配置，这里是 degree/s)

            DebugUart6_SetFloats(send_data, 3);
            DebugUart6_SendOnce();
        }
        else
        {
            // === 正常闭环控制区 ===
            // 1. 速度规划器 (解决RC模式下无目标速度的问题)
            // 应该基于原始的 target_deg 计算，避免限幅后产生的异常冲激
            static float last_motor2_target_deg_raw = 0.0f;
            static float planned_target_speed = 0.0f;

            float target_speed_planner = speed_planner(pitch_up_joint_target_deg, &last_motor2_target_deg_raw, &planned_target_speed);


            // 优先跟随 cmd 已整形的 ref_dot；只有 ref_dot 缺失/清零时才退回本地 planner。
            float target_speed = pitch_ref_speed_valid ? pitch_ref_dot_deg_s : target_speed_planner;

            // 3. 调用封装好的 MIT 阻抗控制公式
            float mit_kp = 0.115f;
            float mit_kd = 0.012f;
            // 角度环改用编码器关节角，速度环继续使用 IMU 的 pitch 角速度，避免动态欧拉角误差进入位置误差项。
            float pitch_up_joint_meas_deg = pitch_up_motor->measure.position;

            // pitch_up_total_feedforward 已通过 DM 电机控制器的 current_feedforward_ptr 注入，
            // 这里的 MIT 力矩只保留位置/速度误差项，避免前馈被重复叠加后在向下运动时顶出异响和振荡。
            float mit_torque_cmd = calculate_mit_torque(
                pitch_up_joint_meas_deg, pitch_up_joint_target_deg,
                pitch_base_relative_gyro_filtered_deg_s, target_speed, // 使用滤波后的 IMU pitch 角速度
                mit_kp, mit_kd, 0.0f
            );

            if (target_speed >= 0.0f)
            {
                mit_torque_cmd += 0.12f;
            }
            else
            {
                mit_torque_cmd += 0.04f;
            }

            // 如果处于准备状态，并且到了目标点附近，就开始扫频！
            if (sysid_state == SYSID_STATE_PREPARE &&
                fabsf(pitch_base_relative_angle_deg - SysId_GetInstance()->config.start_angle) < 5.0f)
            {
                LOGINFO("[SYSID] enter sweep at %.3f ms, angle=%.3f, start=%.3f", DWT_GetTimeline_ms(), pitch_base_relative_angle_deg, SysId_GetInstance()->config.start_angle);
                SysId_SetState(SYSID_STATE_SWEEP);
            }

            // 4. 覆盖发送目标力矩
            DMMotorSetRef(pitch_up_motor, mit_torque_cmd);
        }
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

        float target_speed_planner_yaw = speed_planner(yaw_world_target_deg, &last_yaw_target_deg, &planned_target_speed_yaw);

        // 优先跟随 cmd 已整形的 ref_dot；只有 ref_dot 缺失/清零时才退回本地 planner。
        float target_speed_yaw = yaw_ref_speed_valid ? yaw_ref_dot_deg_s : target_speed_planner_yaw;

        // 2. 准备 MIT 公式参数
        float mit_kp_yaw = 0.07f; // 需要调试
        float mit_kd_yaw = 0.017f; // 需要调试

        // 注意 IMU 反馈极性可能与电机相反，确保减去的是同向真实角速度
        // yaw_ref / yaw_ref_dot / yaw_ref_ddot 均以世界系yaw定义
        float mit_torque_cmd_yaw = calculate_mit_torque(
            gimba_IMU_data->YawTotalAngle, yaw_world_target_deg,
            gimba_IMU_data->Gyro[2] * RAD_2_DEGREE, target_speed_yaw,
            mit_kp_yaw, mit_kd_yaw, yaw_torque_feedforward
        );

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

        float target_speed_planner_m1 = speed_planner(pitch_down_joint_target_deg, &last_motor1_target_deg_raw, &planned_target_speed_m1);

        // 1. 限位保护 (非常重要，防止超行程)
        if(pitch_down_joint_target_deg > pitch_down_motor->pos_limit_max) pitch_down_joint_target_deg = pitch_down_motor->pos_limit_max;
        if(pitch_down_joint_target_deg < pitch_down_motor->pos_limit_min) pitch_down_joint_target_deg = pitch_down_motor->pos_limit_min;

        // 下pitch主要执行 pitch_down_ref 对应的机构位姿目标，一般不直接使用视觉pitch动态前馈
        // 也就是说，下pitch当前只服务于收纳/展开/过洞等姿态状态机，而不是视觉主瞄准闭环。
        float target_speed_m1 = target_speed_planner_m1;

        // 添加由于上pitch运动带来的反作用力矩（或惯性耦合）前馈补偿
        // 上pitch加速时会给下pitch一个相反的力矩
        // 使用平滑的上Pitch目标速度作为前馈耦合，代替带有严重微分噪声的编码器速度(measure.velocity)
        // 避免下Pitch产生高频抖动并将震动传导给IMU
        extern float planned_target_speed; // 声明外部变量(如果作用域在上面)，或者直接使用
        float upper_pitch_dynamic_coupling = 0.015f * pitch_base_relative_gyro_filtered_deg_s; // 改用滤波后的陀螺仪速度，更加平滑且物理意义更强
        float total_feedforward_m1 = pitch_down_gravity_feedforward - upper_pitch_dynamic_coupling;

        // 3. 计算力矩
        float mit_kp_m1 = 0.7; // 需要调试
        float mit_kd_m1 = 0.04; // 需要调试
        float mit_torque_cmd_m1 = calculate_mit_torque(
            pitch_down_motor->measure.position, pitch_down_joint_target_deg,
            pitch_down_motor->measure.velocity, target_speed_m1,
            mit_kp_m1, mit_kd_m1, total_feedforward_m1
        );

        // 4. 输出
        DMMotorSetRef(pitch_down_motor, mit_torque_cmd_m1);
    }

    // ==========================================================
    // 1. 获取传感器原始数据
    float motor1_deg = pitch_down_motor->measure.position; // 下Pitch
    float motor2_deg = pitch_up_motor->measure.position;   // 上Pitch
    float imu_yaw_rad = gimba_IMU_data->Yaw;              // Yaw 弧度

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
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.position;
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
