/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为y正方向;横向运动的右侧为x正方向
 * @keeper: scj
 * @version 0.1
 * @date 2025-12-29
 *
 * @copyright Copyright (c) 2022
 *
 */

#include "chassis.h"
#include "vofa.h"
#include "Chassis_Power_Ctrl.h"
/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长
#define L_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X) /1000.f)//转换为m
#define R_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X) /1000.f)//转换为m
#define RS05_YAW_CAN_TX_ID_PLACEHOLDER 0x101u
#define RS05_YAW_CAN_RX_ID 0xfdu
#define RS05_YAW_MOTOR_ID 1u
#define RS05_YAW_DAEMON_COUNT 10u
#define RS05_POSITION_MIN_RAD (-12.57f)
#define RS05_POSITION_MAX_RAD 12.57f
#define RS05_VELOCITY_MIN_RAD_S (-50.0f)
#define RS05_VELOCITY_MAX_RAD_S 50.0f
#define RS05_TORQUE_MIN_NM (-5.5f)
#define RS05_TORQUE_MAX_NM 5.5f
#define CHASSIS_FOLLOW_DEADBAND_DEG 1.0f
#define CHASSIS_FOLLOW_YAW_KP 8.0f
#define CHASSIS_FOLLOW_WZ_LIMIT_RAD_S (4.0f * PI)
#define CHASSIS_YAW_TRACK_DELAY_S 0.07f
#define CHASSIS_ROTATE_TRANSFORM_DELAY_S 0.15f
#define CHASSIS_ROTATE_WZ_LPF_ALPHA 0.80f
#define CHASSIS_ROTATE_COMP_V_DEADBAND_M_S 0.05f
#define CHASSIS_ROTATE_COMP_WEIGHT_STEP_UP 0.2f
#define CHASSIS_ROTATE_COMP_WEIGHT_STEP_DOWN 0.05f
/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
extern PowerCtrl_Info_TypeDef PowerCtrl_Info[2];
static CANCommInstance *chassis_can_comm; // 双板通信CAN comm
static attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD

typedef struct
{
    CANInstance *can_ins;
    DaemonInstance *daemon;
    uint8_t got_first_frame;
    uint8_t motor_id;
    float position_deg;
    float last_position_deg;
    float velocity_deg_s;
    float torque;
    float temperature;
    int32_t total_round;
    float total_angle_deg;
} ChassisRS05YawListener_s;

static ChassisRS05YawListener_s chassis_yaw_listener;
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD

// 智能小陀螺宏开关
// @TODO: 联调时测试基于云台相对偏角的智能小陀螺功能，根据实际装甲板的缝隙角度（当前假设4块板缝隙在45°位置）调整danger_factor的频率和相位
#define ENABLE_SMART_SPIN 1
#define ENABLE_CHASSIS_POWER_FIT 1

#if ENABLE_AUTOTUNE_MODE
/* ================= 自动调参专用变量开始 ================= */
// 这些变量必须全局可见，以供 pyocd 抓取
volatile uint8_t tune_finished = 0;   // 测试完成标志位：0-未完成，1-完成
volatile float tune_score = -1.0f;    // 测试得分(这里使用ITAE或绝对误差和)
volatile float tune_kp = 1.8f;        // 内存直写更新的 Kp
volatile float tune_ki = 0.1f;        // 内存直写更新的 Ki
volatile float tune_kd = 0.0f;        // 内存直写更新的 Kd
static uint32_t tune_tick_counter = 0;
static float tune_total_error = 0.0f;
static uint8_t is_ready_for_tune = 0;
// 新增：区分当前调参的是哪个轴 (0: vx, 1: vy, 2: wz, 3: steer_angle, 4: steer_speed, 5: steer_current)
static uint8_t tune_axis_id = 2; // 默认 wz
// 新增：记录下一次阶跃的极性，用于实现正反往复运动 (+1 或者 -1)
static float tune_step_polarity = 1.0f;
// 新增：区分自动调参模式 0=底盘PID调参, 1=调光电门零点误差, 2=舵向电机PID调参
static uint8_t tune_mode = 0;
// 舵向电机调参使用的暂存变量
static float steer_target_val = 0.0f;
static float steer_measure_val = 0.0f;
/* ================= 自动调参专用变量结束 ================= */
#endif

static float Power_Limit_Max=POWER_LEVEL_1;//POWER_LEVEL_1
static const float CHASSIS_CAP_LOW_ENERGY = 20.0f;
static const float CHASSIS_SUPER_CAP_TARGET_POWER = 130.0f;
static const float CHASSIS_SUPER_CAP_BOOST_OFF_ENERGY = 15.0f;
static const float CHASSIS_SUPER_CAP_BOOST_FULL_ENERGY = 25.0f;
static const float CHASSIS_POWER_HIGH_MARGIN = 1.0f;
static const float CHASSIS_POWER_LOW_MARGIN = 3.0f;
static const float CHASSIS_POWER_LIMIT_MIN = 0.0f;
static float chassis_true_power_history[3] = {0.0f};
static uint8_t chassis_true_power_index = 0;
static uint8_t chassis_true_power_count = 0;
static float chassis_power_limit_estimate = 0.0f;
// 舵向电机功率
static float Now_Steer_Motor_Power = 0.0f;
// 轮向电机功率
static float Now_Wheel_Motor_Power = 0.0f;
// 舵向电机功率因数
static float Steer_Factor = 0.0f;
// 轮向电机功率因数
static float Wheel_Factor = 0.0f;
// 功率
static float Now_Motor_Power = 0.0f;
// 底盘相对Odom角度
static float Angle_Pitch = 0.0f;
static float Angle_Roll = 0.0f;
// 防单轮超速系数
static float Wheel_Speed_Limit_Factor = 1.2f;
static float32_t ratio_x;
static float32_t ratio_y;
// 斜坡法向量在底盘方向向量
static float Slope_Direction_X = 0.0f;
static float Slope_Direction_Y = 0.0f;
static float Slope_Direction_Z = 1.0f;
static PIDInstance chassis_pid_x, chassis_pid_y, chassis_pid_wz; // 底盘速度环PID
static float offset_angle;
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
volatile Chassis_LiveWatch_s chassis_live_watch = {0};
static const float Wheel_To_Core_Distance[2]={L_CENTER,R_CENTER};
static const float Wheel_Azimuth[2] = {PI, 0.0f};  // 轮组方位
static referee_info_t* referee_data; // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
static SuperCapInstance *cap;                                       // 超级电容
static Motor_Wheel_s *motor_wheel[2];
static Motor_Steer_s *motor_steer[2];
static VofaInstance_s *vofa_debug; // VOFA+ debugging instance
static float ref,measure;//调试用的变量
static float chassis_wz_ref,chassis_vx_ref,chassis_vy_ref; //底盘速度目标值
static float rotate_wz_lpf;
static float rotate_comp_weight;
static LightGateInstance *light_gate[2];
static Power_Sampling_Instance *power_sampling;
// 计算最大静摩擦力 F_max = mu * m  / 2(暂时不乘g)
const static float max_static_friction = COEF_FRICTION * ROBOT_MASS / 2.0f;
static float power_predict = 0.0f; // 预测功率值
static float true_power=0;
static const float find_zero_speed=-4000.0f;
static float light_gate_error[2][2] = {
    {-42.32f, -42.3f}, // 左轮的两种误差 [left]
    {110.48f, 110.48f}  // 右轮的两种误差 [right]
};
static Chassis_Velocity_s chassis_velocity;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */

static void Steer_Motor_Kinematics_Nearest_Transposition();
static float RS05DecodeFloat(uint16_t x, float x_min, float x_max, uint8_t bits);
static void ChassisRS05YawLostCallback(void *yaw_ptr);
static void ChassisRS05YawRxCallback(CANInstance *can_ins);
static void ChassisRS05YawInit(void);
static uint8_t ChassisYawAngleReady(void);
static float ChassisGetLimitedPower(float referee_limit);
static float ChassisGetPowerBoost(void);
static void ChassisUpdatePowerPredict(void);
static float ChassisGetFusedPowerEstimate(void);

static float RS05DecodeFloat(uint16_t x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x) * span / ((float)((1u << bits) - 1u)) + offset;
}

static void ChassisRS05YawLostCallback(void *yaw_ptr)
{
    ChassisRS05YawListener_s *listener = (ChassisRS05YawListener_s *)yaw_ptr;
    listener->velocity_deg_s = 0.0f;
    listener->torque = 0.0f;
}

static void ChassisRS05YawRxCallback(CANInstance *can_ins)
{
    uint16_t tmp;
    float delta_deg;
    uint8_t *rxbuff = can_ins->rx_buff;
    ChassisRS05YawListener_s *listener = (ChassisRS05YawListener_s *)can_ins->id;

    if (can_ins->rx_len != 8u)
        return;
    if (rxbuff[0] != RS05_YAW_MOTOR_ID)
        return;

    DaemonReload(listener->daemon);
    listener->motor_id = rxbuff[0];

    if (listener->got_first_frame)
        listener->last_position_deg = listener->position_deg;

    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    listener->position_deg = RS05DecodeFloat(tmp, RS05_POSITION_MIN_RAD, RS05_POSITION_MAX_RAD, 16);
    listener->position_deg = fmodf(listener->position_deg * RAD_2_DEGREE + 360.0f, 360.0f);
    if (listener->position_deg < 0.0f)
        listener->position_deg += 360.0f;
    if (listener->position_deg >= 360.0f)
        listener->position_deg = 0.0f;

    tmp = (uint16_t)((rxbuff[3] << 4) | (rxbuff[4] >> 4));
    listener->velocity_deg_s = RS05DecodeFloat(tmp, RS05_VELOCITY_MIN_RAD_S, RS05_VELOCITY_MAX_RAD_S, 12) * RAD_2_DEGREE;

    tmp = (uint16_t)(((rxbuff[4] & 0x0F) << 8) | rxbuff[5]);
    listener->torque = RS05DecodeFloat(tmp, RS05_TORQUE_MIN_NM, RS05_TORQUE_MAX_NM, 12);

    listener->temperature = (float)((rxbuff[6] << 8) | rxbuff[7]) * 0.1f;

    if (!listener->got_first_frame)
    {
        listener->got_first_frame = 1;
        listener->last_position_deg = listener->position_deg;
        listener->total_round = 0;
        listener->total_angle_deg = listener->position_deg;
        return;
    }

    delta_deg = listener->position_deg - listener->last_position_deg;
    if (delta_deg > 180.0f)
        listener->total_round--;
    else if (delta_deg < -180.0f)
        listener->total_round++;

    listener->total_angle_deg = listener->position_deg + listener->total_round * 360.0f;
}

static void ChassisRS05YawInit(void)
{
    CAN_Init_Config_s can_config = {
        .can_handle = &hcan1,
        .tx_id = RS05_YAW_CAN_TX_ID_PLACEHOLDER,
        .rx_id = RS05_YAW_CAN_RX_ID,
        .can_module_callback = ChassisRS05YawRxCallback,
        .id = &chassis_yaw_listener,
    };
    Daemon_Init_Config_s daemon_config = {
        .reload_count = RS05_YAW_DAEMON_COUNT,
        .init_count = RS05_YAW_DAEMON_COUNT,
        .callback = ChassisRS05YawLostCallback,
        .owner_id = &chassis_yaw_listener,
    };

    memset(&chassis_yaw_listener, 0, sizeof(chassis_yaw_listener));
    chassis_yaw_listener.daemon = DaemonRegister(&daemon_config);
    chassis_yaw_listener.can_ins = CANRegister(&can_config);
}

static uint8_t ChassisYawAngleReady(void)
{
    return chassis_yaw_listener.got_first_frame && DaemonIsOnline(chassis_yaw_listener.daemon);
}

static void ChassisVofaCmdCallback(float *cmd_data, uint8_t cmd_num)
{
#if ENABLE_AUTOTUNE_MODE
    // 例如：协议约定发送4个float分别为 P, I, D 参数以及 axis_id 给相应的PID
    // 或者当发送5个float时，代表光电门调参/舵向电机调参模式： [cmd0, cmd1, cmd2, cmd3, mode]
    if (cmd_num >= 5 && cmd_data[4] > 0.5f && cmd_data[4] < 1.5f) {
        // mode = 1.0 -> 光电门调参
        tune_mode = 1;

        // 为了简化，两个边沿的误差设为一样
        light_gate_error[left][0] = cmd_data[0];
        light_gate_error[left][1] = cmd_data[0];
        light_gate_error[right][0] = cmd_data[1];
        light_gate_error[right][1] = cmd_data[1];

        // 切换极性，实现正反往复
        tune_step_polarity = -tune_step_polarity;

        // 重置测试状态
        tune_finished = 0;
        tune_tick_counter = 0;
        tune_total_error = 0.0f;
        tune_score = -1.0f;

    } else if (cmd_num >= 5 && cmd_data[4] > 1.5f && cmd_data[4] < 2.5f) {
        // mode = 2.0 -> 舵向电机调参
        tune_mode = 2;
        float p = cmd_data[0];
        float i = cmd_data[1];
        float d = cmd_data[2];
        uint8_t axis = (uint8_t)cmd_data[3]; // 3: steer_angle, 4: steer_speed, 5: steer_current

        tune_axis_id = axis;

        // 我们统一同时修改两个舵向电机的PID，测试时取 left 电机作为评估标准
        for (int m = 0; m < 2; m++) {
            PIDInstance *target_pid = NULL;
            if (axis == 3) {
                target_pid = &motor_steer[m]->motor->motor_controller.angle_PID;
                // 角度环通常只做P控，这里为了统一清零
            } else if (axis == 4) {
                target_pid = &motor_steer[m]->motor->motor_controller.speed_PID;
            } else if (axis == 5) {
                target_pid = &motor_steer[m]->motor->motor_controller.current_PID;
            }

            if (target_pid != NULL) {
                target_pid->Kp = p;
                target_pid->Ki = i;
                target_pid->Kd = d;

                target_pid->Iout = 0.0f;
                target_pid->Dout = 0.0f;
                target_pid->Pout = 0.0f;
                target_pid->Output = 0.0f;
                target_pid->Last_Measure = 0.0f;
                target_pid->Measure = 0.0f;
                target_pid->Err = 0.0f;
                target_pid->Last_Err = 0.0f;
                target_pid->Last_Last_Err = 0.0f;
                target_pid->Ref = 0.0f;
            }
        }

        tune_kp = p;
        tune_ki = i;
        tune_kd = d;

        tune_step_polarity = -tune_step_polarity;
        tune_finished = 0;
        tune_tick_counter = 0;
        tune_total_error = 0.0f;
        tune_score = -1.0f;

    } else if (cmd_num >= 5 && cmd_data[4] > 2.5f) {
        // mode = 3.0 -> RLS功率调参
        tune_mode = 3;

        float lamda = cmd_data[0];
        float p_init = cmd_data[1];

        // 重新初始化 RLS
        RLS_Init(&RLS_Power_Info, 4, 1, lamda, p_init);

        // 旋转模式 (这部分通常在外面被控制，这里只是清空一些测试状态)
        tune_finished = 0;
        tune_tick_counter = 0;
        tune_total_error = 0.0f;
        tune_score = -1.0f;

    } else if (cmd_num >= 4) {
        tune_mode = 0; // PID调参模式
        float p = cmd_data[0];
        float i = cmd_data[1];
        float d = cmd_data[2];
        uint8_t axis = (uint8_t)cmd_data[3];

        tune_axis_id = axis;
        PIDInstance *target_pid = NULL;

        if (axis == 0) { // vx
            target_pid = &chassis_pid_x;
        } else if (axis == 1) { // vy
            target_pid = &chassis_pid_y;
        } else { // wz
            target_pid = &chassis_pid_wz;
        }

        // 更新对应轴的PID
        target_pid->Kp = p;
        target_pid->Ki = i;
        target_pid->Kd = d;

        // 也可以在这里处理其他的调试变量
        tune_kp = p;
        tune_ki = i;
        tune_kd = d;

        // 收到新的PID后，清除目标PID的积分器和历史误差，保证阶跃测试环境纯净
        target_pid->Iout = 0.0f;
        target_pid->Dout = 0.0f;
        target_pid->Pout = 0.0f;
        target_pid->Output = 0.0f;
        target_pid->Last_Measure = 0.0f;
        target_pid->Measure = 0.0f;
        target_pid->Err = 0.0f;
        target_pid->Last_Err = 0.0f;
        target_pid->Last_Last_Err = 0.0f;
        target_pid->Ref = 0.0f;

        // 切换极性，实现正反往复，保证每次测试在相反方向进行
        tune_step_polarity = -tune_step_polarity;

        // 重置测试状态以进行新的测试
        tune_finished = 0;
        tune_tick_counter = 0;
        tune_total_error = 0.0f;
        tune_score = -1.0f;
    }
#endif
}

//对于舵轮，我们希望在初始化阶段让舵向电机向前，并将此时设为0度
void ChassisInit()
{
    light_gate[left] = LightGateInit(light_gate_l_Pin);
    light_gate[right] = LightGateInit(light_gate_r_Pin);
    // 电量采样初始化,如果需要的话可以打开
    // Power_Sampling_Init_Config_s power_sampling_config = {
    //     .can_init_config.can_handle = &hcan2,
    //     .can_init_config.tx_id = POWER_REPORT_ID,
    //     .can_init_config.rx_id = POWER_REPORT_ID, 
    // };
    // power_sampling = PowerSamplingInit(&power_sampling_config);
    PID_Init_Config_s chassis_vx_pid_config = {
        .Kp = 13.3,    // 0.5
        .Ki = 0.0,    // 0.1
        .Kd = 0.0,
        .IntegralLimit = 10,
        .MaxOut = 10000,
    };
    PID_Init_Config_s chassis_vy_pid_config = {
        .Kp = 13.3,  // 0.5
        .Ki = 0.0,   // 0.1
        .Kd = 0.0,
        .IntegralLimit = 10,
        .MaxOut = 10000,
    };
    PID_Init_Config_s chassis_vz_pid_config = {
        .Kp = 40,  // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0.0,
        .IntegralLimit = 100*PI,
        .MaxOut = 5000*PI,
    };
    PIDInit(&chassis_pid_x , &chassis_vx_pid_config);
    PIDInit(&chassis_pid_y , &chassis_vy_pid_config);
    PIDInit(&chassis_pid_wz, &chassis_vz_pid_config);
    Motor_Init_Config_s motor_steer_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 80.0, 
                .Ki = 0.0, // 0
                .Kd = 0.0,
                .IntegralLimit = 6000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384,
            },
            .speed_PID = {
                .Kp = 5.0, 
                .Ki = 1.0,   // 0
                .Kd = 0.0,  // 0
                .IntegralLimit = 2000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384,
            },
            .current_PID = {
                .Kp = 1.5, // 0.4
                .Ki = 0.3,   // 0
                .Kd = 0.0,
                .IntegralLimit = 1000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384,
            },
            .other_angle_feedback_ptr = NULL,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type =ANGLE_LOOP | SPEED_LOOP | CURRENT_LOOP,
            
        },
        .motor_type = M3508,
    };
    Motor_Init_Config_s motor_wheel_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .current_PID = {
                .Kp = 1.3, // 0.4
                .Ki = 0.1, // 0
                .Kd = 0.0,
                .IntegralLimit = 1000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement| PID_OutputFilter,
                .MaxOut = 1999,
            },
            //@TODO: 待添加扭矩前馈
        },
        .controller_setting_init_config = {
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = CURRENT_LOOP,
            .close_loop_type = CURRENT_LOOP,
        },
        .motor_type = LK7015,
    };
    for (int i = 0; i < 2; i++)
    {
        motor_steer[i] = (Motor_Steer_s *)malloc(sizeof(Motor_Steer_s));
        motor_steer_config.can_init_config.tx_id = i + 1;
        motor_steer_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
        motor_steer[i]->motor = PowerLimitDJIMotorInit(&motor_steer_config);
        motor_steer[i]->motor->motor_controller.other_angle_feedback_ptr=&(motor_steer[i]->Now_Total_Steer_Angle);
        motor_steer[i]->find_zero_flag = 0;
        motor_wheel[i] = (Motor_Wheel_s *)malloc(sizeof(Motor_Wheel_s));
        motor_wheel_config.can_init_config.tx_id = i + 1;
        motor_wheel_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
        motor_wheel[i]->motor = PowerLimitLKMotorInit(&motor_wheel_config);
        motor_wheel[i]->motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    }
#ifdef CHASSIS_BOARD
    ChassisRS05YawInit();
#endif
    referee_data = UITaskInit(&huart1,&ui_data); // 裁判系统初始化,会同时初始化UI

    Vofa_Init_Config_s vofa_config = {
        .usart_config = {
            .usart_handle = &huart6,
            .recv_buff_size = VOFA_RX_BUFF_SIZE, // Enough to receive JustFloat format data
        },
        .cmd_callback = ChassisVofaCmdCallback
    };
    vofa_debug = VofaInit(&vofa_config);

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x52, // 超级电容默认接收id
            .rx_id = 0x52, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化
#if ENABLE_CHASSIS_POWER_FIT
    PowerCtrl_Init(); // 底盘功率自整定初始化
#endif
    // 发布订阅初始化,如果为双板,则需要can comm来传递消息
#ifdef CHASSIS_BOARD
    Chassis_IMU_data = INS_Init(); // 底盘IMU初始化

    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x311,
            .rx_id = 0x312,
        },
        .recv_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .send_data_len = sizeof(Chassis_Upload_Data_s),
        .daemon_count = 100,
    };
    chassis_can_comm = CANCommInit(&comm_conf); // can comm初始化
#endif                                          // CHASSIS_BOARD
#ifdef ONE_BOARD // 单板控制整车,则通过pubsub来传递消息
    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
}
static void SteerAngleFeedUpdate();
static void Chassis_Power_Limit();
static void ResetSteerFindZeroState();
static void SteerFindZero()
{
    //假设舵一开始顺时针旋转，若不是，修改即可
        if(LightGateUpdate(light_gate[1])==0&&motor_steer[1]->find_zero_flag==0)
        {
            PowerLimitDJIMotorSetRef(motor_steer[1]->motor, find_zero_speed);
        }
        else if(LightGateUpdate(light_gate[1])==1&&motor_steer[1]->find_zero_flag==0)//遮挡到未遮挡
        {
            motor_steer[1]->zero_angle=motor_steer[1]->motor->measure.total_angle;
            motor_steer[1]->zero_edge_type = 1; // 记录边沿类型
            PowerLimitDJIMotorStop(motor_steer[1]->motor);
            motor_wheel[1]->motor->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
            motor_steer[1]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            PowerLimitDJIMotorSetRef(motor_steer[1]->motor, 0);
            motor_steer[1]->find_zero_flag=1;
        }
        else if(LightGateUpdate(light_gate[1])==2&&motor_steer[1]->find_zero_flag==0)//从未遮挡到遮挡
        {
            motor_steer[1]->zero_angle=motor_steer[1]->motor->measure.total_angle;
            motor_steer[1]->zero_edge_type = 0; // 记录边沿类型
            motor_steer[1]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            PowerLimitDJIMotorStop(motor_steer[1]->motor);
            PowerLimitDJIMotorSetRef(motor_steer[1]->motor, 0);
            motor_steer[1]->find_zero_flag=1;
        }
        else if(motor_steer[1]->find_zero_flag==1)
        {
            //保持当前状态，如果不设置可能会因为外层循环逻辑导致电机失去控制或被其他逻辑重置
             PowerLimitDJIMotorStop(motor_steer[1]->motor); // 或者维持 ANGLE_LOOP + Ref 0
             // 注意：这里可能需要维持 ANGLE_LOOP 模式控制位置在 0
             motor_steer[1]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
             PowerLimitDJIMotorSetRef(motor_steer[1]->motor, 0);
        }

        if(LightGateUpdate(light_gate[0])==0&&motor_steer[0]->find_zero_flag==0)
        {
            PowerLimitDJIMotorSetRef(motor_steer[0]->motor, find_zero_speed);
        }
        else if(LightGateUpdate(light_gate[0])==1&&motor_steer[0]->find_zero_flag==0)//遮挡到未遮挡
        {
            motor_steer[0]->zero_angle=motor_steer[0]->motor->measure.total_angle;
            motor_steer[0]->zero_edge_type = 1; // 记录边沿类型
            motor_steer[0]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            PowerLimitDJIMotorStop(motor_steer[0]->motor);
            motor_wheel[0]->motor->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
            PowerLimitDJIMotorSetRef(motor_steer[0]->motor, 0);
            motor_steer[0]->find_zero_flag=1;
        }
        else if(LightGateUpdate(light_gate[0])==2&&motor_steer[0]->find_zero_flag==0)//从未遮挡到遮挡
        {
            motor_steer[0]->zero_angle=motor_steer[0]->motor->measure.total_angle;
            motor_steer[0]->zero_edge_type = 0; // 记录边沿类型
            motor_steer[0]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            PowerLimitDJIMotorStop(motor_steer[0]->motor);

            PowerLimitDJIMotorSetRef(motor_steer[0]->motor, 0);
            motor_steer[0]->find_zero_flag=1;
            
        }
        else if(motor_steer[0]->find_zero_flag==1)
        {
             // 同样的，保持电机0号的状态
             motor_steer[0]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
             PowerLimitDJIMotorSetRef(motor_steer[0]->motor, 0);
        }
}

static void ResetSteerFindZeroState()
{
    for (int i = 0; i < 2; i++)
    {
        LightGateReset(light_gate[i]);
        motor_steer[i]->find_zero_flag = false;
        motor_wheel[i]->motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
        motor_steer[i]->motor->motor_settings.outer_loop_type = SPEED_LOOP;
        PowerLimitDJIMotorSetRef(motor_steer[i]->motor, 0);
        PowerLimitLKMotorSetRef(motor_wheel[i]->motor, 0);
    }
}

//编码器角度需要经过减速比才能得到真实舵向角度
static void SteerAngleFeedUpdate()
{
    for(int i=0;i<2;i++)
    {
        motor_steer[i]->Now_Total_Steer_Angle=((motor_steer[i]->motor->measure.total_angle-motor_steer[i]->zero_angle)/REDUCTION_RATIO_STEER-light_gate_error[i][motor_steer[i]->zero_edge_type]);//
        motor_steer[i]->Now_Single_Steer_Angle=Math_Modulus_Normalization( motor_steer[i]->Now_Total_Steer_Angle,360.0f);
        motor_steer[i]->Now_Total_Steer_Rad=motor_steer[i]->Now_Total_Steer_Angle*DEGREE_2_RAD;
        motor_steer[i]->Now_Single_Steer_Rad=Math_Modulus_Normalization( motor_steer[i]->Now_Single_Steer_Angle*DEGREE_2_RAD,2*PI);
    }
}


/**
 * @brief 底盘运动学逆解,统一认为舵向电机逆时针旋转时角度增加
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void Kinematics_Inverse_Calculate()
{
    for(int i=0;i<2;i++)
    {
        //目标x,y，总，三个速度
        float tmp_velocity_x, tmp_velocity_y, tmp_velocity_modulus;
        //映射到单个轮组
        tmp_velocity_y=(chassis_vy_ref + Wheel_To_Core_Distance[i] * chassis_wz_ref*arm_cos_f32(Wheel_Azimuth[i]));
        tmp_velocity_x=chassis_vx_ref;
        arm_sqrt_f32( tmp_velocity_x*tmp_velocity_x+tmp_velocity_y*tmp_velocity_y, &tmp_velocity_modulus);    
        motor_wheel[i]->Target_Wheel_Omega = tmp_velocity_modulus / RADIUS_WHEEL*1000.0f*RAD_2_DEGREE;//单位为度/s
        if (tmp_velocity_modulus == 0.0f)
        {
            // 排除除零问题
            motor_steer[i]->Target_Steer_Rad = motor_steer[i]->Now_Single_Steer_Rad;
        }
        else
        {
            // 没有除零问题
            motor_steer[i]->Target_Steer_Rad = Math_Modulus_Normalization(atan2f(tmp_velocity_y, tmp_velocity_x)-PI/2,2*PI);//目标舵向角度归一化到-PI到PI
        }
    }
    //就近转位
    Steer_Motor_Kinematics_Nearest_Transposition();
}

float32_t g_normal_mag;
static void Kinematics_Dynamics_Inverse_Calculate()
{
    float tmp_force[2];
    float force_x, force_y, torque_omega;
    force_x = chassis_velocity.Taget_chassis_fx;
    force_y = chassis_velocity.Taget_chassis_fy;
    torque_omega = chassis_velocity.Taget_chassis_torque;
    float angle[2]; // 轮组实际方向(映射到世界坐标系)

    // 已经计算好的斜坡法向量在底盘方向向量的投影
    //这个平方值避免开方，减小开销
    float32_t norm_sq = Slope_Direction_X * Slope_Direction_X +
                      Slope_Direction_Y * Slope_Direction_Y +
                      Slope_Direction_Z * Slope_Direction_Z;
    // 计算投影的缩放系数
    float32_t proj_scale = (-GRAVITY_ACCEL*Slope_Direction_Z)/(norm_sq);
    //重力在斜坡法向量上的投影
    float32_t Gravity_Proj_Normal_X=Slope_Direction_X*proj_scale;
    float32_t Gravity_Proj_Normal_Y=Slope_Direction_Y*proj_scale;
    float32_t Gravity_Proj_Normal_Z=Slope_Direction_Z*proj_scale;
    //@TODO: 以下代码基于轮子不打滑的前提，故后续需要添加打滑约束
    for(int i = 0; i < 2; i++)
    {
        angle[i] = Math_Modulus_Normalization(motor_steer[i]->Now_Single_Steer_Rad + PI / 2, 2 * PI);

        // 提取公共部分：计算合成后的Y轴力分量 (考虑旋转力矩产生的切向力在Y轴的投影)
        float force_y_total = force_y + (torque_omega / Wheel_To_Core_Distance[i]) * arm_cos_f32(Wheel_Azimuth[i]);

        // 计算合力模长 sqrt(Fx^2 + Fy_total^2)
        float force_magnitude;
        arm_sqrt_f32(force_x * force_x + force_y_total * force_y_total, &force_magnitude);
        tmp_force[i] = (force_magnitude/2.0f * arm_cos_f32(angle[i] - atan2f(force_y_total, force_x)));
    }

    // 检查并限制摩擦力
    float scale_factor = 1.0f;
    // 考虑车体姿态，即上坡时法向支持力降低导致最大静摩擦力降低
    arm_sqrt_f32(Gravity_Proj_Normal_X * Gravity_Proj_Normal_X +
                 Gravity_Proj_Normal_Y * Gravity_Proj_Normal_Y +
                 Gravity_Proj_Normal_Z * Gravity_Proj_Normal_Z,
                 &g_normal_mag);
    float current_max_static_friction = max_static_friction *g_normal_mag;
    for (int i = 0; i < 2; i++)
    {
        if (fabsf(tmp_force[i]) > current_max_static_friction)
        {
            float current_scale = current_max_static_friction / fabsf(tmp_force[i]);
            if (current_scale < scale_factor)
            {
                scale_factor = current_scale;
            }
        }
    }

    // --- 4. 应用计算出的力(前馈) ---

    float total_current_arr[2];
    float pid_current_arr[2];
    float feedforward_current_arr[2];
    float max_abs_current = 0.0f;

    for (int i = 0; i < 2; i++)
    {
        // 应用比例因子，确保动力学前馈不发生打滑
        float feedforward_force = tmp_force[i] * scale_factor;
        float pid_current;

        if (motor_wheel[i]->motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_NORMAL)
        {
            pid_current = Wheel_Speed_Limit_Factor * (motor_wheel[i]->Target_Wheel_Omega - motor_wheel[i]->motor->measure.speed_rads * RAD_2_DEGREE);
        }
        else
        {
            pid_current = Wheel_Speed_Limit_Factor * (motor_wheel[i]->Target_Wheel_Omega + motor_wheel[i]->motor->measure.speed_rads * RAD_2_DEGREE);
        }

        float feedforward_current = feedforward_force * RADIUS_WHEEL / 1000.0f * TORQUE_CURRENT_COEF_LK7015;
        float total_target_current = pid_current + feedforward_current;

        total_current_arr[i] = total_target_current;
        pid_current_arr[i] = pid_current;
        feedforward_current_arr[i] = feedforward_current;

        if (fabsf(total_target_current) > max_abs_current) {
            max_abs_current = fabsf(total_target_current);
        }
    }

    // 当其中一个轮子的目标电流超过限幅时，用同一个比例系数去缩小两个轮子的目标电流
    // 使得最大电流刚好等于限幅，保证底盘双轮的受力比例不发生改变，避免打滑或失真
    // 这里的限幅略小于PID限幅(1999)
    float CURRENT_LIMIT = 1900.0f;
    float scale = 1.0f;
    if (max_abs_current > CURRENT_LIMIT) {
        scale = CURRENT_LIMIT / max_abs_current;
    }

    for (int i = 0; i < 2; i++)
    {
        float final_current = total_current_arr[i] * scale;
        motor_wheel[i]->Target_Wheel_Current = final_current;
    }
}

/**
 * @brief 舵向电机依照轮向电机目标角速度就近转位
 *
 */
static void Steer_Motor_Kinematics_Nearest_Transposition()
{
    for(int i =0; i<2; i++)
    {
        // 1. 目标弧度与当前单圈弧度的差值(rad)
        float tmp_delta_rad = motor_steer[i]->Target_Steer_Rad -motor_steer[i]->Now_Single_Steer_Rad;
        // 2. 归一化到 [-PI, PI]
        while (tmp_delta_rad > PI)  tmp_delta_rad -= 2.0f * PI;
        while (tmp_delta_rad < -PI) tmp_delta_rad += 2.0f * PI;

        // 3. 就近转位：若超 ±90°，舵轮转补角，轮速反向
            if (tmp_delta_rad >  PI/2.0f) {
                tmp_delta_rad -= PI; 
                motor_wheel[i]->Target_Wheel_Omega = -motor_wheel[i]->Target_Wheel_Omega;
            } else if (tmp_delta_rad < -PI/2.0f) {
                tmp_delta_rad += PI;
                motor_wheel[i]->Target_Wheel_Omega = -motor_wheel[i]->Target_Wheel_Omega;
            }
        // 4. 目标舵向角设为多圈角度（度制）
        //motor_steer[i]->Target_Steer_Angle = motor_steer[i]->Now_Total_Steer_Angle + tmp_delta_rad * RAD_2_DEGREE;
    //尝试加入余弦优化
        float cos_factor = arm_cos_f32(tmp_delta_rad);
        if (cos_factor<0.0f)
        {
            cos_factor=0.0f;    
        }
        
        motor_wheel[i]->Target_Wheel_Omega *= cos_factor;
        motor_steer[i]->Target_Steer_Angle = motor_steer[i]->Now_Total_Steer_Angle + tmp_delta_rad * RAD_2_DEGREE;

    }
}
/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值，待添加
 * @TODO: 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 */
static void LimitChassisOutput()
{
    ChassisUpdatePowerPredict();
    if(referee_data->GameState.game_progress == 4)
    {
        Power_Limit_Max = ChassisGetLimitedPower(referee_data->GameRobotState.chassis_power_limit);
        if (chassis_cmd_recv.key_shift)
        {
            Power_Limit_Max += ChassisGetPowerBoost();
        }
        cap->cap_msg_tx.refereePowerLimit=referee_data->GameRobotState.chassis_power_limit; // 发送给电容的应是原始的裁判系统限制，让电容板处理控制
        cap->cap_msg_tx.refereeEnergyBuffer=referee_data->PowerHeatData.buffer_energy;
    }
    else
    {
        Power_Limit_Max = 175.0f;
        cap->cap_msg_tx.refereePowerLimit = 70.0f; // 发送给电容的应是原始的裁判系统限制，让电容板处理控制
        cap->cap_msg_tx.refereeEnergyBuffer = referee_data->PowerHeatData.buffer_energy;
    }
    Chassis_Power_Limit();
    // 完成功率限制，单位转换后进行电机参考输入设定
    for(int i=0; i<2; i++) 
    {
        PowerLimitLKMotorSetRef(motor_wheel[i]->motor, motor_wheel[i]->Target_Wheel_Current);//motor_wheel[i]->Target_Wheel_Current
        if (motor_steer[i]->motor->motor_settings.outer_loop_type == CURRENT_LOOP)
        {
            PowerLimitDJIMotorSetRef(motor_steer[i]->motor, motor_steer[i]->motor->motor_controller.pid_ref);
        }
        else
        {
            PowerLimitDJIMotorSetRef(motor_steer[i]->motor, motor_steer[i]->Target_Steer_Angle);//motor_steer[i]->Target_Steer_Angle
        }
    }
}
static float ChassisGetLimitedPower(float referee_limit)
{
    float margin = (cap->measure.capEnergy <= CHASSIS_CAP_LOW_ENERGY) ? CHASSIS_POWER_LOW_MARGIN : CHASSIS_POWER_HIGH_MARGIN;
    float limited_power = referee_limit - margin;

    if (limited_power < CHASSIS_POWER_LIMIT_MIN)
    {
        limited_power = CHASSIS_POWER_LIMIT_MIN;
    }
    return limited_power;
}

static float ChassisGetPowerBoost(void)
{
    float cap_energy = cap->measure.capEnergy;
    float boost_ratio;

    if (cap_energy <= CHASSIS_SUPER_CAP_BOOST_OFF_ENERGY)
    {
        return CHASSIS_POWER_LIMIT_MIN;
    }
    if (cap_energy >= CHASSIS_SUPER_CAP_BOOST_FULL_ENERGY)
    {
        return CHASSIS_SUPER_CAP_TARGET_POWER;
    }

    boost_ratio = (cap_energy - CHASSIS_SUPER_CAP_BOOST_OFF_ENERGY) /
                  (CHASSIS_SUPER_CAP_BOOST_FULL_ENERGY - CHASSIS_SUPER_CAP_BOOST_OFF_ENERGY);
    return CHASSIS_SUPER_CAP_TARGET_POWER * boost_ratio;
}

static void ChassisUpdatePowerPredict(void)
{
    power_predict = 2.743f + 3.057f;
    for(int i=0;i<2;i++)
    {
        float steer_torque = motor_steer[i]->motor->measure.real_current / 16384.0f * 20.0f * 0.02f;
        float steer_omega = motor_steer[i]->motor->measure.speed_aps * DEGREE_2_RAD;
        float wheel_torque = motor_wheel[i]->motor->measure.real_current / 2048.0f * 33.0f * 0.28f;
        float wheel_omega = motor_wheel[i]->motor->measure.speed_rads;

        power_predict += steer_omega * steer_torque;
        power_predict += PowerCtrl_Info[0].K1 * steer_torque * steer_torque;
        power_predict += PowerCtrl_Info[0].K2 * steer_omega * steer_omega;
        power_predict += wheel_omega * wheel_torque;
        power_predict += PowerCtrl_Info[1].K1 * wheel_torque * wheel_torque;
        power_predict += PowerCtrl_Info[1].K2 * wheel_omega * wheel_omega;
    }
}

static float ChassisGetFusedPowerEstimate(void)
{
    float true_power_sum = 0.0f;
    float true_power_average;
    float cap_low_ratio;
    float predict_weight;
    float fused_power;

    chassis_true_power_history[chassis_true_power_index] = cap->measure.chassisPower;
    chassis_true_power_index++;
    if (chassis_true_power_index >= 3)
    {
        chassis_true_power_index = 0;
    }
    if (chassis_true_power_count < 3)
    {
        chassis_true_power_count++;
    }

    for (int i = 0; i < chassis_true_power_count; i++)
    {
        true_power_sum += chassis_true_power_history[i];
    }
    true_power_average = true_power_sum / chassis_true_power_count;

    if (cap->measure.capEnergy > CHASSIS_CAP_LOW_ENERGY)
    {
        chassis_power_limit_estimate = power_predict;
        return chassis_power_limit_estimate;
    }

    cap_low_ratio = (CHASSIS_CAP_LOW_ENERGY - cap->measure.capEnergy) / CHASSIS_CAP_LOW_ENERGY;
    if (cap_low_ratio < 0.0f)
    {
        cap_low_ratio = 0.0f;
    }
    if (cap_low_ratio > 1.0f)
    {
        cap_low_ratio = 1.0f;
    }

    predict_weight = 0.45f + 0.25f * cap_low_ratio;
    fused_power = true_power_average * (1.0f - predict_weight) + power_predict * predict_weight;
    if (fused_power < power_predict)
    {
        fused_power = power_predict;
    }

    chassis_power_limit_estimate = fused_power;
    return chassis_power_limit_estimate;
}

static float Steer_Power_Limit_Control(float steer_available_power, float steer_consume_power)
{
    if (steer_available_power < 0.0f)
    {
        steer_available_power = 0.0f;
    }
    if (steer_consume_power <= steer_available_power)
    {
        // 无需功率控制
        return (1.0f);
    }
    else
    {
        // 功率分配因子计算
        return (steer_available_power / steer_consume_power);
    }
}
static float Wheel_Power_Limit_Control(float wheel_available_power, float wheel_consume_power)
{
    if (wheel_available_power < 0.0f)
    {
        wheel_available_power = 0.0f;
    }
    if (wheel_consume_power <= wheel_available_power)
    {
        // 无需功率控制
        return (1.0f);
    }
    else
    {
        // 功率分配因子计算
        return (wheel_available_power / wheel_consume_power);
    }
}
float consume_power = 0.0f;
    //功率限制函数
static void Chassis_Power_Limit()
{
#if ENABLE_CHASSIS_POWER_FIT
    PowerCtrl_IO_TypeDef io;
    io.max_chassis_power = Power_Limit_Max;
    io.actual_power = cap->measure.chassisPower; // 从超级电容获取反馈功率

    float pid_steer_err[2] = {0};
    float pid_drive_err[2] = {0};
    float fb_steer_vel[2] = {0};
    float fb_steer_curr[2] = {0};
    float fb_drive_vel[2] = {0};
    float fb_drive_curr[2] = {0};
    float pid_steer_out[2] = {0};
    float pid_drive_out[2] = {0};

    for(int i=0; i<2; i++) {
        pid_steer_err[i] = motor_steer[i]->motor->motor_controller.current_PID.Err;
        pid_drive_err[i] = motor_wheel[i]->motor->current_PID.Err;

        fb_steer_vel[i] = motor_steer[i]->motor->measure.speed_aps*DEGREE_2_RAD;
        fb_steer_curr[i] = (float)motor_steer[i]->motor->measure.real_current;

        fb_drive_vel[i] = motor_wheel[i]->motor->measure.speed_rads;
        fb_drive_curr[i] = (float)motor_wheel[i]->motor->measure.real_current;

        pid_steer_out[i] = motor_steer[i]->motor->motor_controller.current_PID.Output;
        pid_drive_out[i] = motor_wheel[i]->motor->current_PID.Output;
    }

    RLS_Process(&io,
        pid_steer_err, pid_drive_err,
        fb_steer_vel, fb_steer_curr,
        fb_drive_vel, fb_drive_curr,
        pid_steer_out, pid_drive_out
    );

    Steer_Factor = 1.0f;
    Wheel_Factor = 1.0f;
    for (int i = 0; i < 2; i++)
    {
        PowerLimitDJIMotorSetPowerFactor(motor_steer[i]->motor, 1.0f);
        PowerLimitLKMotorSetPowerFactor(motor_wheel[i]->motor, 1.0f);

        motor_wheel[i]->Target_Wheel_Current = io.output_drive[i];
        if (motor_steer[i]->motor->motor_settings.outer_loop_type == CURRENT_LOOP)
        {
            PowerLimitDJIMotorSetRef(motor_steer[i]->motor, io.output_steer[i]);
        }
    }

    if(chassis_vx_ref<=1e-3f&&chassis_vy_ref<=1e-3f&&chassis_wz_ref<=1e-3f)
    {
        for(int i=0;i<2;i++)
        {
            chassis_pid_x.Iout=0;
            chassis_pid_y.Iout=0;
            chassis_pid_wz.Iout=0;
        }
    }

    // K1, K2 已经拟合，可以通过 pyocd 抓取 PowerCtrl_Info 查看
    return;
#endif
    float available_power=Power_Limit_Max;//Power_Limit_Max
    float limit_check_power;
    consume_power = 0.0f;
    float steer_consume_power = 0.0f;
    float wheel_consume_power = 0.0f;

     float steer_power_single[2], wheel_power_single[2];

     for(int i=0;i<2;i++)
     {
         steer_power_single[i]=PowerLimitDJIMotorGetPowerEstimate(motor_steer[i]->motor);

         // 正功计入消耗, 负功计入补偿
         if (steer_power_single[i] > 0)
         {
            consume_power += steer_power_single[i];
            steer_consume_power += steer_power_single[i];
         }
         else
        {
            available_power += -steer_power_single[i];
        }
         wheel_power_single[i]=PowerLimitLKMotorGetPowerEstimate(motor_wheel[i]->motor);
        if(wheel_power_single[i] > 0)
        {
            consume_power += wheel_power_single[i];
            wheel_consume_power += wheel_power_single[i];
        }
        else
        {
            available_power += -wheel_power_single[i];
        }
     }
     limit_check_power = ChassisGetFusedPowerEstimate();
     if (cap->measure.capEnergy <= CHASSIS_CAP_LOW_ENERGY && limit_check_power > consume_power && limit_check_power > 0.0f)
     {
        available_power *= consume_power / limit_check_power;
     }
     if (available_power < CHASSIS_POWER_LIMIT_MIN)
     {
        available_power = CHASSIS_POWER_LIMIT_MIN;
     }
     //舵向电机功率限制
     Steer_Factor =Steer_Power_Limit_Control(available_power*0.6, steer_consume_power);
     for(int i=0;i<2;i++)
     {
        if (steer_power_single[i] > 0)
        {
            PowerLimitDJIMotorSetPowerFactor(motor_steer[i]->motor, Steer_Factor);
        }
        else
        {
            PowerLimitDJIMotorSetPowerFactor(motor_steer[i]->motor, 1.0f);
        }
     }
     float steer_limited_power = steer_consume_power * Steer_Factor;
#if ENABLE_CHASSIS_POWER_FIT
     Wheel_Factor = 1.0f;
     for(int i=0;i<2;i++)
     {
        PowerLimitLKMotorSetPowerFactor(motor_wheel[i]->motor, 1.0f);
     }
#else
     Wheel_Factor = Wheel_Power_Limit_Control(available_power - steer_limited_power, wheel_consume_power);
     for(int i=0;i<2;i++)
     {
        if (wheel_power_single[i] > 0)
        {
            PowerLimitLKMotorSetPowerFactor(motor_wheel[i]->motor, Wheel_Factor);
        }
        else
        {
            PowerLimitLKMotorSetPowerFactor(motor_wheel[i]->motor, 1.0f);
        }
     }
#endif
     if(chassis_vx_ref<=1e-3f&&chassis_vy_ref<=1e-3f&&chassis_wz_ref<=1e-3f)
     {
        for(int i=0;i<2;i++)
        {
            chassis_pid_x.Iout=0;
            chassis_pid_y.Iout=0;
            chassis_pid_wz.Iout=0;
        }
    }
}
static void AutoSetPid()
{
#if ENABLE_AUTOTUNE_MODE
    // 检查状态，等待初始化和寻零完成，并在进入ZERO_FORCE或遥控器操作后，才开始测试
    if (chassis_cmd_recv.chassis_mode != CHASSIS_FIND_ZERO &&
        (chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW))
    {
        is_ready_for_tune = 1;
    }
    else
    {
        is_ready_for_tune = 0;
    }

    if (tune_finished == 0 && is_ready_for_tune == 1)
    {
        tune_tick_counter++;

        // 延迟1秒(200次循环，任务频率200Hz)等待稳定
        if (tune_tick_counter > 200 && tune_tick_counter <= 600)
        {
            // 覆盖模式，强制使能电机
            PowerLimitLKMotorEnable(motor_wheel[left]->motor);
            PowerLimitLKMotorEnable(motor_wheel[right]->motor);
            PowerLimitDJIMotorEnable(motor_steer[left]->motor);
            PowerLimitDJIMotorEnable(motor_steer[right]->motor);

            if (tune_mode == 0) {
                // ================== PID 调参模式 ==================
                // 1. 设定阶跃目标值：根据当前调参的轴来设定，引入极性
                float target_vx = 0.0f;
                float target_vy = 0.0f;
                float target_wz = 0.0f;

                if (tune_axis_id == 0) {
                    target_vx = 0.4f * tune_step_polarity;
                } else if (tune_axis_id == 1) {
                    target_vy = 0.4f * tune_step_polarity;
                } else {
                    target_wz = PI * tune_step_polarity;
                }

                chassis_vx_ref = target_vx;
                chassis_vy_ref = target_vy;
                chassis_wz_ref = target_wz;

                // 重新计算PID
                chassis_velocity.Taget_chassis_fx = PIDCalculate(&chassis_pid_x, chassis_velocity.Now_chassis_vx, chassis_vx_ref);
                chassis_velocity.Taget_chassis_fy = PIDCalculate(&chassis_pid_y, chassis_velocity.Now_chassis_vy, chassis_vy_ref);
                chassis_velocity.Taget_chassis_torque = PIDCalculate(&chassis_pid_wz, chassis_velocity.Now_chassis_wz, chassis_wz_ref);

                // 重新进行运动学逆解以保证目标轮速和舵向正确
                Kinematics_Inverse_Calculate();
                // 重新进行动力学解算计算目标电流
                Kinematics_Dynamics_Inverse_Calculate();

                // 2. 计算误差代价函数 (这里使用 ITAE: 时间加权绝对误差积分)
                float axis_error = 0.0f;
                if (tune_axis_id == 0) {
                    axis_error = chassis_vx_ref - chassis_velocity.Now_chassis_vx;
                } else if (tune_axis_id == 1) {
                    axis_error = chassis_vy_ref - chassis_velocity.Now_chassis_vy;
                } else {
                    axis_error = chassis_wz_ref - chassis_velocity.Now_chassis_wz;
                }

                if (axis_error < 0.0f)
                {
                    axis_error = -axis_error;
                }

                // 计算相对时间 (测试从 tune_tick_counter=200 开始, 假设任务频率 200Hz)
                float t = (tune_tick_counter - 200) * 0.005f;
                tune_total_error += t * axis_error;
            } else if (tune_mode == 1) {
                // ================== 光电门对齐调参模式 ==================
                // 1. 设定阶跃目标：只让底盘沿 Y 轴(前后)纯平动
                chassis_vx_ref = 0.0f;
                chassis_vy_ref = 0.5f * tune_step_polarity; // 0.5m/s
                chassis_wz_ref = 0.0f;

                chassis_velocity.Taget_chassis_fx = PIDCalculate(&chassis_pid_x, chassis_velocity.Now_chassis_vx, chassis_vx_ref);
                chassis_velocity.Taget_chassis_fy = PIDCalculate(&chassis_pid_y, chassis_velocity.Now_chassis_vy, chassis_vy_ref);
                chassis_velocity.Taget_chassis_torque = PIDCalculate(&chassis_pid_wz, chassis_velocity.Now_chassis_wz, chassis_wz_ref);

                Kinematics_Inverse_Calculate();
                Kinematics_Dynamics_Inverse_Calculate();

                // 2. 评价标准：如果舵轮没对齐，跑直线时会导致底盘发生旋转或者横移。
                // 我们通过累加 Z轴真实角速度的绝对值(即发生了不该有的旋转)
                // 也可以加上 X轴速度(不该有的横移)的绝对值。
                float unpredicted_wz = Chassis_IMU_data->Gyro[2]; // 真实的IMU角速度
                if (unpredicted_wz < 0.0f) unpredicted_wz = -unpredicted_wz;

                float unpredicted_vx = chassis_velocity.Now_chassis_vx;
                if (unpredicted_vx < 0.0f) unpredicted_vx = -unpredicted_vx;

                // 另外，不对齐会导致驱动轮互相“较劲”，电流和功耗会增大。可将当前总功率作为一个惩罚项。
                float total_power = Now_Motor_Power;
                if (total_power < 0.0f) total_power = -total_power;

                // 综合代价： 主要是旋转偏差和额外功耗
                // 权重可根据实际情况调节，先给予陀螺仪旋转较大权重
                tune_total_error += (unpredicted_wz * 50.0f) + (unpredicted_vx * 20.0f) + (total_power * 0.1f);
            } else if (tune_mode == 2) {
                // ================== 舵向电机三环调参模式 ==================
                // 为了直接测试舵向电机，我们不走底盘逆解，直接给舵向电机喂参考值
                chassis_vx_ref = 0.0f;
                chassis_vy_ref = 0.0f;
                chassis_wz_ref = 0.0f;
                // 让驱动轮保持停止，避免跑飞
                for(int m=0; m<2; m++) {
                    motor_wheel[m]->Target_Wheel_Current = 0;
                    PowerLimitLKMotorSetRef(motor_wheel[m]->motor, 0);
                }

                // 取左轮测试即可
                float error = 0.0f;

                if (tune_axis_id == 3) {
                    // 角度环阶跃：目标设为 90度 (考虑到多圈，我们以当前角度为基础 + 90度)
                    // 由于极性存在，我们固定在 (zero + 90) 和 (zero - 90) 之间切换
                    float target_angle = motor_steer[left]->zero_angle + 90.0f * tune_step_polarity;
                    for(int m=0; m<2; m++) {
                        motor_steer[m]->motor->motor_settings.outer_loop_type = ANGLE_LOOP;
                        PowerLimitDJIMotorSetRef(motor_steer[m]->motor, target_angle);
                    }

                    steer_target_val = target_angle;
                    steer_measure_val = motor_steer[left]->motor->measure.total_angle;
                    error = target_angle - steer_measure_val;

                } else if (tune_axis_id == 4) {
                    // 速度环阶跃：目标设为 300度/秒 (或其他合适的速度)
                    float target_speed = 300.0f * tune_step_polarity;
                    for(int m=0; m<2; m++) {
                        motor_steer[m]->motor->motor_settings.outer_loop_type = SPEED_LOOP;
                        PowerLimitDJIMotorSetRef(motor_steer[m]->motor, target_speed);
                    }

                    steer_target_val = target_speed;
                    steer_measure_val = motor_steer[left]->motor->measure.speed_aps;
                    error = target_speed - steer_measure_val;

                } else if (tune_axis_id == 5) {
                    // 电流环阶跃：目标设为 2000
                    float target_current = 2000.0f * tune_step_polarity;
                    for(int m=0; m<2; m++) {
                        motor_steer[m]->motor->motor_settings.outer_loop_type = CURRENT_LOOP;
                        PowerLimitDJIMotorSetRef(motor_steer[m]->motor, target_current);
                    }

                    steer_target_val = target_current;
                    steer_measure_val = motor_steer[left]->motor->measure.real_current;
                    error = target_current - steer_measure_val;
                }

                if (error < 0.0f) error = -error;
                float t = (tune_tick_counter - 200) * 0.005f;
                tune_total_error += t * error;
            }
        }
        else if (tune_tick_counter > 600)
        {
            // 第3秒后：目标设为0，等待底盘完全停稳
            chassis_vx_ref = 0.0f;
            chassis_vy_ref = 0.0f;
            chassis_wz_ref = 0.0f;

            if (tune_mode == 2) {
                // 舵向电机恢复速度环，设定为 0 使其停止
                for(int m=0; m<2; m++) {
                    motor_steer[m]->motor->motor_settings.outer_loop_type = SPEED_LOOP;
                    PowerLimitDJIMotorSetRef(motor_steer[m]->motor, 0);
                    motor_wheel[m]->Target_Wheel_Current = 0;
                    PowerLimitLKMotorSetRef(motor_wheel[m]->motor, 0);
                }
            } else {
                chassis_velocity.Taget_chassis_fx = PIDCalculate(&chassis_pid_x, chassis_velocity.Now_chassis_vx, chassis_vx_ref);
                chassis_velocity.Taget_chassis_fy = PIDCalculate(&chassis_pid_y, chassis_velocity.Now_chassis_vy, chassis_vy_ref);
                chassis_velocity.Taget_chassis_torque = PIDCalculate(&chassis_pid_wz, chassis_velocity.Now_chassis_wz, chassis_wz_ref);

                Kinematics_Inverse_Calculate();
                Kinematics_Dynamics_Inverse_Calculate();
            }

            // 至少再等2秒 (到1000) 让其充分刹车，再判断对应轴的速度是否已经接近0
            if (tune_tick_counter >= 1000)
            {
                uint8_t is_stopped = 0;
                if (tune_mode == 2) {
                    // 舵向电机静止判断：速度极小
                    if (motor_steer[left]->motor->measure.speed_aps < 10 && motor_steer[left]->motor->measure.speed_aps > -10) {
                        is_stopped = 1;
                    }
                } else {
                    if (tune_axis_id == 0) {
                        is_stopped = (chassis_velocity.Now_chassis_vx < 0.02f && chassis_velocity.Now_chassis_vx > -0.02f);
                    } else if (tune_axis_id == 1) {
                        is_stopped = (chassis_velocity.Now_chassis_vy < 0.02f && chassis_velocity.Now_chassis_vy > -0.02f);
                    } else {
                        is_stopped = (chassis_velocity.Now_chassis_wz < 0.05f && chassis_velocity.Now_chassis_wz > -0.05f);
                    }
                }

                // 如果实际速度足够小才认为真正停稳，或者到达绝对超时(1400 = 7秒)强制结束
                if (is_stopped || tune_tick_counter >= 1400)
                {
                    tune_score = tune_total_error;
                    tune_finished = 1; // 此时才通知外部读取数据，进入下一组参数
                }
            }
        }
        else if (tune_mode == 3) {
            // RLS功率调参模式
            if (tune_tick_counter == 0) {
                // 开始测试，记录当前状态，如果是旋转模式，开始收集绝对误差或积分误差
                tune_total_error = 0.0f;
            }

            if (tune_tick_counter < 3000) { // 测试3秒钟
                // 累计真实功率与预测功率的误差
                float current_power_error = cap->measure.chassisPower - power_predict;
                tune_total_error += current_power_error * current_power_error; // 平方误差和
            } else if (tune_tick_counter >= 3000) {
                tune_score = tune_total_error; // 把误差当做分数
                tune_finished = 1;
            }
        }
    }
#endif
}
/** 
 * @brief 底盘电机使能函数,在寻零完成后调用,如果不使用寻零则在初始化后直接调用,确保电机进入可控状态
 */
static void ChassisEnable()
{
    PowerLimitLKMotorEnable(motor_wheel[left]->motor);
    PowerLimitLKMotorEnable(motor_wheel[right]->motor);
    PowerLimitDJIMotorEnable(motor_steer[left]->motor);
    PowerLimitDJIMotorEnable(motor_steer[right]->motor);
}
/** 
 * @brief 底盘电机禁用函数
 */
static void ChassisStop()
{
    PowerLimitLKMotorStop(motor_wheel[left]->motor);
    PowerLimitLKMotorStop(motor_wheel[right]->motor);
    PowerLimitDJIMotorStop(motor_steer[left]->motor);
    PowerLimitDJIMotorStop(motor_steer[right]->motor);
}
/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *
 */
static float pitch;
static float roll;
static void EstimateSpeed()
{
    //清零速度变量，开始正解
    chassis_velocity.Now_chassis_vx = 0;
    chassis_velocity.Now_chassis_vy = 0;
    chassis_velocity.Now_chassis_wz = 0;
    for(int i=0 ; i<2 ;i++)
    {
        float tmp_angle=0;
        float tmp_velocity=0;
        if(motor_wheel[i]->motor->motor_settings.motor_reverse_flag==MOTOR_DIRECTION_NORMAL)
        {
            tmp_velocity=motor_wheel[i]->motor->measure.speed_rads*RADIUS_WHEEL/1000.0f;//单位m/s
        }
        else
        {
            tmp_velocity=-motor_wheel[i]->motor->measure.speed_rads*RADIUS_WHEEL/1000.0f;//单位m/s
        }
        if(motor_steer[i]->Now_Single_Steer_Rad+PI/2<0)//舵轮当前角度映射到坐标系上
        {
            tmp_angle=motor_steer[i]->Now_Single_Steer_Rad+PI/2+2*PI;
        }
        else
        {
            tmp_angle=motor_steer[i]->Now_Single_Steer_Rad+PI/2;
        }
        chassis_velocity.Now_chassis_vx += tmp_velocity * arm_cos_f32(tmp_angle) / 2;
        chassis_velocity.Now_chassis_vy += tmp_velocity * arm_sin_f32(tmp_angle) / 2;
        // chassis_velocity.Now_chassis_wz -= tmp_velocity*arm_sin_f32(tmp_angle)/2*arm_cos_f32(Wheel_Azimuth[i])/Wheel_To_Core_Distance[i];
        
        // chassis_velocity.Now_chassis_vx +=tmp_velocity*arm_cos_f32(tmp_angle)/2;
        // chassis_velocity.Now_chassis_vy +=tmp_velocity*arm_sin_f32(tmp_angle)/2;
        chassis_velocity.Now_chassis_wz -=Chassis_IMU_data->Gyro[2]/2;//采集两次取平均
        // chassis_velocity.Now_chassis_wz +=tmp_velocity*arm_sin_f32(tmp_angle)/2*arm_cos_f32(Wheel_Azimuth[i])/Wheel_To_Core_Distance[i];//由电机反馈得到的底盘数据
    }
    float raw_pitch = Chassis_IMU_data->Pitch * DEGREE_2_RAD;
    if(raw_pitch <= 0) raw_pitch += PI;
    else raw_pitch -= PI;
    float raw_roll = Chassis_IMU_data->Roll * DEGREE_2_RAD;

    // IMU 向左前转 45 度即可与底盘坐标系重合。
    // 这意味着当前 IMU 坐标系相对于底盘坐标系偏右 45 度 (-45度或 -PI/4)。
    // 需要将原始的 pitch 和 roll 绕 Z 轴旋转 +45 度 (PI/4) 来对齐底盘。
    // 旋转矩阵: [cos(45) -sin(45); sin(45) cos(45)]
    float cos_45 = 0.70710678f; // cos(PI/4)
    float sin_45 = 0.70710678f; // sin(PI/4)

    // 注意：Pitch对应Y轴旋转，Roll对应X轴旋转。
    // 坐标系旋转时，相当于把(Roll, Pitch)看作一个(X, Y)向量进行旋转。
    roll  = raw_roll * cos_45 - raw_pitch * sin_45;
    pitch = raw_roll * sin_45 + raw_pitch * cos_45;

    if(isnan(pitch)||isnan(roll))
    {
        Angle_Pitch=0.0f;
        Angle_Roll=0.0f;
    }
    else
    {
        Angle_Pitch=pitch;
        Angle_Roll=roll;
    }
    ratio_x = -arm_sin_f32(roll);                      // 右侧下沉时，需要向左(-X)的补偿力
    ratio_y =  arm_sin_f32(pitch) * arm_cos_f32(roll); // 车头上扬时，需要向前(+Y)的补偿力

    //这是斜面的法向量在各个坐标轴上的分量
    Slope_Direction_X = -arm_cos_f32(pitch)*arm_sin_f32(roll);
    Slope_Direction_Y = +arm_sin_f32(pitch) * arm_cos_f32(roll);
    Slope_Direction_Z = -arm_cos_f32(pitch) * arm_cos_f32(roll);
    //计算功率值
    Now_Motor_Power = 0.0f;
    Now_Steer_Motor_Power = 0.0f;
    Now_Wheel_Motor_Power = 0.0f;
    for (int i = 0; i < 2; i++)
    {
        motor_steer[i]->Now_Power = PowerLimitDJIMotorPowerCalculate(motor_steer[i]->motor, (float)motor_steer[i]->motor->measure.real_current);
        //motor_wheel[i]->Now_Power = PowerLimitLKMotorPowerCalculate(motor_wheel[i]->motor, (float)motor_wheel[i]->motor->measure.real_current / LK_CURRENT_CMD_MAX * LK_CURRENT_MAX_A);
        Now_Motor_Power += motor_steer[i]->Now_Power + motor_wheel[i]->Now_Power;
        Now_Steer_Motor_Power += motor_steer[i]->Now_Power;
        Now_Wheel_Motor_Power += motor_wheel[i]->Now_Power;
    }
    chassis_velocity.Taget_chassis_fx=PIDCalculate(&chassis_pid_x,chassis_velocity.Now_chassis_vx, chassis_vx_ref);
    chassis_velocity.Taget_chassis_fy=PIDCalculate(&chassis_pid_y,chassis_velocity.Now_chassis_vy, chassis_vy_ref);
    chassis_velocity.Taget_chassis_torque=PIDCalculate(&chassis_pid_wz,chassis_velocity.Now_chassis_wz, chassis_wz_ref);
}

static void CalcOffsetAngle()
{
    if (!chassis_yaw_listener.got_first_frame)
    {
        offset_angle = 0.0f;
        return;
    }

    offset_angle = (chassis_yaw_listener.position_deg - YAW_CHASSIS_ALIGN_ANGLE_DEG) * YAW_CHASSIS_OFFSET_DIRECTION + YAW_CHASSIS_OFFSET_COMPENSATION_DEG;
    offset_angle = Math_Modulus_Normalization(offset_angle, 360.0f);
    if (offset_angle > 180.0f)
        offset_angle -= 360.0f;
}
static uint64_t i=0; 
/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    static chassis_mode_e last_cmd_mode = CHASSIS_ZERO_FORCE;
    uint8_t yaw_ready = 1;

    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
    offset_angle = chassis_cmd_recv.offset_angle;
#endif
#ifdef CHASSIS_BOARD
    float recv_offset_deg;
    uint8_t can_update_flag;
    can_update_flag = CANCommGetUpdateFlag(chassis_can_comm);
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chassis_can_comm);
    CalcOffsetAngle();

    recv_offset_deg = chassis_cmd_recv.offset_angle;
    yaw_ready = ChassisYawAngleReady();
    chassis_live_watch.can_update_flag = can_update_flag;
    chassis_live_watch.chassis_mode = chassis_cmd_recv.chassis_mode;
    chassis_live_watch.raw_offset_angle = recv_offset_deg;
    chassis_live_watch.offset_angle = offset_angle;
    chassis_live_watch.using_can_offset = 0;
#endif // CHASSIS_BOARD

    if (chassis_cmd_recv.chassis_mode == CHASSIS_FIND_ZERO && last_cmd_mode != CHASSIS_FIND_ZERO)
    {
        ResetSteerFindZeroState();
    }
    last_cmd_mode = chassis_cmd_recv.chassis_mode;

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)//失能且电机找到零点
    {
        // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        ChassisStop();
        ui_data.chassis_mode = CHASSIS_ZERO_FORCE;
    }
    else
    { // 正常工作
        ChassisEnable();
    }
    if( motor_steer[left]->find_zero_flag==false || motor_steer[right]->find_zero_flag==false)//
    {
        PowerLimitDJIMotorEnable(motor_steer[left]-> motor);
        PowerLimitDJIMotorEnable(motor_steer[right]->motor);
        PowerLimitLKMotorStop(motor_wheel[left] -> motor);
        PowerLimitLKMotorStop(motor_wheel[right] ->motor);
        chassis_cmd_recv.chassis_mode=CHASSIS_FIND_ZERO;
    }
    SteerAngleFeedUpdate();
    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
    case CHASSIS_FIND_ZERO:// 寻找零点
          SteerFindZero();
        break;
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
         chassis_wz_ref= 0;
        ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,让底盘前方对齐枪口方向
        {
            if (!yaw_ready)
            {
                chassis_feedback_data.follow_complete_flag = 0;
                chassis_wz_ref = 0.0f;
                ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
                break;
            }

            float err_deg = offset_angle + YAW_CHASSIS_FOLLOW_COMPENSATION_DEG;
            while (err_deg > 180.0f)  err_deg -= 360.0f;
            while (err_deg < -180.0f) err_deg += 360.0f;
            if(fabs(err_deg) <= CHASSIS_FOLLOW_DEADBAND_DEG)
            {
                chassis_feedback_data.follow_complete_flag=1;
                err_deg=0.0f;
                chassis_wz_ref = 0.0f;
            }
            else
            {
                chassis_feedback_data.follow_complete_flag=0;
                float err_rad = err_deg * DEGREE_2_RAD;
                chassis_wz_ref = CHASSIS_FOLLOW_YAW_KP * err_rad;
            }

            if (chassis_wz_ref >  CHASSIS_FOLLOW_WZ_LIMIT_RAD_S) chassis_wz_ref =  CHASSIS_FOLLOW_WZ_LIMIT_RAD_S;
            if (chassis_wz_ref < -CHASSIS_FOLLOW_WZ_LIMIT_RAD_S) chassis_wz_ref = -CHASSIS_FOLLOW_WZ_LIMIT_RAD_S;

            ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            break;
        }
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;当前wz为基于最大允许功率的变速策略
        {
#if ENABLE_SMART_SPIN
            // -------------------------------------------------------------------------
            // 方案二：基于云台相对偏角的“智能小陀螺”
            // 原理：当装甲板正对敌方（通常也就是云台正前方）时，极速转过；当装甲板缝隙正对敌方时，慢速转过。
            // -------------------------------------------------------------------------
            if(fabs(chassis_velocity.Now_chassis_wz)<=fabs(chassis_wz_ref)/5.0f)
                Power_Limit_Max=175.0f;

            // 根据不同的功率级别（受血量优先/功率优先宏影响）计算自旋上下限
            // 满级（LEVEL_10，功率100W）时：上限 4.2 PI，下限 3.6 PI
            // 最低级（LEVEL_1，功率45W/60W）时：进行等比例或线性插值缩放
            // 因为Power_Limit_Max可能大于100(电容爆发时)，需在此处将其限制在计算范围或另作处理
            // 这里将当前功率映射为 power_ratio ∈ [0.0, 1.0]，其中1.0代表满级100W
            float current_power = (float)Power_Limit_Max;
            if (current_power > 100.0f) current_power = 100.0f; // 计算自旋速度时视作最大100W

#ifdef POWER_PRIORITY
            // 功率优先模式：最低功率为 60W (LEVEL_1)
            float power_ratio = (current_power - 60.0f) / (100.0f - 60.0f);
#else
            // 血量优先模式：最低功率为 45W (LEVEL_1)
            float power_ratio = (current_power - 45.0f) / (100.0f - 45.0f);
#endif
            if (power_ratio < 0.0f) power_ratio = 0.0f;
            if (power_ratio > 1.0f) power_ratio = 1.0f;

            // 满级(ratio=1.0)时：上限 4.2 PI，下限 3.2 PI
            // 0级(ratio=0.0)时：设定一个较低的基准，比如上限 3.0 PI，下限 2.4 PI（可根据实际测试微调）
            float max_wz = (3.0f + 1.2f * power_ratio) * PI;
            float min_wz = (2.0f + 1.2f * power_ratio) * PI;

            float base_wz = (max_wz + min_wz) / 2.0f;
            float amplitude_wz = (max_wz - min_wz) / 2.0f;

            float angle_mod = PI / 4.0f;
            if (yaw_ready)
            {
                float relative_rad = offset_angle * DEGREE_2_RAD;
                angle_mod = fmodf(fabsf(relative_rad), PI / 2.0f);
            }

            // 2. 构造危险系数 (-1 到 1)
            // 当 angle_mod 接近 0 或 PI/2 (装甲板正对前方) 时，danger_factor 趋近 1 (危险，使用max_wz)
            // 当 angle_mod 接近 PI/4 (缝隙对前方) 时，danger_factor 趋近 -1 (安全，使用min_wz)
            // 注意：具体相位可能需要根据实际底盘装甲板的安装偏移角度进行微调！
            float danger_factor = arm_cos_f32(angle_mod * 4.0f);

            // 3. 计算目标转速，危险时转速快，安全（缝隙）时转速慢
            // 符号决定了旋转方向，这里保持和原代码一致取负数
            chassis_wz_ref = -(base_wz + amplitude_wz * danger_factor);

            if(fabs(chassis_velocity.Now_chassis_wz)<=PI)
                Power_Limit_Max = ChassisGetLimitedPower(Power_Limit_Max);
#else
            // 获取当前时间，用于计算正弦波相位
            // chassis_wz_ref = -4.0f * PI; // 固定转速，简化测试
            if(fabs(chassis_velocity.Now_chassis_wz)<=fabs(chassis_wz_ref)/5.0f)
            Power_Limit_Max=175.0f;
            float current_time_s = DWT_GetTimeline_s();

            float current_power = (float)Power_Limit_Max;
            if (current_power > 100.0f) current_power = 100.0f;

#ifdef POWER_PRIORITY
            float power_ratio = (current_power - 60.0f) / (100.0f - 60.0f);
#else
            float power_ratio = (current_power - 45.0f) / (100.0f - 45.0f);
#endif
            if (power_ratio < 0.0f) power_ratio = 0.0f;
            if (power_ratio > 1.0f) power_ratio = 1.0f;

            // 满级(ratio=1.0)时：上限 4.2 PI，下限 3.6 PI
            float max_wz = (3.0f + 1.2f * power_ratio) * PI;
            float min_wz = (2.4f + 1.2f * power_ratio) * PI;

            float base_wz = (max_wz + min_wz) / 2.0f;
            float amplitude_wz = (max_wz - min_wz) / 2.0f;

            // 计算当前自旋速度指令：基础转速 + 波动幅度 * 正弦波(周期2秒，即频率0.5Hz)
            // 2 * PI * f * t => f = 0.5Hz
            chassis_wz_ref =-( base_wz + amplitude_wz * arm_sin_f32(2.0f * PI * current_time_s));

            if(fabs(chassis_velocity.Now_chassis_wz)<=PI)
            Power_Limit_Max = ChassisGetLimitedPower(Power_Limit_Max);
#endif
        }
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    default:
        break;
    }
    
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为y,采用右手系(x指向正东时y在正北)
    
    if(chassis_cmd_recv.chassis_mode!=CHASSIS_FIND_ZERO)
    {
        if(motor_steer[left]->motor->daemon->temp_count==0||motor_steer[right]->motor->daemon->temp_count==0)
        {
            for(int i =0;i<2;i++)
            {
                PowerLimitDJIMotorEnable(motor_steer[i]-> motor);
                LightGateReset(light_gate[i]);
                motor_steer[i]->find_zero_flag=false;
                motor_wheel[i]->motor->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_NORMAL;
                motor_steer[i]->motor->motor_settings.outer_loop_type=SPEED_LOOP;
                PowerLimitDJIMotorSetRef(motor_steer[i]->motor, 0);
                PowerLimitLKMotorSetRef(motor_wheel[i]->motor, motor_wheel[i]->Target_Wheel_Current);
            }
        }
        // --- 坐标变换 ---
        float sin_theta, cos_theta;
        float final_offset_angle = offset_angle;
        if (yaw_ready && chassis_cmd_recv.chassis_mode == CHASSIS_ROTATE)
        {
            rotate_wz_lpf = chassis_velocity.Now_chassis_wz;
            rotate_comp_weight = 0.0f;
            final_offset_angle += YAW_CHASSIS_ROTATE_COMPENSATION_DEG;
        }
        else if (yaw_ready)
        {
            rotate_wz_lpf = chassis_velocity.Now_chassis_wz;
            rotate_comp_weight = 0.0f;
            float predict_comp_angle = chassis_velocity.Now_chassis_wz * CHASSIS_YAW_TRACK_DELAY_S * RAD_2_DEGREE;
            final_offset_angle += predict_comp_angle;
        }

        cos_theta = arm_cos_f32(final_offset_angle * DEGREE_2_RAD);
        sin_theta = arm_sin_f32(final_offset_angle * DEGREE_2_RAD);
        chassis_vx_ref = (+chassis_cmd_recv.vx * cos_theta - chassis_cmd_recv.vy * sin_theta) / 1000.0f;
        chassis_vy_ref = (+chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta) / 1000.0f;

        //无头的情况
        // chassis_velocity.Taget_chassis_vx = chassis_cmd_recv.vx;
        // chassis_velocity.Taget_chassis_vy = chassis_cmd_recv.vy;
        //运动学逆解
        Kinematics_Inverse_Calculate();
        //运动学正解
        EstimateSpeed();
        //动力学逆解
        Kinematics_Dynamics_Inverse_Calculate();

        /* ================= 自动调参测试逻辑开始 ================= */
        // 将这段宏定义展开以启用调参模式。启用后底盘将无视遥控器vx指令，执行阶跃测试！
        // 建议仅在机器架空、人员安全时启用。

        #if ENABLE_AUTOTUNE_MODE
        AutoSetPid();
        #endif
        /* ================= 自动调参测试逻辑结束 ================= */

        // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
        LimitChassisOutput();
    }
    chassis_feedback_data.robot_level=referee_data->GameRobotState.robot_level;
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:red , 1:blue
    chassis_feedback_data.robot_color=referee_data->GameRobotState.robot_id > 7 ? 0 : 1;
    chassis_feedback_data.shooter_17mm_1_barrel_heat = referee_data->PowerHeatData.shooter_17mm_1_barrel_heat;
    chassis_feedback_data.shooter_barrel_heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;
    chassis_feedback_data.shooter_barrel_cooling_value = referee_data->GameRobotState.shooter_barrel_cooling_value;
    chassis_feedback_data.initial_speed= (uint8_t)10*referee_data->ShootData.initial_speed;

    // 计算并回传云台参考系下的速度
    // offset_angle 是云台相对于底盘的夹角（度），底盘系速度变换到云台系需要反向旋转坐标系
    float feedback_offset_angle = offset_angle;
    float sin_theta_back = arm_sin_f32(-feedback_offset_angle * DEGREE_2_RAD);
    float cos_theta_back = arm_cos_f32(-feedback_offset_angle * DEGREE_2_RAD);
    // 这里将速度单位从 m/s 转换为期望的数据缩放，假设这里乘以10变为整数
    chassis_feedback_data.real_vx = (int8_t)((chassis_velocity.Now_chassis_vx * cos_theta_back + chassis_velocity.Now_chassis_vy * sin_theta_back) * 10.0f); // 根据你的范围选择缩放
    chassis_feedback_data.real_vy = (int8_t)((-chassis_velocity.Now_chassis_vx * sin_theta_back + chassis_velocity.Now_chassis_vy * cos_theta_back) * 10.0f);
    chassis_feedback_data.shooter_17mm_1_barrel_heat=referee_data->PowerHeatData.shooter_17mm_1_barrel_heat;
    chassis_feedback_data.shooter_barrel_heat_limit = referee_data->GameRobotState.shooter_barrel_heat_limit;
    chassis_feedback_data.shooter_barrel_cooling_value = referee_data->GameRobotState.shooter_barrel_cooling_value;
    if(referee_data->GameState.game_progress == 4)
    chassis_feedback_data.game_status=1;
    else
    chassis_feedback_data.game_status=0;

    cap->cap_msg_tx.clearError = 1;
    cap->cap_msg_tx.enableDCDC = 1;
    cap->cap_msg_tx.enableActiveChargingLimit = 1;
    cap->cap_msg_tx.activeChargingLimitRatio = 255;
    //告诉电容板底盘这边发来的反馈消息是新的格式了，电容板要按照新的格式解析
    cap->cap_msg_tx.useNewFeedbackMessage=1;
    ui_data.Chassis_Power_Data.chassis_power_mx=cap->measure.capEnergy;
    ui_data.cap_mode = chassis_cmd_recv.key_shift;
    if(i>=50)
    {
        SuperCapSend(cap);
        i=0;
    }
    i++;
    ref= chassis_pid_wz.Ref;
    measure=chassis_pid_wz.Measure;
    ui_data.shoot_rate=chassis_cmd_recv.shoot_rate;
    ui_data.shoot_mode=chassis_cmd_recv.load_mode;
    ui_data.hole_passing_mode=chassis_cmd_recv.hole_passing_mode;
    ui_data.vision_mode=chassis_cmd_recv.vision_mode;
    ui_data.friction_mode=chassis_cmd_recv.friction_mode;
    // 发送VOFA+调试数据
    if(vofa_debug != NULL) {
        float debug_data[6];
        debug_data[0] = Power_Limit_Max;
        debug_data[1] = cap->measure.chassisPower;
        debug_data[2] = referee_data->PowerHeatData.buffer_energy;
        debug_data[3] = cap->measure.capEnergy;
        debug_data[4] = power_predict;
        debug_data[5] = (float)chassis_cmd_recv.key_shift;
        VofaSend(vofa_debug, debug_data, 6);
    }
    true_power=cap->measure.chassisPower;
    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chassis_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
