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

/* 根据robot_def.h中的macro自动计算的参数 */
#define HALF_WHEEL_BASE (WHEEL_BASE / 2.0f)     // 半轴距
#define HALF_TRACK_WIDTH (TRACK_WIDTH / 2.0f)   // 半轮距
#define PERIMETER_WHEEL (RADIUS_WHEEL * 2 * PI) // 轮子周长
#define L_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X) /1000.f)//转换为m
#define R_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X) /1000.f)//转换为m
#define ECD_ANGLE_COEF_ZF 0.08789f // (360/4096),将编码器值转化为角度制
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_ZF) // 对齐时的角度,0-360
/* 底盘应用包含的模块和信息存储,底盘是单例模式,因此不需要为底盘建立单独的结构体 */
#ifdef CHASSIS_BOARD // 如果是底盘板,使用板载IMU获取底盘转动角速度
#include "can_comm.h"
#include "ins_task.h"
static CANCommInstance *chassis_can_comm; // 双板通信CAN comm
static ENCODERInstance *yaw_encoder;
static attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD

/* ================= 自动调参专用变量开始 ================= */
// 这些变量必须全局可见，以供 pyocd 抓取
volatile uint8_t tune_finished = 0;   // 测试完成标志位：0-未完成，1-完成
volatile float tune_score = -1.0f;    // 测试得分(这里使用ITAE或绝对误差和)
volatile float tune_kp = 1.8f;        // 内存直写更新的 Kp
volatile float tune_ki = 0.1f;        // 内存直写更新的 Ki
volatile float tune_kd = 0.0f;        // 内存直写更新的 Kd
/* ================= 自动调参专用变量结束 ================= */

static power_level_e Power_Limit_Max=POWER_LEVEL_1;//POWER_LEVEL_1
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
float Wheel_Speed_Limit_Factor = 0.8f;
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
static const float Wheel_To_Core_Distance[2]={L_CENTER,R_CENTER};
static const float Wheel_Azimuth[2] = {PI, 0.0f};  // 轮组方位
static referee_info_t* referee_data; // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
static SuperCapInstance *cap;                                       // 超级电容
static Motor_Wheel_s *motor_wheel[2];
static Motor_Steer_s *motor_steer[2];
static float ref,measure;//调试用的变量 
static float chassis_wz_ref,chassis_vx_ref,chassis_vy_ref; //底盘速度目标值
static LightGateInstance *light_gate[2];
static Power_Sampling_Instance *power_sampling;
static uint32_t chassis_task_elapsed_us = 0;
static uint32_t chassis_task_elapsed_us_max = 0;
// 计算最大静摩擦力 F_max = mu * m  / 2(暂时不乘g)
const static float max_static_friction = COEF_FRICTION * ROBOT_MASS / 2.0f;

static float dt = 0;

/* 用于自旋变速策略的时间变量 */
static float t=0.3;
// 小陀螺平移坐标变换补偿参数
static const float rotate_transform_delay_s = 0.15f;
static const float rotate_wz_lpf_alpha = 0.80f;       // 越大越平滑
static const float rotate_comp_v_deadband = 0.05f;    // 平移死区(m/s),仅超出死区时启用旋转补偿
static float rotate_wz_lpf = 0.0f;
static const float find_zero_speed=-4000.0f;
static const float light_gate_error[2][2] = {
    {-41.8f, -41.8f}, // 左轮的两种误差 [left]
    {-73.1f, -73.1f}  // 右轮的两种误差 [right]
};
// static const float light_gate_error[2]={-41.8f,-69.1f}; //光电门安装误差值，单位为度
static Chassis_Velocity_s chassis_velocity;

/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */

static void Steer_Motor_Kinematics_Nearest_Transposition();

//对于舵轮，我们希望在初始化阶段让舵向电机向前，并将此时设为0度
void ChassisInit()
{
    light_gate[left] = LightGateInit(light_gate_l_Pin);
    light_gate[right] = LightGateInit(light_gate_r_Pin);
    // Power_Sampling_Init_Config_s power_sampling_config = {
    //     .can_init_config.can_handle = &hcan2,
    //     .can_init_config.tx_id = POWER_REPORT_ID,
    //     .can_init_config.rx_id = POWER_REPORT_ID, 
    // };
    // power_sampling = PowerSamplingInit(&power_sampling_config);
    PID_Init_Config_s chassis_vx_pid_config = {
        .Kp = 5.5,// 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 10,
        .MaxOut = 10000,
    };
    PID_Init_Config_s chassis_vy_pid_config = {
        .Kp = 5.5, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 10,
        .MaxOut = 10000,
    };
    PID_Init_Config_s chassis_vz_pid_config = {
        .Kp = 5.5, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0.0,
        .IntegralLimit = 3*PI,
        .MaxOut = 5000*PI,
    };
    PIDInit(&chassis_pid_x , &chassis_vx_pid_config);
    PIDInit(&chassis_pid_y , &chassis_vy_pid_config);
    PIDInit(&chassis_pid_wz, &chassis_vz_pid_config);
    Motor_Init_Config_s motor_steer_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 80, 
                .Ki = 0.0, // 0
                .Kd = 0,
                .IntegralLimit = 6000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384,
            },
            .speed_PID = {
                .Kp = 5, 
                .Ki = 1,   // 0
                .Kd = 0.0,  // 0
                .IntegralLimit = 2000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = 16384,
            },
            .current_PID = {
                .Kp = 1.8, // 0.4
                .Ki = 0.0,   // 0
                .Kd = 0.00001,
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
                .Kp = 1.7, // 0.4
                .Ki = 0.1, // 0
                .Kd = 0.0,
                .IntegralLimit = 1000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement| PID_OutputFilter,
                .MaxOut = 2000,
            },
            //@todo 待添加扭矩前馈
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
    yaw_encoder = zf_abs_encoder_Init(&hspi2);
    referee_data = UITaskInit(&huart1,&ui_data); // 裁判系统初始化,会同时初始化UI

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x52, // 超级电容默认接收id
            .rx_id = 0x52, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化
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
        tmp_velocity_y=(chassis_vy_ref + 2*Wheel_To_Core_Distance[i] * chassis_wz_ref*arm_cos_f32(Wheel_Azimuth[i]));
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
    // Slope_Direction_X = -arm_cos_f32(pitch)*arm_sin_f32(roll);
    // Slope_Direction_Y = +arm_sin_f32(pitch) * arm_cos_f32(roll);
    // Slope_Direction_Z = -arm_cos_f32(pitch) * arm_cos_f32(roll);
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
    //@todo 以下代码基于轮子不打滑的前提，故后续需要添加打滑约束
    for(int i = 0; i < 2; i++)
    {
        angle[i] = Math_Modulus_Normalization(motor_steer[i]->Now_Single_Steer_Rad + PI / 2, 2 * PI);

        // 提取公共部分：计算合成后的Y轴力分量 (考虑旋转力矩产生的切向力在Y轴的投影)
        float force_y_total = force_y + (torque_omega / Wheel_To_Core_Distance[i]) * arm_cos_f32(Wheel_Azimuth[i]);

        // 增加重力在斜坡上的分力补偿 (重力加速度g≈9.8)
        // 假设总质量 M，单轮分配到的力需要抵消重力分量
        
        // 2. 直接计算出抵消重力所需的底盘前馈补偿力 (单位可以自己换算为电流)
        // float32_t gravity_comp_x = 27 * GRAVITY_ACCEL * ratio_x;
        // float32_t gravity_comp_y = 27 * GRAVITY_ACCEL * ratio_y;
        // force_x += gravity_comp_x;
        // force_y_total += gravity_comp_y;

        // 计算合力模长 sqrt(Fx^2 + Fy_total^2)
        float force_magnitude;
        arm_sqrt_f32(force_x * force_x + force_y_total * force_y_total, &force_magnitude);
        tmp_force[i] = (force_magnitude / 2.0f * arm_cos_f32(angle[i] - atan2f(force_y_total, force_x)));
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
    
    for (int i = 0; i < 2; i++)
    {
        // 应用比例因子，确保动力学前馈不发生打滑
        float feedforward_force = tmp_force[i] * scale_factor;
        float final_current;

        if (motor_wheel[i]->motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_NORMAL)
        {
            final_current = Wheel_Speed_Limit_Factor * (motor_wheel[i]->Target_Wheel_Omega - motor_wheel[i]->motor->measure.speed_rads * RAD_2_DEGREE) + feedforward_force * RADIUS_WHEEL / 1000.0f * TORQUE_CURRENT_COEF_LK7015;
        }
        else
        {
            final_current = Wheel_Speed_Limit_Factor * (motor_wheel[i]->Target_Wheel_Omega + motor_wheel[i]->motor->measure.speed_rads * RAD_2_DEGREE) + feedforward_force * RADIUS_WHEEL / 1000.0f * TORQUE_CURRENT_COEF_LK7015;
        }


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
        motor_steer[i]->Target_Steer_Angle = motor_steer[i]->Now_Total_Steer_Angle + tmp_delta_rad * RAD_2_DEGREE;
    }
}
/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值，待添加
 * @todo 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 */
static void LimitChassisOutput()
{
    if(referee_data->GameState.game_progress == 4)
    {
        Power_Limit_Max = referee_data->GameRobotState.chassis_power_limit;

        // 如果云台发来shift按下信号(1)，并且电容能量大于20%（防止没电时超功率被罚），提升最大功率使用电容能量
        if (chassis_cmd_recv.key_shift == 1 && cap->measure.capEnergy > 20.0f) {
            Power_Limit_Max += 100.0f; // 提升功率上限允许底盘狂飙
            cap->cap_msg_tx.enableDCDC = 1; // 确保放电开启
        } else {
            // shift为0，或者电容没电时，最大功率略低于裁判系统允许最大功率，留出安全余量
            Power_Limit_Max -= 5.0f;
        }
        cap->cap_msg_tx.refereePowerLimit=referee_data->GameRobotState.chassis_power_limit; // 发送给电容的应是原始的裁判系统限制，让电容板处理控制
        cap->cap_msg_tx.refereeEnergyBuffer=referee_data->PowerHeatData.buffer_energy;
    }
    else
    {
        Power_Limit_Max = 200.0f;
        cap->cap_msg_tx.refereePowerLimit = 200; // 发送给电容的应是原始的裁判系统限制，让电容板处理控制
        cap->cap_msg_tx.refereeEnergyBuffer = 60;
    }
    Chassis_Power_Limit();
    // 完成功率限制，单位转换后进行电机参考输入设定
    for(int i=0; i<2; i++)
    {
        PowerLimitLKMotorSetRef(motor_wheel[i]->motor, motor_wheel[i]->Target_Wheel_Current);//motor_wheel[i]->Target_Wheel_Current
        PowerLimitDJIMotorSetRef(motor_steer[i]->motor, motor_steer[i]->Target_Steer_Angle);//motor_steer[i]->Target_Steer_Angle
    }
}
static float Steer_Power_Limit_Control(float steer_available_power, float steer_consume_power)
{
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
//功率限制函数
static void Chassis_Power_Limit()
{
    float available_power=Power_Limit_Max;//Power_Limit_Max
    float consume_power = 0.0f;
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
     Wheel_Factor = Wheel_Power_Limit_Control(available_power - Now_Steer_Motor_Power, wheel_consume_power);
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
     if(chassis_vx_ref==0.0f&&chassis_vy_ref==0.0f&&chassis_wz_ref==0.0f)
     {
        for(int i=0;i<2;i++)
        {
            motor_steer[i]->motor->motor_controller.angle_PID.Iout=0.0f;
            motor_wheel[i]->motor->current_PID.Iout=0.0f;
        }
    }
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
    float raw_vx=0,raw_vy=0,raw_wz=0;
    chassis_velocity.Now_chassis_vx = 0;
    chassis_velocity.Now_chassis_vy = 0;
    chassis_velocity.Now_chassis_wz = 0;
    // float velocity_y_single[2];
    // float velocity_x_single[2];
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
        Now_Motor_Power += motor_steer[i]->Now_Power + motor_wheel[i]->Now_Power;
        Now_Steer_Motor_Power += motor_steer[i]->Now_Power;
        Now_Wheel_Motor_Power += motor_wheel[i]->Now_Power;
    }
}
static void CalcOffsetAngle()
{
    // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
    static float angle;
    angle = yaw_encoder->measure.angle; // 从云台获取的当前yaw电机单圈角度
#if YAW_ECD_GREATER_THAN_2048                               // 如果大于180度
    if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
        offset_angle = -angle + YAW_ALIGN_ANGLE;
    else if (angle > 180.0f + YAW_ALIGN_ANGLE)
        offset_angle = -angle + YAW_ALIGN_ANGLE + 360.0f;
    else
        offset_angle = -angle + YAW_ALIGN_ANGLE;
#else // 小于180度
    if (angle > YAW_ALIGN_ANGLE)
        offset_angle = -angle + YAW_ALIGN_ANGLE;
    else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
        offset_angle = -angle + YAW_ALIGN_ANGLE;
    else
        offset_angle = -angle + YAW_ALIGN_ANGLE + 360.0f;
#endif
}
/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    uint64_t task_start_us = DWT_GetTimeline_us();
    static chassis_mode_e last_cmd_mode = CHASSIS_ZERO_FORCE;

    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chassis_can_comm);
    zf_abs_encoder_Acquire();
    CalcOffsetAngle();
#endif // CHASSIS_BOARD

    if (chassis_cmd_recv.chassis_mode == CHASSIS_FIND_ZERO && last_cmd_mode != CHASSIS_FIND_ZERO)
    {
        ResetSteerFindZeroState();
    }
    last_cmd_mode = chassis_cmd_recv.chassis_mode;

    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)//失能且电机找到零点
    {
        // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        PowerLimitLKMotorStop(motor_wheel[left] -> motor);
        PowerLimitLKMotorStop(motor_wheel[right] ->motor);
        PowerLimitDJIMotorStop(motor_steer[left] ->motor);
        PowerLimitDJIMotorStop(motor_steer[right]->motor);
        // ui_data.chassis_mode = CHASSIS_ZERO_FORCE;
    }
    else
    { // 正常工作
        PowerLimitLKMotorEnable(motor_wheel[left] -> motor);
        PowerLimitLKMotorEnable(motor_wheel[right]-> motor);
        PowerLimitDJIMotorEnable(motor_steer[left]-> motor);
        PowerLimitDJIMotorEnable(motor_steer[right]->motor);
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
        // ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
        // 目标为 180°，将误差归一化到 [-180°, 180°]，实现就近转向
        float err_deg = offset_angle - 180.0f;
        while (err_deg > 180.0f)  err_deg -= 360.0f;
        while (err_deg < -180.0f) err_deg += 360.0f;
        if(fabs(err_deg)<=1.0f)
        {
            chassis_feedback_data.follow_complete_flag=1;
            err_deg=0.0f;
            chassis_wz_ref = 0.0f;
        }
        else
        {
            chassis_feedback_data.follow_complete_flag=0;
            float err_rad = err_deg * DEGREE_2_RAD;
            const float k = 7.0f;
            chassis_wz_ref = -k * err_rad;  // 保持原符号约定
        }

        // 速度限幅
        if (chassis_wz_ref >  3*PI) chassis_wz_ref =  3*PI;
        if (chassis_wz_ref < -3*PI) chassis_wz_ref = -3*PI;

        // ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // wz=0;
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
        // int get_wz =get();
        chassis_wz_ref = 1.0f*PI;
        // ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    default:
        break;
    }
    
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为y,采用右手系(x指向正东时y在正北)
    
    if(chassis_cmd_recv.chassis_mode==CHASSIS_FIND_ZERO) {}
    else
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
        // 默认使用当前测量角度
        float angle_for_transform = offset_angle;
        float v_cmd_sq = chassis_cmd_recv.vx * chassis_cmd_recv.vx + chassis_cmd_recv.vy * chassis_cmd_recv.vy;
        float v_deadband_sq = rotate_comp_v_deadband * rotate_comp_v_deadband;
        bool enable_rotate_comp = (v_cmd_sq > v_deadband_sq);

        // // 在小陀螺模式下, 增加角度前馈来补偿系统延迟
        // if (chassis_cmd_recv.chassis_mode == CHASSIS_ROTATE)
        // {

        //     // 使用实际角速度(上一控制周期估计值)补偿，避免功率受限时按目标角速度过补偿
        //     rotate_wz_lpf = rotate_wz_lpf_alpha * rotate_wz_lpf +
        //                     (1.0f - rotate_wz_lpf_alpha) * chassis_velocity.Now_chassis_wz;

        //     // 加入平滑过渡的前馈权重
        //     static float comp_weight = 0.0f;
        //     if (enable_rotate_comp)
        //     {
        //         comp_weight += 0.2f; // 逐渐增加前馈
        //         if (comp_weight > 1.0f) comp_weight = 1.0f;
        //     }
        //     else
        //     {
        //         comp_weight -= 0.05f; // 逐渐减小前馈，防止骤停时的残留补偿导致侧移
        //         if (comp_weight < 0.0f) comp_weight = 0.0f;
        //     }

        //     angle_for_transform += rotate_wz_lpf * rotate_transform_delay_s * RAD_2_DEGREE * comp_weight;
        // }
        // else
        // {
        //     // 非小陀螺模式下同步滤波状态，避免模式切换瞬间跳变
        //     rotate_wz_lpf = chassis_velocity.Now_chassis_wz;
        // }

        // 使用计算出的角度进行坐标变换
        float sin_theta, cos_theta;
        cos_theta = arm_cos_f32(angle_for_transform * DEGREE_2_RAD);
        sin_theta = arm_sin_f32(angle_for_transform * DEGREE_2_RAD);
        chassis_vx_ref = (+chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta)/1000.0f;
        chassis_vy_ref  =(-chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta)/1000.0f;

        //无头的情况
        // chassis_velocity.Taget_chassis_vx = chassis_cmd_recv.vx;
        // chassis_velocity.Taget_chassis_vy = chassis_cmd_recv.vy;
        //运动学逆解
        Kinematics_Inverse_Calculate();
        //运动学正解
        EstimateSpeed();
        //无正解参与
        // chassis_velocity.Taget_chassis_vx=chassis_vx_ref;
        // chassis_velocity.Taget_chassis_vy=chassis_vy_ref;
        // chassis_velocity.Taget_chassis_wz=chassis_wz_ref;
        //有正解参与
        chassis_velocity.Taget_chassis_fx=PIDCalculate(&chassis_pid_x,chassis_velocity.Now_chassis_vx, chassis_vx_ref);
        chassis_velocity.Taget_chassis_fy=PIDCalculate(&chassis_pid_y,chassis_velocity.Now_chassis_vy, chassis_vy_ref);
        chassis_velocity.Taget_chassis_torque=PIDCalculate(&chassis_pid_wz,chassis_velocity.Now_chassis_wz, chassis_wz_ref);
        //动力学正解
        Kinematics_Dynamics_Inverse_Calculate();

        /* ================= 自动调参测试逻辑开始 ================= */
        // 将这段宏定义展开以启用调参模式。启用后底盘将无视遥控器vx指令，执行阶跃测试！
        // 建议仅在机器架空、人员安全时启用。


        #if ENABLE_AUTOTUNE_MODE
        static uint32_t tune_tick_counter = 0;
        static float total_error = 0.0f;
        static uint8_t is_ready_for_tune = 0;

        // 检查状态，等待初始化和寻零完成，并在进入ZERO_FORCE或遥控器操作后，才开始测试
        if (chassis_cmd_recv.chassis_mode != CHASSIS_FIND_ZERO &&
            (chassis_cmd_recv.chassis_mode == CHASSIS_NO_FOLLOW)) {
            is_ready_for_tune = 1;
        }
        else
        {
            is_ready_for_tune = 0;
        }

        if (tune_finished == 0 && is_ready_for_tune == 1) {
            tune_tick_counter++;

            // 覆盖模式，强制使能电机
            PowerLimitLKMotorEnable(motor_wheel[left] -> motor);
            PowerLimitLKMotorEnable(motor_wheel[right]-> motor);
            PowerLimitDJIMotorEnable(motor_steer[left]-> motor);
            PowerLimitDJIMotorEnable(motor_steer[right]->motor);
            chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW; // 伪造模式避免被其他地方关掉

            // 延迟1秒(500次循环，假设频率500Hz)等待稳定
            if (tune_tick_counter > 500) {
                // 1. 设定阶跃目标值：固定底盘Z方向角速度 wz = 1.0 rad/s
                chassis_vx_ref = 0.0f;
                chassis_vy_ref = 0.0f;
                chassis_wz_ref = PI;

                // 补充：重新调用逆运动学解算，将目标底盘速度转换为各个舵轮的 目标舵向 和 目标轮速
                Kinematics_Inverse_Calculate();

                // 强制更新PID的目标值并计算 (覆盖前面接收遥控器的逻辑)
                chassis_velocity.Taget_chassis_fx=PIDCalculate(&chassis_pid_x, chassis_velocity.Now_chassis_vx, chassis_vx_ref);
                chassis_velocity.Taget_chassis_fy=PIDCalculate(&chassis_pid_y, chassis_velocity.Now_chassis_vy, chassis_vy_ref);
                chassis_velocity.Taget_chassis_torque=PIDCalculate(&chassis_pid_wz, chassis_velocity.Now_chassis_wz, chassis_wz_ref);
                Kinematics_Dynamics_Inverse_Calculate(); // 重新计算输出

                // 2. 计算误差代价函数 (这里使用 ITAE: 时间加权绝对误差积分)
                float ref_current = motor_wheel[left]->motor->current_PID.Ref/TORQUE_CURRENT_COEF_LK7015;
                float measure_current = motor_wheel[left]->motor->measure.real_current/2048.0f*33.0f*0.28;
                float current_error = ref_current - measure_current;
                if (current_error < 0.0f) current_error = -current_error;

                // 计算相对时间 (测试从 tune_tick_counter=500 开始, 假设任务频率 1000Hz)
                float t = (tune_tick_counter - 500) * 0.001f;
                total_error += t * current_error;

                // 3. 测试持续2秒 (到第3000个tick)
                if (tune_tick_counter >= 3000) {
                    tune_score = total_error;
                    tune_finished = 1; // 通知Python脚本读取数据

                    // 恢复安全状态
                    chassis_vx_ref = 0.0f;
                }
            }
        } else if (tune_finished == 1) {
            // 测试完成后强制底盘停止
            chassis_vx_ref = 0.0f;
            chassis_vy_ref = 0.0f;
            chassis_wz_ref = 0.0f;

            // 补充：重新调用逆运动学解算使目标值归零
            Kinematics_Inverse_Calculate();

            chassis_velocity.Taget_chassis_fx=0;
            chassis_velocity.Taget_chassis_fy=0;
            chassis_velocity.Taget_chassis_torque=0;
            Kinematics_Dynamics_Inverse_Calculate();

            PowerLimitLKMotorStop(motor_wheel[left] -> motor);
            PowerLimitLKMotorStop(motor_wheel[right]-> motor);
            PowerLimitDJIMotorStop(motor_steer[left]-> motor);
            PowerLimitDJIMotorStop(motor_steer[right]->motor);
        }
        #endif
        /* ================= 自动调参测试逻辑结束 ================= */

        // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
        LimitChassisOutput();
    }
    chassis_feedback_data.chassis_level=referee_data->GameRobotState.robot_level;
    // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:red , 1:blue
    chassis_feedback_data.robot_color=referee_data->GameRobotState.robot_id > 7 ? 0 : 1;
    chassis_feedback_data.shooter_17mm_1_barrel_heat = referee_data->PowerHeatData.shooter_17mm_1_barrel_heat;
    chassis_feedback_data.initial_speed= (uint8_t)10*referee_data->ShootData.initial_speed;

    // 计算并回传云台参考系下的速度
    // offset_angle 是云台相对于底盘的夹角（度），底盘系速度变换到云台系需要反向旋转坐标系
    float sin_theta_back = arm_sin_f32(-offset_angle * DEGREE_2_RAD);
    float cos_theta_back = arm_cos_f32(-offset_angle * DEGREE_2_RAD);
    // 这里将速度单位从 m/s 转换为期望的数据缩放，假设这里乘以10变为整数
    chassis_feedback_data.real_vx = (int8_t)((chassis_velocity.Now_chassis_vx * cos_theta_back + chassis_velocity.Now_chassis_vy * sin_theta_back) * 10.0f); // 根据你的范围选择缩放
    chassis_feedback_data.real_vy = (int8_t)((-chassis_velocity.Now_chassis_vx * sin_theta_back + chassis_velocity.Now_chassis_vy * cos_theta_back) * 10.0f);


    uint32_t task_elapsed_us = (uint32_t)(DWT_GetTimeline_us() - task_start_us);
    chassis_task_elapsed_us = task_elapsed_us;
    if (task_elapsed_us > chassis_task_elapsed_us_max)
    {
        chassis_task_elapsed_us_max = task_elapsed_us;
    }

    // 默认清除可能存在的异常报错，并且确保只要系统工作DCDC就有权限介入（受上面逻辑的精细控制）
    cap->cap_msg_tx.clearError = 1;
    if (chassis_cmd_recv.key_shift == 0) {
        cap->cap_msg_tx.enableDCDC = 1; // 如果不在shift状态，平时也允许DCDC帮忙稳压，放开限制
    }
    //告诉电容板底盘这边发来的反馈消息是新的格式了，电容板要按照新的格式解析

    cap->cap_msg_tx.useNewFeedbackMessage=1;
    ui_data.Chassis_Power_Data.chassis_power_mx=cap->measure.capEnergy;
    SuperCapSend(cap);
    ref= motor_wheel[0]->Target_Wheel_Omega;
    measure=motor_wheel[0]->motor->measure.speed_rads*RAD_2_DEGREE;
    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chassis_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
