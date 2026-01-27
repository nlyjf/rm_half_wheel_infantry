/**
 * @file chassis.c
 * @author NeoZeng neozng1@hnu.edu.cn
 * @brief 底盘应用,负责接收robot_cmd的控制命令并根据命令进行运动学解算,得到输出
 *        注意底盘采取右手系,对于平面视图,底盘纵向运动的正前方为y正方向;横向运动的左侧为x正方向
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
ENCODERInstance *yaw_encoder;
attitude_t *Chassis_IMU_data;
#endif // CHASSIS_BOARD
#ifdef ONE_BOARD
static Publisher_t *chassis_pub;                    // 用于发布底盘的数据
static Subscriber_t *chassis_sub;                   // 用于订阅底盘的控制命令
#endif                                              // !ONE_BOARD
static float offset_angle;
static Chassis_Ctrl_Cmd_s chassis_cmd_recv;         // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data; // 底盘回传的反馈数据
static const float Wheel_To_Core_Distance[2]={L_CENTER,R_CENTER};
static const float Wheel_Azimuth[2] = {PI, 0.0f};   // 舵轮轮组与y轴正方向夹角
static referee_info_t* referee_data; // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据，将底盘中的数据传入此结构体的对应变量中，UI会自动检测是否变化，对应显示UI
static PIDInstance chassis_pid_x, chassis_pid_y, chassis_pid_wz; // 底盘速度环PID
static SuperCapInstance *cap;                                       // 超级电容
static Motor_Wheel_s *motor_wheel[2];
static Motor_Steer_s *motor_steer[2];
static float power,current,rads,estimatepower;
static float measure;
attitude_t *Chassis_IMU_data;
static float chassis_wz_ref,chassis_vx_ref,chassis_vy_ref; //底盘角速度目标值
static LightGateInstance *light_gate[2];
static Power_Sampling_Instance *power_sampling;
static float dt = 0;
/* 用于自旋变速策略的时间变量 */
static const float find_zero_speed=3500.0f;
static const float light_gate_error[2]={-51.58f,-72.2f}; //光电门安装误差值，单位为度-51.58f,-72.2f
static Chassis_Velocity_s chassis_velocity;
static float A  = 2.07422318439;
static float k1 = -0.156289861067;
static float k2 = 0.386601269279;
static float k3 = -0.0103325344967;
static float k4 = 9.20088198768e-06;
static float k5 = 0.0869528819673;
/* 私有函数计算的中介变量,设为静态避免参数传递的开销 */

static void Steer_Motor_Kinematics_Nearest_Transposition();
static  float t=0;
static float my_sin(void)
{
    t =DWT_GetTimeline_s();
    if(t<=20)
    return 0;
    else 
    return 3000*arm_sin_f32(2.0f*PI/20.0f*t);
}
//对于舵轮，我们希望在初始化阶段让舵向电机向前，并将此时设为0度
void ChassisInit()
{
    light_gate[left] = LightGateInit(light_gate_l_Pin);
    light_gate[right] = LightGateInit(light_gate_r_Pin);
    Power_Sampling_Init_Config_s power_sampling_config = {
        .can_init_config.can_handle = &hcan2,
        .can_init_config.tx_id = POWER_REPORT_ID,
        .can_init_config.rx_id = POWER_REPORT_ID, 
        .target_tx_time =0.5f,
    };
    power_sampling = PowerSamplingInit(&power_sampling_config);
    PID_Init_Config_s chassis_vx_pid_config = {
        .Kp = 0.2,// 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 4,
        .MaxOut = 10,
    };
    PID_Init_Config_s chassis_vy_pid_config = {
        .Kp = 0.2, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 4,
        .MaxOut = 10,
    };
    PID_Init_Config_s chassis_vz_pid_config = {
        .Kp = 0.2, // 0.5
        .Ki = 0,   // 0.1
        .Kd = 0,
        .IntegralLimit = 3*PI,
        .MaxOut = 10*PI,
    };
    PIDInit(&chassis_pid_x , &chassis_vx_pid_config);
    PIDInit(&chassis_pid_y , &chassis_vy_pid_config);
    PIDInit(&chassis_pid_wz, &chassis_vz_pid_config);
    Motor_Init_Config_s motor_steer_config = {
        .can_init_config.can_handle = &hcan2,
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 120, 
                .Ki = 2.0, // 0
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
                .MaxOut = 3500,
            },
            .current_PID = {
                .Kp = 1.8, // 0.4
                .Ki = 0,   // 0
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
            .speed_PID = {
                .Kp = 2.2, // 4.5
                .Ki = 1.2, // 0
                .Kd = 0, // 0
                .IntegralLimit = 2000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement|PID_OutputFilter,
                .MaxOut = 4380,
            },
            .current_PID = {
                .Kp = 1.8, // 0.4
                .Ki = 0.2, // 0
                .Kd = 0,
                .IntegralLimit = 2000,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement| PID_OutputFilter,
                .MaxOut = 2000,
            },
        },
        .controller_setting_init_config = {
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
        },
        .motor_type = LK7015,
    };
    for (int i = 0; i < 2; i++)
    {
        motor_steer[i] = (Motor_Steer_s *)malloc(sizeof(Motor_Steer_s));
        motor_steer_config.can_init_config.tx_id = i + 1;
        motor_steer_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
        motor_steer[i]->motor = DJIMotorInit(&motor_steer_config);
        motor_steer[i]->motor->motor_controller.other_angle_feedback_ptr=&(motor_steer[i]->Now_Total_Steer_Angle);
        motor_steer[i]->find_zero_flag = 0;
        motor_wheel[i] = (Motor_Wheel_s *)malloc(sizeof(Motor_Wheel_s));
        motor_wheel_config.can_init_config.tx_id = i + 1;
        motor_wheel_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
        motor_wheel[i]->motor = LKMotorInit(&motor_wheel_config);
        motor_wheel[i]->motor->motor_settings.motor_reverse_flag = MOTOR_DIRECTION_NORMAL; 
    }
    yaw_encoder = zf_abs_encoder_Init(&hspi2);
    // referee_data = UITaskInit(&huart6,&ui_data); // 裁判系统初始化,会同时初始化UI

    SuperCap_Init_Config_s cap_conf = {
        .can_config = {
            .can_handle = &hcan2,
            .tx_id = 0x52, // 超级电容默认接收id
            .rx_id = 0x52, // 超级电容默认发送id,注意tx和rx在其他人看来是反的
        }};
    cap = SuperCapInit(&cap_conf); // 超级电容初始化
    //这里需要读取光电门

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
static void SteerFindZero()
{
    //假设舵一开始顺时针旋转，若不是，修改即可
        if(LightGateUpdate(light_gate[1])==0&&motor_steer[1]->find_zero_flag==0)
        {
            DJIMotorSetRef(motor_steer[1]->motor, find_zero_speed);
        }
        else if(LightGateUpdate(light_gate[1])==1&&motor_steer[1]->find_zero_flag==0)//遮挡到未遮挡
        {
            motor_steer[1]->zero_angle=motor_steer[1]->motor->measure.total_angle;
            DJIMotorStop(motor_steer[1]->motor);
            motor_wheel[1]->motor->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;

            motor_steer[1]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            DJIMotorSetRef(motor_steer[1]->motor, 0);

            motor_steer[1]->find_zero_flag=1;
        }
        else if(LightGateUpdate(light_gate[1])==2&&motor_steer[1]->find_zero_flag==0)
        {
            motor_steer[1]->zero_angle=motor_steer[1]->motor->measure.total_angle;
            motor_steer[1]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            DJIMotorStop(motor_steer[1]->motor);
            DJIMotorSetRef(motor_steer[1]->motor, 0);
            motor_steer[1]->find_zero_flag=1;
        }
        else if(motor_steer[1]->find_zero_flag==1)
        {
            DJIMotorStop(motor_steer[1]->motor);
            DJIMotorSetRef(motor_steer[1]->motor, 0);
        }

        if(LightGateUpdate(light_gate[0])==0&&motor_steer[0]->find_zero_flag==0)
        {
            DJIMotorSetRef(motor_steer[0]->motor, find_zero_speed);
        }
        else if(LightGateUpdate(light_gate[0])==1&&motor_steer[0]->find_zero_flag==0)//遮挡到未遮挡
        {
            motor_steer[0]->zero_angle=motor_steer[0]->motor->measure.total_angle;
            motor_steer[0]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            DJIMotorStop(motor_steer[0]->motor);
            DJIMotorSetRef(motor_steer[0]->motor, 0);
            motor_steer[0]->find_zero_flag=1;
        }
        else if(LightGateUpdate(light_gate[0])==2&&motor_steer[0]->find_zero_flag==0)
        {
            motor_steer[0]->zero_angle=motor_steer[0]->motor->measure.total_angle;
            motor_steer[0]->motor->motor_settings.outer_loop_type=ANGLE_LOOP;
            DJIMotorStop(motor_steer[0]->motor);
            motor_wheel[0]->motor->motor_settings.motor_reverse_flag=MOTOR_DIRECTION_REVERSE;
            DJIMotorSetRef(motor_steer[0]->motor, 0);
            motor_steer[0]->find_zero_flag=1;
            
        }
        else if(motor_steer[0]->find_zero_flag==1)
        {
            DJIMotorStop(motor_steer[0]->motor);
            DJIMotorSetRef(motor_steer[0]->motor, 0);
        }
}

//编码器角度需要经过减速比才能得到真实舵向角度
static void SteerAngleFeedUpdate()
{
    for(int i=0;i<2;i++)
    {
        motor_steer[i]->Now_Total_Steer_Angle=(motor_steer[i]->motor->measure.total_angle-motor_steer[i]->zero_angle)/REDUCTION_RATIO_STEER-light_gate_error[i];
        motor_steer[i]->Now_Single_Steer_Angle=Math_Modulus_Normalization( motor_steer[i]->Now_Total_Steer_Angle,360.0f);
        motor_steer[i]->Now_Total_Steer_Rad=motor_steer[i]->Now_Total_Steer_Angle*DEGREE_2_RAD;
        motor_steer[i]->Now_Single_Steer_Rad=Math_Modulus_Normalization( motor_steer[i]->Now_Single_Steer_Angle*DEGREE_2_RAD,2*PI);
    }
}


/**
 * @brief 计算每个电机的输出,底盘逆解,统一认为舵向电机逆时针旋转时角度增加(但由于反转，反馈虽然是符合坐标系的，电机反转，这里要取反)
 *        用宏进行预替换减小开销,运动解算具体过程参考教程
 */
static void Kinematics_Inverse_Calculate()
{
    if(chassis_cmd_recv.vx==0&&chassis_cmd_recv.vy==0&&fabs(chassis_wz_ref)<=1e-1)
    {
        chassis_velocity.Taget_chassis_vx=0.0f;
        chassis_velocity.Taget_chassis_vy=0.0f;
        chassis_velocity.Taget_chassis_wz=0.0f;
        chassis_pid_x.Iout=0.0f;
        chassis_pid_y.Iout=0.0f;
        chassis_pid_wz.Iout=0.0f;
    }
    for(int i=0;i<2;i++)
    {
        //目标x,y，总，三个速度
        float tmp_velocity_x, tmp_velocity_y, tmp_velocity_modulus;
        //映射到单个轮组
        tmp_velocity_y=(chassis_velocity.Taget_chassis_vy + Wheel_To_Core_Distance[i] * chassis_velocity.Taget_chassis_wz*arm_cos_f32(Wheel_Azimuth[i]));
        tmp_velocity_x=chassis_velocity.Taget_chassis_vx;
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
            motor_steer[i]->Target_Steer_Rad = Math_Modulus_Normalization(-atan2f(tmp_velocity_y, tmp_velocity_x)+PI/2,2*PI);//目标舵向角度归一化到-PI到PI
        }
    }
    Steer_Motor_Kinematics_Nearest_Transposition();
   
}

float tmp_delta_rad=0.0f;
/**
 * @brief 舵向电机依照轮向电机目标角速度就近转位
 *
 */
static void Steer_Motor_Kinematics_Nearest_Transposition()
{
    for(int i =0; i<2; i++)
    {
        // 1. 目标弧度与当前单圈弧度的差值（rad）(加号的原因是因为反馈是反的（电机反转）)
        tmp_delta_rad = motor_steer[i]->Target_Steer_Rad +motor_steer[i]->Now_Single_Steer_Rad;

        // 2. 归一化到 [-PI, PI]
        while (tmp_delta_rad > PI)  tmp_delta_rad -= 2.0f * PI;
        while (tmp_delta_rad < -PI) tmp_delta_rad += 2.0f * PI;

        // // 3. 就近转位：若超 ±90°，舵轮转补角，轮速反向
        if (tmp_delta_rad >  PI/2.0f) {
            tmp_delta_rad -= PI;
            motor_wheel[i]->Target_Wheel_Omega = -motor_wheel[i]->Target_Wheel_Omega;
        } else if (tmp_delta_rad < -PI/2.0f) {
            tmp_delta_rad += PI;  
            motor_wheel[i]->Target_Wheel_Omega = -motor_wheel[i]->Target_Wheel_Omega;
        }

        // 4. 目标舵向角设为多圈角度（度制），与反馈一致
        motor_steer[i]->Target_Steer_Angle = -motor_steer[i]->Now_Total_Steer_Angle + tmp_delta_rad * RAD_2_DEGREE;
    }
}
/**
 * @brief 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值，待添加
 * @todo 根据裁判系统和电容剩余容量对输出进行限制并设置电机参考值
 */
static void LimitChassisOutput()
{
    // 功率限制待添加
    // referee_data->PowerHeatData.chassis_power;
    // referee_data->PowerHeatData.chassis_power_buffer;

    // 完成功率限制，单位转换后进行电机参考输入设定
    for(int i=0; i<2; i++)
    {
        motor_wheel[i]->Target_Wheel_Omega=my_sin();
        LKMotorSetRef(motor_wheel[i]->motor, motor_wheel[i]->Target_Wheel_Omega);//motor_wheel[i]->Target_Wheel_Omega
        DJIMotorSetRef(motor_steer[i]->motor, motor_steer[i]->Target_Steer_Angle);//motor_steer[i]->Target_Steer_Angle
    }
}

/**
 * @brief 根据每个轮子的速度反馈,计算底盘的实际运动速度,逆运动解算
 *        对于双板的情况,考虑增加来自底盘板IMU的数据
 *@todo 目前解算有问题，待修改
 */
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
        if(-motor_steer[i]->Now_Single_Steer_Rad+PI/2<0)//舵轮当前角度映射到坐标系上
        {
            tmp_angle=-motor_steer[i]->Now_Single_Steer_Rad+PI/2+2*PI;
        }
        else
        {
            tmp_angle=-motor_steer[i]->Now_Single_Steer_Rad+PI/2;
        }
        chassis_velocity.Now_chassis_vx -=tmp_velocity*arm_cos_f32(tmp_angle)/2;
        chassis_velocity.Now_chassis_vy +=tmp_velocity*arm_sin_f32(tmp_angle)/2;
        chassis_velocity.Now_chassis_wz -=Chassis_IMU_data->Gyro[2]/2;
        // chassis_velocity.Now_chassis_wz +=tmp_velocity*arm_sin_f32(tmp_angle)/2*arm_cos_f32(Wheel_Azimuth[i])/Wheel_To_Core_Distance[i];//由电机反馈得到的底盘数据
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

static float sin_theta, cos_theta;
/* 机器人底盘控制核心任务 */
//&motor_steer[left] ->motor.motor_controller.speed_PID.Output=0x2000930c
//&motor_steer[left] ->motor.measure.real_current=0x20009200
void ChassisTask()
{
    // 后续增加没收到消息的处理(双板的情况)
    // 获取新的控制信息
#ifdef ONE_BOARD
    SubGetMessage(chassis_sub, &chassis_cmd_recv);
#endif
#ifdef CHASSIS_BOARD
    chassis_cmd_recv = *(Chassis_Ctrl_Cmd_s *)CANCommGet(chassis_can_comm);
#endif // CHASSIS_BOARD
    zf_abs_encoder_Acquire();
        chassis_cmd_recv.chassis_mode=CHASSIS_NO_FOLLOW;
    if (chassis_cmd_recv.chassis_mode == CHASSIS_ZERO_FORCE)//失能且电机找到零点
    { // 如果出现重要模块离线或遥控器设置为急停,让电机停止
        LKMotorStop(motor_wheel[left] -> motor);
        LKMotorStop(motor_wheel[right] ->motor);
    // chassis_cmd_recv.chassis_mode = CHASSIS_NO_FOLLOW;
        DJIMotorStop(motor_steer[left] ->motor);
        DJIMotorStop(motor_steer[right]->motor);
        ui_data.chassis_mode = CHASSIS_ZERO_FORCE;
    }
    else
    { // 正常工作
        LKMotorEnable(motor_wheel[left] -> motor);
        LKMotorEnable(motor_wheel[right]-> motor);
        DJIMotorEnable(motor_steer[left]-> motor);
        DJIMotorEnable(motor_steer[right]->motor);
    }
    if( motor_steer[left]->find_zero_flag==false || motor_steer[right]->find_zero_flag==false)//
    {
        DJIMotorEnable(motor_steer[left]-> motor);
        DJIMotorEnable(motor_steer[right]->motor);
        chassis_cmd_recv.chassis_mode=CHASSIS_FIND_ZERO;
    }
    chassis_cmd_recv.chassis_mode=CHASSIS_NO_FOLLOW;
    SteerAngleFeedUpdate();
    // 根据控制模式设定旋转速度
    switch (chassis_cmd_recv.chassis_mode)
    {
        case CHASSIS_ZERO_FORCE:
        cap->cap_msg_tx.enableDCDC=0;
        cap->cap_msg_tx.clearError =1;
        break;
    case CHASSIS_FIND_ZERO:// 寻找零点
          SteerFindZero();
        break;
    case CHASSIS_NO_FOLLOW: // 底盘不旋转,但维持全向机动,一般用于调整云台姿态
         chassis_wz_ref= 0;
         cap->cap_msg_tx.clearError =1;
         cap->cap_msg_tx.enableDCDC=1;
        ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
        break;
    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台,不单独设置pid,以误差角度平方为速度输出
        // 目标为 180°，将误差归一化到 [-180°, 180°]，实现就近转向
        cap->cap_msg_tx.clearError =1;
        cap->cap_msg_tx.enableDCDC=1;
        float err_deg = offset_angle - 180.0f;
        while (err_deg > 180.0f)  err_deg -= 360.0f;
        while (err_deg < -180.0f) err_deg += 360.0f;

        float err_rad = err_deg * DEGREE_2_RAD;

        // 小误差死区，避免抖动
        if (fabsf(err_rad) < 0.02f) err_rad = 0.0f;

        const float k = 15.0f;
        chassis_wz_ref = -k * err_rad;  // 保持原符号约定

        // 速度限幅
        if (chassis_wz_ref >  3*PI) chassis_wz_ref =  3*PI;
        if (chassis_wz_ref < -3*PI) chassis_wz_ref = -3*PI;

        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // wz=0;
        break;
    case CHASSIS_ROTATE: // 自旋,同时保持全向机动;当前wz维持定值,后续增加不规则的变速策略
        // int get_wz =get();
        cap->cap_msg_tx.clearError =1;
        cap->cap_msg_tx.enableDCDC=1;
        chassis_wz_ref = 4.0f*PI;
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    default:
        break;
    }
   
    // 根据云台和底盘的角度offset将控制量映射到底盘坐标系上
    // 底盘逆时针旋转为角度正方向;云台命令的方向以云台指向的方向为y,采用右手系(x指向正东时y在正北)
    
    if(chassis_cmd_recv.chassis_mode==CHASSIS_FIND_ZERO){}
    else
    {
        // if(motor_steer[left]->motor->daemon->temp_count==0||motor_steer[right]->motor->daemon->temp_count==0)
        // {
        //     motor_steer[left]->find_zero_flag=false;
        //     motor_steer[right]->find_zero_flag=false;
        //     return;
        // }
        EstimateSpeed();
        //有头的情况
        float sin_theta, cos_theta;
        cos_theta = arm_cos_f32(offset_angle * DEGREE_2_RAD);
        sin_theta = arm_sin_f32(offset_angle * DEGREE_2_RAD);
        chassis_vx_ref = +chassis_cmd_recv.vx * cos_theta + chassis_cmd_recv.vy * sin_theta;
        chassis_vy_ref  = -chassis_cmd_recv.vx * sin_theta + chassis_cmd_recv.vy * cos_theta;
        //无头的情况
        // chassis_velocity.Taget_chassis_vx = chassis_cmd_recv.vx;
        // chassis_velocity.Taget_chassis_vy = chassis_cmd_recv.vy;
        //无正解参与
        chassis_velocity.Taget_chassis_vx=chassis_vx_ref;
        chassis_velocity.Taget_chassis_vy=chassis_vy_ref;
        chassis_velocity.Taget_chassis_wz=chassis_wz_ref;
        //有正解参与
        // chassis_velocity.Taget_chassis_vx=PIDCalculate(&chassis_pid_x,chassis_velocity.Now_chassis_vx, chassis_vx_ref);
        // chassis_velocity.Taget_chassis_vy=PIDCalculate(&chassis_pid_y,chassis_velocity.Now_chassis_vy, chassis_vy_ref);
        // chassis_velocity.Taget_chassis_wz=PIDCalculate(&chassis_pid_wz,chassis_velocity.Now_chassis_wz, chassis_wz_ref);
        //计算底盘输出
        // Kinematics_Inverse_Calculate();
        // ref=motor_steer[left]->Target_Steer_Angle;
        // measure=motor_steer[left]->Now_Total_Steer_Angle;
        // 根据裁判系统的反馈数据和电容数据对输出限幅并设定闭环参考值
        LimitChassisOutput();
        // PowerSamplingTask(power_sampling);
        // // 获取裁判系统数据   建议将裁判系统与底盘分离，所以此处数据应使用消息中心发送
        // // 我方颜色id小于7是红色,大于7是蓝色,注意这里发送的是对方的颜色, 0:blue , 1:red
        // chassis_feedback_data.enemy_color = referee_data->GameRobotState.robot_id > 7 ? 1 : 0;
        // // 当前只做了17mm热量的数据获取,后续根据robot_def中的宏切换双枪管和英雄42mm的情况
        // chassis_feedback_data.bullet_speed = referee_data->GameRobotState.shooter_id1_17mm_speed_limit;
        // chassis_feedback_data.rest_heat = referee_data->PowerHeatData.shooter_heat0;
    }
    CalcOffsetAngle();
    cap->cap_msg_tx.refereePowerLimit=255; // 设置底盘功率限制为40W
    cap->cap_msg_tx.refereeEnergyBuffer=0;
    cap->cap_msg_tx.useNewFeedbackMessage=1;
    // cap->cap_msg_tx.enableActiveChargingLimit=1;
    SuperCapSend(cap);
    estimatepower=A+k1*motor_wheel[right]->motor->measure.real_current*33/2048.0f+k2*motor_wheel[right]->motor->measure.real_current*33/2048.0f*motor_wheel[right]->motor->measure.real_current*33/2048.0f+k3*motor_wheel[right]->motor->measure.speed_rads+k4*motor_wheel[right]->motor->measure.speed_rads*motor_wheel[right]->motor->measure.speed_rads+k5*motor_wheel[right]->motor->measure.real_current*33/2048.0f*motor_wheel[right]->motor->measure.speed_rads;
    power = cap->measure.chassisPower;
    current = motor_wheel[right]->motor->measure.real_current*33/2048.0f;
    rads = motor_wheel[right]->motor->measure.speed_rads;
    // chassis_feedback_data.offset_angle = offset_angle;
    chassis_feedback_data.yaw_total_angle = yaw_encoder->measure.total_angle;
    // 推送反馈消息
#ifdef ONE_BOARD
    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
#endif
#ifdef CHASSIS_BOARD
    CANCommSend(chassis_can_comm, (void *)&chassis_feedback_data);
#endif // CHASSIS_BOARD
}
