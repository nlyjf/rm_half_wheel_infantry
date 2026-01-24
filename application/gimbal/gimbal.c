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
#include "math.h"           // 添加math库支持sinf函数
#include "FreeRTOS.h"      // 添加FreeRTOS头文件
#include "task.h"          // 添加task头文件以使用xTaskGetTickCount和portTICK_PERIOD_MS

#define PITCH_UP_TO_DOWN_RATIO       2.0f  // 上pitch与下pitch传动比，即下pitch转1度时上pitch转2度

static attitude_t *gimba_IMU_data; // 云台IMU数据
static RSMotorInstance *yaw_motor;
static DMMotorInstance *pitch_down_motor,*pitch_up_motor;
float pitch_angle,pitch_gy;
static Publisher_t *gimbal_pub;                   // 云台应用消息发布者(云台反馈给cmd)
static Subscriber_t *gimbal_sub;                  // cmd控制消息订阅者
static Gimbal_Upload_Data_s gimbal_feedback_data; // 回传给cmd的云台状态信息
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;         // 来自cmd的控制信息

static BMI088Instance *bmi088; // 云台IMU
static DM_IMU_Instance_s *dm_imu; // DM_IMU实例指针
static float pitch_down_gravity_feedforward; // 用于存储下pitch重力补偿前馈值
static float pitch_up_gravity_feedforward;;  // 用于存储上pitch重力补偿前馈值

static float P_ref,P_measure,V_pout,V_dout,V_out;
static float V_ref,V_measure,T_pout,T_dout,T_out;

static float sine_value;
void GimbalInit()
{   
    gimba_IMU_data = INS_Init();                  // IMU先初始化,获取姿态数据指针赋给yaw电机的其他数据来源

    pitch_angle =dm_imu->IMU_Driver_Data.roll;
    pitch_gy = (dm_imu->IMU_Driver_Data.gyro[0])*RAD_2_DEGREE;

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
            .angle_PID = {
                .Kp = 40,  //5
                .Ki = 0,   //0
                .Kd = 0.3,  //0.15
                .DeadBand = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 700,
            },
            .speed_PID = {
                .Kp = 0.03,  // 0.03
                .Ki = 0, // 
                .Kd = 0, //0.00001
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5.5,
                .MaxOut = 5.5,
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,//c板yaw逆时针为正//&gimbal_cmd_recv.yaw_total_angle
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //c板yaw角速度单位为rad/s
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,//OTHER_FEED
            .speed_feedback_source = OTHER_FEED,//OTHER_FEED 
            .outer_loop_type = SPEED_LOOP, //ANGLE_LOOP
            .close_loop_type = SPEED_LOOP, //SPEED_LOOP | ANGLE_LOOP
            .feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE, //c板陀螺仪反馈方向与电机相反！！！
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE 修改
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
            .angle_PID = {
                .Kp = 50,   //16      2.5
                .Ki = 0,    //0       0
                .Kd = 0.05,  //0.05   0.15
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 300,
            },
            .speed_PID = {
                .Kp = 0.02,    //0.04 0.02
                .Ki = 0,       //0    
                .Kd = 0,       //0.00005 
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2,
                .MaxOut = 6,
            },
            // .other_angle_feedback_ptr = &pitch_re,//&gimba_IMU_data->Pitch,//&pitch_re,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            // .other_speed_feedback_ptr =&gy_re,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_down_gravity_feedforward, // 重力补偿前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_REVERSE,
            .feedback_reverse_flag=FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_FEEDFORWARD,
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
            .angle_PID = {
                .Kp = 50,    //5       
                .Ki = 10,    //0.15  
                .Kd = 0.05, //0.15 0.01
                .DeadBand = 0.01,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 300,
            },
            .speed_PID = {
                .Kp = 0.02,     // 0.005  
                .Ki = 0,        // 0.1   
                .Kd = 0,   // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2,
                .MaxOut = 6,
            },
            .other_angle_feedback_ptr = &pitch_angle,//&gimba_IMU_data->Pitch,//&pitch_re,
            .other_speed_feedback_ptr =&pitch_gy,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_gravity_feedforward, // 重力补偿前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,//MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag=FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_NORMAL,//FEEDBACK_DIRECTION_REVERSE,  //FEEDBACK_DIRECTION_REVERSE
            .feedforward_flag = CURRENT_FEEDFORWARD,
        },
        .motor_type = DM4310,
    };
    
    // 电机对total_angle闭环,上电时为零,会保持静止,收到遥控器数据再动
    yaw_motor = RSMotorInit(&yaw_config);
    pitch_down_motor = DMMotorInit(&pitch_down_config);
    pitch_up_motor = DMMotorInit(&pitch_up_config);

    // pitch_down_motor->pos_limit_enable = 1;
    pitch_down_motor->pos_limit_min = 10.0f; // 下限,单位度    机械限位0度
    pitch_down_motor->pos_limit_max = 75.0f;  // 上限,单位度   机械限位80度 
    // pitch_up_motor->pos_limit_enable = 1;
    pitch_up_motor->pos_limit_min = 10.0f; // 下限,单位度    机械限位0度 
    pitch_up_motor->pos_limit_max = 55.0f;  // 上限,单位度   机械限位104度  45度

    //vision_to_init();
    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
}

/* 机器人云台控制核心任务,后续考虑只保留IMU控制,不再需要电机的反馈 */
void GimbalTask()
{
    // 获取云台控制数据    // 后续增加未收到数据的处理
    SubGetMessage(gimbal_sub, &gimbal_cmd_recv);
    
    //现已切换为主动模式，不再需要发送请求
    // IMU_Data_Request(dm_imu); // DM_IMU数据更新
    // 更新重力补偿前馈值
    if(pitch_down_motor->measure.position < 70.0f)
    {
        pitch_down_gravity_feedforward = 0.85f*cosf(pitch_down_motor->measure.position/70.0f*90.0f * DEGREE_2_RAD);
    }
    pitch_up_gravity_feedforward = 0.9f*cosf((pitch_up_motor->measure.position-53) * DEGREE_2_RAD); // 上pitch重力补偿前馈

    // RSMotorEnable(yaw_motor);
    // RSMotorSetRef(yaw_motor, 180);

    // DMMotorEnable(pitch_down_motor);
    // if (pitch_down_motor->measure.total_angle <= pitch_down_motor->pos_limit_min)
    // {
    //     DMMotorSetRef(pitch_down_motor, pitch_down_motor->pos_limit_min);
    // }
    // else if (pitch_down_motor->measure.total_angle >= pitch_down_motor->pos_limit_max)
    // {
    //     DMMotorSetRef(pitch_down_motor, pitch_down_motor->pos_limit_max);
    // }
    // else
    // {
    //     DMMotorSetRef(pitch_down_motor, 20);
    // }
    // // DMMotorSetRef(pitch_down_motor, 35);

    // DMMotorEnable(pitch_up_motor);
    // if (pitch_up_motor->measure.total_angle <= pitch_up_motor->pos_limit_min)
    // {
    //     DMMotorSetRef(pitch_up_motor, pitch_up_motor->pos_limit_min);
    // }
    // else if (pitch_up_motor->measure.total_angle >= pitch_up_motor->pos_limit_max)
    // {
    //     DMMotorSetRef(pitch_up_motor, pitch_up_motor->pos_limit_max);
    // }
    // else
    // {
    //     DMMotorSetRef(pitch_up_motor, 40);
    // }
    // DMMotorSetRef(pitch_up_motor, 20);

    // DMMotorEnable(pitch_up_motor);
    // // DMMotorSetRef(pitch_up_motor, 20);

    // @todo:现在已不再需要电机反馈,实际上可以始终使用IMU的姿态数据来作为云台的反馈,yaw电机的offset只是用来跟随底盘
    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        DMMotorStop(pitch_down_motor);
        DMMotorStop(pitch_up_motor);
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        RSMotorEnable(yaw_motor);
        RSMotorOuterLoop(yaw_motor, ANGLE_LOOP);
        RSMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DMMotorEnable(pitch_down_motor);
        DMMotorEnable(pitch_up_motor);
        DMMotorSetRef(pitch_down_motor, gimbal_cmd_recv.pitch_down);
        DMMotorSetRef(pitch_up_motor, gimbal_cmd_recv.pitch_up);
        // // 使用高频正弦函数作为pitch_up设定值
        // static uint32_t start_time = 0;
        // if(start_time == 0) {
        //     start_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // }
        // uint32_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // float elapsed_time = (float)(current_time - start_time) / 1000.0f; // 转换为秒
        
        // // 定义正弦波参数
        // float frequency = 1.0f; // 频率，Hz
        // float amplitude = 30.0f; // 幅度，度
        // float offset = 65.0f;    // 偏移量，度
        
        // float sine_value = offset + amplitude * sinf(2.0f * PI * frequency * elapsed_time);
        // DMMotorSetRef(pitch_up_motor, sine_value); 
        // RSMotorSetRef(yaw_motor, sine_value*4.0f);       
        break;
    // 云台自由模式,使用编码器反馈,底盘和云台分离,仅云台旋转,一般用于调整云台姿态(英雄吊射等)/能量机关
    case GIMBAL_FREE_MODE: // 后续删除,或加入云台追地盘的跟随模式(响应速度更快)
        RSMotorEnable(yaw_motor);
        RSMotorOuterLoop(yaw_motor, ANGLE_LOOP);
        RSMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        DMMotorEnable(pitch_down_motor);
        DMMotorEnable(pitch_up_motor);
        DMMotorSetRef(pitch_down_motor,gimbal_cmd_recv.pitch_down);
        DMMotorSetRef(pitch_up_motor,gimbal_cmd_recv.pitch_up);
        // // 使用高频正弦函数作为pitch_up设定值
        // static uint32_t start_time = 0;
        // if(start_time == 0) {
        //     start_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // }
        // uint32_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // float elapsed_time = (float)(current_time - start_time) / 1000.0f; // 转换为秒
        
        // // 定义正弦波参数
        // float frequency = 0.5f; // 频率，Hz
        // float amplitude = 30.0f; // 幅度，度
        // float offset = 0.0f;    // 偏移量，度
        
        // sine_value = offset + amplitude * sinf(2.0f * PI * frequency * elapsed_time);
        // // DMMotorSetRef(pitch_up_motor, sine_value); 
        // RSMotorSetRef(yaw_motor, sine_value);       
        break;
    default:
        break;
    }

    if(yaw_motor->daemon->temp_count == 0&&pitch_down_motor->motor_daemon->temp_count == 0
       &&pitch_up_motor->motor_daemon->temp_count == 0)
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_DEAD;
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }

    pitch_angle =dm_imu->IMU_Driver_Data.roll;
    pitch_gy = (dm_imu->IMU_Driver_Data.gyro[0])*RAD_2_DEGREE;
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.position;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    // 发给视觉的云台姿态数据
    VisionSetAltitude(gimba_IMU_data->Yaw,pitch_up_motor->measure.position,0);
    // 推送给application层的云台状态消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    P_measure = pitch_up_motor->motor_controller.angle_PID.Measure;
    P_ref = pitch_up_motor->motor_controller.angle_PID.Ref;
    V_pout = pitch_down_motor->motor_controller.angle_PID.Pout;
    V_dout = pitch_down_motor->motor_controller.angle_PID.Dout;
    V_out = pitch_down_motor->motor_controller.angle_PID.Output;

    V_measure = pitch_down_motor->motor_controller.speed_PID.Measure;
    V_ref = pitch_down_motor->motor_controller.speed_PID.Ref;
    T_pout = pitch_down_motor->motor_controller.speed_PID.Pout;
    T_dout = pitch_down_motor->motor_controller.speed_PID.Dout;
    T_out = pitch_down_motor->motor_controller.speed_PID.Output;
}
