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
static float vision_pitch;  //相对于世界坐标系下的pitch角度
static float vision_roll;   //相对于世界坐标系下的roll角度

static float yaw_ref,yaw_measure,yaw_pout,yaw_dout,yaw_out;
static float pitch_ref,pitch_measure,pitch_pout,pitch_dout,pitch_out;

static float sine_value;
static float now_ms;

static uint8_t hole_passing_ready = 0;//过洞模式完成标志
static float pitch_gy_feedforward,yaw_gy_feedforward;    //下pitch和yaw速度前馈，主要用于抵抗小陀螺偏移
static float pitch_up_feedforward; // 上pitch速度前馈（视觉发送）
static float pitch_torque_feedforward,yaw_torque_feedforward;//pitch和yaw力矩前馈(视觉发送)
static float pitch_up_total_feedforward; //重力补偿前馈与视觉发送的力矩前馈之和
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
            .angle_PID = {
                .Kp = 15,  //15
                .Ki = 50,   //0
                .Kd = 0.01,  //0.01
                .DeadBand = 0.1,
                .CoefA = 10,
                .CoefB = 1,
                // .Output_LPF_RC = 1/1000.0f/(2*3.1416f), // 一阶低通滤波，截止频率1000Hz
                .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 700,
            },
            .speed_PID = {
                .Kp = 0.03,  // 0.05  0.03
                .Ki = 0, // 
                .Kd = 0, //0.00001
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 5.5,
                .MaxOut = 4,//5.5 3 降低yaw速度环输出上限,为了防止yaw老是堵转过流
            },
            .other_angle_feedback_ptr = &gimba_IMU_data->YawTotalAngle,//c板yaw逆时针为正//&gimbal_cmd_recv.yaw_total_angle
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            .other_speed_feedback_ptr = &gimba_IMU_data->Gyro[2], //c板yaw角速度单位为rad/s
            .speed_feedforward_ptr = &yaw_gy_feedforward,
            .current_feedforward_ptr = &yaw_torque_feedforward,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,//OTHER_FEED
            .speed_feedback_source = OTHER_FEED,//OTHER_FEED 
            .outer_loop_type = SPEED_LOOP, //ANGLE_LOOP
            .close_loop_type = SPEED_LOOP, //SPEED_LOOP | ANGLE_LOOP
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
            .angle_PID = {
                .Kp = 25,   //16      50
                .Ki = 0,    //0       0
                .Kd = 0.05,  //0.05   0.05
                .DeadBand = 0.1,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 300,
            },
            .speed_PID = {
                .Kp = 0.025,   //0.02
                .Ki = 0,       //0    
                .Kd = 0.00005,       //0.00005 
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2,
                .MaxOut = 6,
            },
            // .other_angle_feedback_ptr = &pitch_re,//&gimba_IMU_data->Pitch,//&pitch_re,
            // 还需要增加角速度额外反馈指针,注意方向,ins_task.md中有c板的bodyframe坐标系说明
            // .other_speed_feedback_ptr =&gy_re,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_down_gravity_feedforward, // 重力补偿前馈
            .speed_feedforward_ptr = &pitch_gy_feedforward,//补偿小陀螺时pitch漂移现象
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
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
            .angle_PID = {
                .Kp = 40,    //5          50   20
                .Ki = 10,     //10          0
                .Kd = 0.0, //0.15 0.01   0.05
                .DeadBand = 0.1,
                .CoefA = 10.0f,
                .CoefB = 1.0f,
                .Improve = PID_ChangingIntegrationRate | PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 100,
                .MaxOut = 300,
            },
            .speed_PID = {
                .Kp = 0.02,   // 0.03  0.02
                .Ki = 0,      // 0   
                .Kd = 0,      // 0
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .IntegralLimit = 2,
                .MaxOut = 6,
            },
            // .other_angle_feedback_ptr = &pitch_angle,//&gimba_IMU_data->Pitch,//&pitch_re,
            .other_speed_feedback_ptr =&pitch_gy,//(&gimba_IMU_data->Gyro[0]),//&gy_re,
            .current_feedforward_ptr = &pitch_up_total_feedforward, // 重力补偿前馈与力矩前馈之和
            .speed_feedforward_ptr = &pitch_up_feedforward,//视觉发送的速度前馈
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = OTHER_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = SPEED_LOOP | ANGLE_LOOP,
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
    RSMotorCaliEncoder(yaw_motor);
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

    // 计算视觉需要的姿态数据
    vision_pitch = pitch_up_motor->measure.position - pitch_down_motor->measure.position;
    vision_roll = dm_imu->IMU_Driver_Data.roll;

    // 更新重力补偿前馈值
    if(pitch_down_motor->measure.position < 70.0f)
    {
        pitch_down_gravity_feedforward = 0.3f*cosf(pitch_down_motor->measure.position * DEGREE_2_RAD);//下pitch重力补偿前馈
    }
    //   原来的电机是 1.3f!!!
    pitch_up_gravity_feedforward = 1.1f*cosf(vision_pitch * DEGREE_2_RAD); // 上pitch重力补偿前馈

    // 根据控制模式进行电机反馈切换和过渡,视觉模式在robot_cmd模块就已经设置好,gimbal只看yaw_ref和pitch_ref
    switch (gimbal_cmd_recv.gimbal_mode)
    {
    // 停止
    case GIMBAL_ZERO_FORCE:
        RSMotorStop(yaw_motor);
        if(pitch_down_motor->measure.position >= 30.0f)
        {
            DMMotorSetRef(pitch_down_motor, 30.0f);
            DMMotorSetRef(pitch_up_motor, pitch_down_motor->measure.position);
        }
        else if(pitch_down_motor->measure.position < 30.0f)
        {
            DMMotorStop(pitch_down_motor);
            DMMotorStop(pitch_up_motor);
        }
        break;
    // 使用陀螺仪的反馈,底盘根据yaw电机的offset跟随云台或视觉模式采用
    case GIMBAL_GYRO_MODE: // 后续只保留此模式
        RSMotorEnable(yaw_motor);
        RSMotorOuterLoop(yaw_motor, ANGLE_LOOP);
        RSMotorSetRef(yaw_motor, gimbal_cmd_recv.yaw);
        if(gimbal_cmd_recv.hole_passing_mode == HOLE_PASSING_ON)
        {
            if(gimbal_cmd_recv.follow_complete_flag == 0) // 跟随未完成,保持当前pitch角度不变,等待跟随完成标志
            {
            }
            else
            {
                // // 过洞模式下，pitch失能，底盘跟随云台yaw转动
                // gimbal_cmd_recv.pitch_down = 20.0f;
                // DWT_Delay(0.1f);//避免磕到枪管
                // gimbal_cmd_recv.pitch_up = 20.0f;
                // DMMotorStop(pitch_down_motor);
                // DMMotorStop(pitch_up_motor);
                
                if(fabs(pitch_down_motor->measure.position-30.0f) < 1.0f)
                {
                    hole_passing_ready = 1;//过洞准备就绪
                }
    
                // 过洞模式下，pitch失能，底盘跟随云台yaw转动
                if(!hole_passing_ready)//过洞未完成
                {
                    DMMotorSetRef(pitch_down_motor, 30.0f);
                    DMMotorSetRef(pitch_up_motor, pitch_down_motor->measure.position);
                }
                else//过洞完成
                {
                    DMMotorStop(pitch_down_motor);
                    DMMotorStop(pitch_up_motor);
                }
            }
        }
        else
        {
            hole_passing_ready = 0;//非过洞模式,重置过洞准备标志
            DMMotorEnable(pitch_down_motor);
            DMMotorEnable(pitch_up_motor);
            DMMotorSetRef(pitch_down_motor, gimbal_cmd_recv.pitch_down);
            DMMotorSetRef(pitch_up_motor, gimbal_cmd_recv.pitch_up); 
        }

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
        // // RSMotorSetRef(yaw_motor, sine_value*4.0f);       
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
        // // 使用高频正弦函数作为yaw设定值
        // static uint32_t start_time = 0;
        // if(start_time == 0) {
        //     start_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // }
        // uint32_t current_time = xTaskGetTickCount() * portTICK_PERIOD_MS;
        // float elapsed_time = (float)(current_time - start_time) / 1000.0f; // 转换为秒
        
        // // 定义正弦波参数
        // float frequency = 1.0f; // 频率，Hz
        // float amplitude = 35.0f; // 幅度，度
        // float offset = 0.0f;    // 偏移量，度       //rm工况下yaw的最大要求转速为138°/s
        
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
        hole_passing_ready = 0;     //重置过洞完成标志
    }
    else
    {
        gimbal_feedback_data.gimbal_state = GIMBAL_ALIVE;
    }

    pitch_angle = -dm_imu->IMU_Driver_Data.pitch;
    pitch_gy = -(dm_imu->IMU_Driver_Data.gyro[1])*RAD_2_DEGREE;

    pitch_gy_feedforward = -gimba_IMU_data->Gyro[1]*RAD_2_DEGREE;
    // yaw_gy_feedforward = -gimba_IMU_data->Gyro[2]*RAD_2_DEGREE 
    //                      + gimbal_cmd_recv.yaw_omega_forwardvalue * RAD_2_DEGREE;
    yaw_gy_feedforward = gimbal_cmd_recv.yaw_omega_forwardvalue * RAD_2_DEGREE;
    yaw_torque_feedforward = gimbal_cmd_recv.yaw_accel_forwardvalue * YAW_INERTIA;
    pitch_up_feedforward = gimbal_cmd_recv.pitch_omega_forwardvalue * RAD_2_DEGREE;
    pitch_up_total_feedforward = pitch_up_gravity_feedforward + gimbal_cmd_recv.pitch_accel_forwardvalue * PITCH_INERTIA;

    
    gimbal_feedback_data.gimbal_imu_data = *gimba_IMU_data;
    gimbal_feedback_data.yaw_motor_single_round_angle = gimba_IMU_data->Yaw;
    gimbal_feedback_data.pitch_up_angle = pitch_up_motor->measure.position;
    gimbal_feedback_data.pitch_down_angle = pitch_down_motor->measure.position;
    gimbal_feedback_data.roll = vision_roll;

    // 发给视觉的云台姿态数据
    VisionSetAltitude(gimba_IMU_data->Yaw,vision_pitch,
                      vision_roll,pitch_down_motor->measure.position);
    VisionSetGimbalSpeed(pitch_gy/RAD_2_DEGREE,gimba_IMU_data->Gyro[2],gimba_IMU_data->Gyro[0]);
    // VisionSetGimbalSpeed(pitch_gy,gimba_IMU_data->Gyro[0] );
    // 推送给application层的云台状态消息
    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);

    yaw_measure = yaw_motor->motor_controller.angle_PID.Measure;
    yaw_ref = yaw_motor->motor_controller.angle_PID.Ref;
    yaw_pout = yaw_motor->motor_controller.angle_PID.Pout;
    yaw_dout = yaw_motor->motor_controller.angle_PID.Dout;
    yaw_out = yaw_motor->motor_controller.angle_PID.Output;

    pitch_measure = pitch_up_motor->motor_controller.angle_PID.Measure;
    pitch_ref = pitch_up_motor->motor_controller.angle_PID.Ref;
    pitch_pout = pitch_up_motor->motor_controller.angle_PID.Pout;
    pitch_dout = pitch_up_motor->motor_controller.angle_PID.Dout;
    pitch_out = pitch_up_motor->motor_controller.angle_PID.Output;
}
