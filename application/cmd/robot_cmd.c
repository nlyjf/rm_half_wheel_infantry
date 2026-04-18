// app
#include "robot_def.h"
#include "robot_cmd.h"
#include "vision.h"
// module
#include "remote_control.h"
#include "ins_task.h"
#include "master_process.h"
#include "message_center.h"
#include "general_def.h"
#include "dji_motor.h"
#include "bmi088.h"
#include "referee_protocol.h"
#include "referee_task.h"
#include "imageRoad.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <stdio.h>
#include <stdlib.h>
#include <time.h>
// 私有宏,自动将编码器转换成角度值
#define YAW_ALIGN_ANGLE (YAW_CHASSIS_ALIGN_ECD * ECD_ANGLE_COEF_DJI) // 对齐时的角度,0-360
#define PTICH_HORIZON_ANGLE (PITCH_HORIZON_ECD * ECD_ANGLE_COEF_DJI) // pitch水平时电机的角度,0-360

// Pitch命令限位（单位度）
#define PITCH_UP_CMD_MIN 42.0f      // 退出过洞后pitch_up最小命令角    35    -18
#define PITCH_UP_CMD_MAX 90.0f      // 退出过洞后pitch_up最大命令角    99     50
#define PITCH_PRESET_UP_CMD 61.0f   // 退出过洞时的pitch_up预置角      61     0
#define PITCH_PRESET_DOWN_CMD 61.0f // 退出过洞时的pitch_down预置角
// 视觉模式下pitch命令的限幅（单位度）
#define VISION_PITCH_CMD_MIN 42.0f //-18
#define VISION_PITCH_CMD_MAX 90.0f // 50
// 视觉触发后发射保持时长（RobotCMDTask约500Hz，50tick约100ms）
#define VISION_SHOOT_HOLD_TICKS 50

/* cmd应用包含的模块实例指针和交互信息存储*/
#ifdef GIMBAL_BOARD // 对双板的兼容,条件编译
#include "can_comm.h"
static CANCommInstance *cmd_can_comm; // 双板通信
#endif
#ifdef ONE_BOARD
static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
#endif                                 // ONE_BOARD

static Chassis_Ctrl_Cmd_s chassis_cmd_send;      // 发送给底盘应用的信息,包括控制信息和UI绘制相关
static Chassis_Upload_Data_s chassis_fetch_data; // 从底盘应用接收的反馈信息信息,底盘功率枪口热量与底盘运动状态等

RC_ctrl_t *rc_data;                        // 遥控器数据,初始化时返回
static Vision_Recv_s *vision_recv_data;    // 视觉接收数据指针,初始化时返回
static Vision_Send_s vision_send_data;     // 视觉发送数据

static ImageRoad_RC_t *imageRoad_rc;       // 图传链路
static uint8_t imageRC_Scan(uint8_t mode);//图传遥控器按键扫描
static uint8_t imageRC_key[5] = {0};//图传遥控器按键

static referee_info_t *referee_data;       // 用于获取裁判系统的数据
static Referee_Interactive_info_t ui_data; // UI数据

static Publisher_t *gimbal_cmd_pub;            // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;          // 云台反馈信息订阅者
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;      // 传递给云台的控制信息
static Gimbal_Upload_Data_s gimbal_fetch_data; // 从云台获取的反馈信息

static Publisher_t *shoot_cmd_pub;           // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;         // 发射反馈信息订阅者
static Shoot_Ctrl_Cmd_s shoot_cmd_send;      // 传递给发射的控制信息
static Shoot_Upload_Data_s shoot_fetch_data; // 从发射获取的反馈信息
static Vision_Data Vision_angle;
static Robot_Status_e robot_state;                                      // 机器人整体工作状态
static GimbalControlMode_e gimbal_control_mode = GIMBAL_CONTROL_REMOTE; // 云台具体控制模式 默认遥控器控制云台
static PIDRefs *pid_refs;
float flag_vision_ = 0;
int shoot_mode_vision = 0;
int lost_time = 0;
RX_PACKET *rxpack;

static uint8_t first_non_hole_passing_set = 0; // 首次退出过洞模式时的俯仰预置标志
static uint8_t non_hole_passing_ready = 0;     // 非过洞模式完成标志
PIDInstance Vision_PID_yaw = {
    .Kp = 6,   // 2.5
    .Ki = 0.1, // 0.1
    .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.8,
    .MaxOut = 1.5,
    .DeadBand = 0.0001,
};
PIDInstance Vision_PID_pitch = {
    .Kp = 1,     // 2.5
    .Ki = 0.001, // 0.1
    .Kd = 0,
    .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    .IntegralLimit = 0.8,
    .MaxOut = 1.5,
    .DeadBand = 0.0001,
};
// 限幅函数
static float clamp(float value, float min, float max)
{
    if (value > max)
        return max;
    if (value < min)
        return min;
    return value;
}

static float align_yaw_to_same_turn(float target_yaw, float ref_yaw_total)
{
    while ((target_yaw - ref_yaw_total) > 180.0f)
    {
        target_yaw -= 360.0f;
    }
    while ((target_yaw - ref_yaw_total) < -180.0f)
    {
        target_yaw += 360.0f;
    }
    return target_yaw;
}

BMI088Instance *bmi088_test; // 云台IMU
BMI088_Data_t bmi088_data;

void RobotCMDInit()
{

    // usart1为4pin接口，usart6为3pin接口
    rc_data = RemoteControlInit(&huart3);      // 修改为对应串口,注意如果是自研板dbus协议串口需选用添加了反相器的那个 100000bps
    vision_recv_data = VisionInit(NULL);       // 视觉通信串口  因为是虚拟串口故传入NULL,波特率在视觉模块内部设置
    imageRoad_rc = ImageRoadTaskInit(&huart1); // 图传链路初始化 921600bps
    // referee_data = UITaskInit(&huart6,&ui_data); // 裁判系统初始化,会同时初始化UI

    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

#ifdef ONE_BOARD // 双板兼容
    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANComm_Init_Config_s comm_conf = {
        .can_config = {
            .can_handle = &hcan1,
            .tx_id = 0x312,
            .rx_id = 0x311,
        },
        .recv_data_len = sizeof(Chassis_Upload_Data_s),
        .send_data_len = sizeof(Chassis_Ctrl_Cmd_s),
        .daemon_count = 2, // 周期2*10ms
    };
    cmd_can_comm = CANCommInit(&comm_conf);
#endif // GIMBAL_BOARD
    // gimbal_cmd_send.pitch_down = 75;
    // gimbal_cmd_send.yaw = 0;
    robot_state = ROBOT_READY; // 启动时机器人进入工作模式,后续加入所有应用初始化完成之后再进入
}

/**
 * @brief 根据gimbal app传回的当前电机角度计算和零位的误差
 *        单圈绝对角度的范围是0~360,说明文档中有图示
 *
 */
// static void CalcOffsetAngle()
// {
//     // 别名angle提高可读性,不然太长了不好看,虽然基本不会动这个函数
//     static float angle;
//     angle = gimbal_fetch_data.yaw_motor_single_round_angle; // 从云台获取的当前yaw电机单圈角度
// #if YAW_ECD_GREATER_THAN_4096                               // 如果大于180度
//     if (angle > YAW_ALIGN_ANGLE && angle <= 180.0f + YAW_ALIGN_ANGLE)
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
//     else if (angle > 180.0f + YAW_ALIGN_ANGLE)
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE - 360.0f;
//     else
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
// #else // 小于180度
//     if (angle > YAW_ALIGN_ANGLE)
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
//     else if (angle <= YAW_ALIGN_ANGLE && angle >= YAW_ALIGN_ANGLE - 180.0f)
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE;
//     else
//         chassis_cmd_send.offset_angle = angle - YAW_ALIGN_ANGLE + 360.0f;
// #endif
// }
/**
 * @brief 由视觉来控制云台，前提是保证键鼠以及遥控器不会影响云台数据
 *
 */
static void VisionControl()
{
    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_ON;
    shoot_cmd_send.bullet_speed = 30; // 实际多少暂未知
    gimbal_cmd_send.yaw_omega_forwardvalue = 0;
    gimbal_cmd_send.pitch_omega_forwardvalue = 0;
        /*如果识别到了目标*/
        if(vision_recv_data->appear == 1){
            /*这里进行视觉数据的相关处理，视觉发来的是单圈角度yaw，这里处理成完整角度*/
            gimbal_cmd_send.pitch_up = vision_recv_data->pitch + gimbal_fetch_data.pitch_down_angle;
            gimbal_cmd_send.yaw  = align_yaw_to_same_turn(vision_recv_data->yaw,gimbal_fetch_data.gimbal_imu_data.Yaw);
            float target_yaw = align_yaw_to_same_turn(vision_recv_data->target_yaw,gimbal_fetch_data.gimbal_imu_data.Yaw);
             /*处理前馈*/
            gimbal_cmd_send.pitch_omega_forwardvalue = vision_recv_data->v_pitch;
            gimbal_cmd_send.pitch_accel_forwardvalue = vision_recv_data->a_pitch;
            gimbal_cmd_send.yaw_omega_forwardvalue = vision_recv_data->v_yaw;
            gimbal_cmd_send.yaw_accel_forwardvalue = vision_recv_data->a_yaw;
            float shoot_lost_time;

                if(fabsf((gimbal_fetch_data.pitch_up_angle - gimbal_fetch_data.pitch_down_angle) - vision_recv_data->target_pitch) < vision_recv_data->enable_pitch_diff
                  &&  fabsf(gimbal_fetch_data.gimbal_imu_data.YawTotalAngle - target_yaw) < vision_recv_data->enable_yaw_diff)
                // if(vision_recv_data->detect_color == 1)
                {
                    shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
                    shoot_cmd_send.shoot_rate = vision_recv_data->shoot_rate;
                    shoot_lost_time = 2;
                    
                }
                if(shoot_lost_time > 0)
                {
                    shoot_lost_time--;
                }
                else{
                    shoot_cmd_send.load_mode = LOAD_STOP;
                }
            }
        else{
            shoot_cmd_send.load_mode = LOAD_STOP;
        }
}

static void VisionControl_Exit()
{
    gimbal_cmd_send.pitch_omega_forwardvalue = 0;
    gimbal_cmd_send.pitch_accel_forwardvalue = 0;
    gimbal_cmd_send.yaw_omega_forwardvalue = 0;
    gimbal_cmd_send.yaw_accel_forwardvalue = 0;
}

/**
 * @brief 控制输入为遥控器(调试时)的模式和控制量设置
 *
 */
static void RemoteControlSet()
{
    // 控制底盘和云台运行模式,云台待添加,云台是否始终使用IMU数据?
    if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[中],底盘跟随云台
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // shoot_cmd_send.friction_mode = FRICTION_ON;
        // shoot_cmd_send.shoot_mode = SHOOT_ON;
    }
    //***************************************************************************
    //                上一个遥控器右侧拨杆上下颠倒
    //********************************************************************************
    else if (switch_is_up(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[下],底盘和云台分离,底盘保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        ui_data.chassis_mode = CHASSIS_NO_FOLLOW;
    }
    else if (switch_is_down(rc_data[TEMP].rc.switch_right)) // 右侧开关状态[上],底盘和云台分离,云台保持不转动
    {
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_ROTATE;
    }

    // 底盘参数,目前没有加入小陀螺(调试似乎暂时没有必要),系数需要调整
    chassis_cmd_send.vy = 8.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1竖直方向
    chassis_cmd_send.vx = 8.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向

    // 云台参数,确定云台控制数据
    if (switch_is_mid(rc_data[TEMP].rc.switch_left)) // 左侧开关状态为[中],遥控器控制云台
    {
        // if(referee_data->GameRobotState.power_management_chassis_output == 0){
        //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        // }
        // 待添加,视觉会发来和目标的误差,同样将其转化为total angle的增量进行控制
        // 按照摇杆的输出大小进行角度增量,增益系数需调整

        // 非过洞模式
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;

        gimbal_cmd_send.yaw -= 0.0006f * (float)rc_data[TEMP].rc.rocker_l_;
        gimbal_cmd_send.pitch_up += 0.0004f * (float)rc_data[TEMP].rc.rocker_l1;
    }
    // // 左侧开关状态为[下],或视觉未识别到目标,纯遥控器拨杆控制
    // else if (switch_is_down(rc_data[TEMP].rc.switch_left))// || vision_recv_data->target_state == NO_TARGET
    // { // 按照摇杆的输出大小进行角度增量,增益系数需调整
    //     robot_state = ROBOT_STOP;
    //     gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    //     chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     shoot_cmd_send.load_mode = LOAD_STOP;
    //     LOGERROR("[CMD] emergency stop!");
    // }
    // else if (switch_is_up(rc_data[TEMP].rc.switch_left)) // 左 侧开关状态[上],
    // {
    //     VisionControl();
    //     // shoot_cmd_send.friction_mode = FRICTION_ON;
    //     // shoot_cmd_send.shoot_mode = SHOOT_ON;
    //     // shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    //     // shoot_cmd_send.shoot_rate = 16;
    //     // shoot_cmd_send.bullet_speed = 15;
    // }

    // shoot_cmd_send.shoot_mode = SHOOT_ON;
    // shoot_cmd_send.friction_mode = FRICTION_ON;
    // shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    // shoot_cmd_send.shoot_rate = 10;
    // shoot_cmd_send.bullet_speed = 18;

    // //摩擦轮控制,拨轮向上打为负,向下为正
    // if (rc_data[TEMP].rc.dial < -100) // 向上超过100,打开摩擦轮
    // {
    //     shoot_cmd_send.shoot_mode = SHOOT_ON;
    //     shoot_cmd_send.friction_mode = FRICTION_ON;
    //     shoot_cmd_send.bullet_speed = 30;
    // }
    // else
    // {
    //     shoot_cmd_send.friction_mode = FRICTION_OFF;
    //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
    // }
    // if (rc_data[TEMP].rc.dial < -500)
    // {
    //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    //     shoot_cmd_send.shoot_rate = 15;
    // }
    // else
    // {
    //     shoot_cmd_send.load_mode = LOAD_STOP;

    // }
}

static void Imageroadcontrol()
{

    if (imageRoad_rc[TEMP].rc.mode_sw == 0)
    {
        // mode_sw 为 0 时清除扳机锁存状态
        imageRC_key[2] = 0;
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    }

    if(imageRoad_rc[TEMP].rc.mode_sw==1)
    {
        imageRC_key[0] = imageRC_Scan(0);//扫描是否有按键按下及相应按键的返回值
        switch(imageRC_key[0])
        {
            case 1:
                imageRC_key[1] = !imageRC_key[1];//暂停开关
                break;
            case 2:
                imageRC_key[2] = !imageRC_key[2];//扳机
                break;
            case 3:
                imageRC_key[3] = 1;              //左自定义开关，触发一次复位!!!
                break;
            case 4:
                imageRC_key[4] = !imageRC_key[4];//右自定义开关
                break;
            default:break;
        }
        if(imageRC_key[2])//按下扳机，急停
        {
            gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
            chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
            shoot_cmd_send.shoot_mode = SHOOT_OFF;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            // 不清除 imageRC_key[2], 该位在 mode_sw == 0 时统一清除
            imageRC_key[0] = 0;
            imageRC_key[1] = 0;
            imageRC_key[3] = 0;
            imageRC_key[4] = 0;

            first_non_hole_passing_set = 0; // 重置标志，方便下次退出过洞时预置俯仰角
            non_hole_passing_ready = 0;     // 重置非过洞模式完成标志
            gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        }
        else
        {
            chassis_cmd_send.vx = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_r_; // _水平方向
            chassis_cmd_send.vy = 8.0f * (float)imageRoad_rc[TEMP].rc.rocker_r1;  // 1竖直方向
            if(imageRC_key[4])//右自定义开关，开启过洞模式  视觉模式
            {
                VisionControl();
                //自由模式
                chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
                gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;

                // gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON;
            }
            else  // 关闭过洞模式,并且重置yaw为当前角度
            {
                VisionControl_Exit();
                gimbal_cmd_send.yaw -= 0.0006f * (float)imageRoad_rc[TEMP].rc.rocker_l_;
                gimbal_cmd_send.pitch_up += 0.0004f * (float)imageRoad_rc[TEMP].rc.rocker_l1;

                // //跟随模式
                // chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
                // gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;

                gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;

                //射击相关
                if (imageRoad_rc[TEMP].rc.wheel > 0) // 向上超过200,打开摩擦轮
                {
                    shoot_cmd_send.shoot_mode = SHOOT_ON;
                    shoot_cmd_send.friction_mode = FRICTION_ON;
                    shoot_cmd_send.bullet_speed = 30; 
                    // 将超出200后的滚轮差值映射为摩擦轮的额外转速输入(微调量)
                    // 滚轮最大值为660, 差值(0~460) * 20 = 0~9200左右的偏移量, 你可自己修改这个20的系数
                    shoot_cmd_send.friction_speed_offset = imageRoad_rc[TEMP].rc.wheel* 3;
                }
                else
                {
                    shoot_cmd_send.friction_mode = FRICTION_OFF;
                    shoot_cmd_send.shoot_mode = SHOOT_OFF;
                    shoot_cmd_send.friction_speed_offset = 0;
                }
                if (imageRoad_rc[TEMP].rc.wheel > 500)//向上超过500，打开拨盘
                {
                    shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
                    shoot_cmd_send.shoot_rate = 8;
                }
                else
                {
                    shoot_cmd_send.load_mode = LOAD_STOP;
                }
            }

            if(imageRC_key[1])//暂停开关,开启小陀螺
            {
                chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
                gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
                ui_data.chassis_mode = CHASSIS_ROTATE;
            }
            else
            {
                //自由模式
                chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
                gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
            }
        }

    }

}

static void imageMouseKeyset()
{
    chassis_cmd_send.vx = 1*(imageRoad_rc[TEMP].key[KEY_PRESS].d * 3000 - imageRoad_rc[TEMP].key[KEY_PRESS].a * 3000) ;
    chassis_cmd_send.vy = 1*(imageRoad_rc[TEMP].key[KEY_PRESS].w * 3000 - imageRoad_rc[TEMP].key[KEY_PRESS].s * 3000);
    gimbal_cmd_send.yaw -= (float)imageRoad_rc[TEMP].mouse.x / 660 * 2;
    gimbal_cmd_send.pitch_up += (float)imageRoad_rc[TEMP].mouse.y / 660 * 2;
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = SMALL_AMU_30;
        ui_data.bullet_speed = 30;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = SMALL_AMU_18;
        ui_data.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = SMALL_AMU_15;
        ui_data.bullet_speed = 15;
        break;
    }
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置射频
    {
    case 0:
        shoot_cmd_send.shoot_rate = 6;
        chassis_cmd_send.shoot_rate = 6;
        break;
    case 1:
        shoot_cmd_send.shoot_rate = 8;
        chassis_cmd_send.shoot_rate = 8;
        break;
    case 2:
        shoot_cmd_send.shoot_rate = 10;
        chassis_cmd_send.shoot_rate = 10;
        break;
    default:
        shoot_cmd_send.shoot_rate = 12;
        chassis_cmd_send.shoot_rate = 12;
        break;
    }
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.friction_mode = FRICTION_ON;
        break;
    default:
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        break;
    }
    // switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    // {
    // case 0:
    //     chassis_cmd_send.chassis_speed_buff = 3;
    //     ui_data.chassis_speed_buff = 3;
    //     break;
    // case 1:
    //     chassis_cmd_send.chassis_speed_buff = 5;
    //     ui_data.chassis_speed_buff = 5;
    //     break;
    // case 2:
    //     chassis_cmd_send.chassis_speed_buff = 7;
    //     ui_data.chassis_speed_buff = 7;
    //     break;
    // default:
    //     chassis_cmd_send.chassis_speed_buff = 9;
    //     ui_data.chassis_speed_buff = 9;
    //     break;
    // }
    switch (imageRoad_rc[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:
        chassis_cmd_send.key_shift = 1;
        break;

    default:
        chassis_cmd_send.key_shift = 0;
        break;
    }

    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_B] % 2) // B键小陀螺
    {
    case 0:
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        break;
    default:
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    }

    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键过洞
    {
    case 0:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;
        break;
    default:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON;
        break;
    }
    switch (imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_G] % 2) // G键失能
    {
    case 0:
        robot_state = ROBOT_READY;
        // chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
        break;
    default:
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;

        first_non_hole_passing_set = 0; // 重置标志，方便下次退出过洞时预置俯仰角
        non_hole_passing_ready = 0;     // 重置非过洞模式完成标志
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        LOGERROR("[CMD] emergency stop!");
        break;
    }
    if (imageRoad_rc[TEMP].mouse.press_l) // 左键
    {
        if(shoot_cmd_send.friction_mode == FRICTION_ON)//摩擦轮打开了才能动拨盘（防蠢）
        {
            shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        }
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
    }
    if (imageRoad_rc[TEMP].mouse.press_r) // 右键开启自瞄
    {
        VisionControl();//视觉模式自动开摩擦轮
        chassis_cmd_send.vision_mode = VISION_ON;
    }
     else
    {
        chassis_cmd_send.vision_mode = VISION_OFF;
    }
}
/**
 * @brief 输入为键鼠时模式和控制量设置
 *
 */
static void MouseKeySet()
{
    chassis_cmd_send.vx = (rc_data[TEMP].key[KEY_PRESS].d * 3000 - rc_data[TEMP].key[KEY_PRESS].a * 3000) ; // 系数待测
    chassis_cmd_send.vy = (rc_data[TEMP].key[KEY_PRESS].w * 3000 - rc_data[TEMP].key[KEY_PRESS].s * 3000) ;
    gimbal_cmd_send.yaw -= (float)rc_data[TEMP].mouse.x / 660 * 1;
    gimbal_cmd_send.pitch_up += (float)rc_data[TEMP].mouse.y / 660 * 1;

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_Z] % 3) // Z键设置弹速
    {
    case 0:
        shoot_cmd_send.bullet_speed = SMALL_AMU_15;
        ui_data.bullet_speed = 15;
        break;
    case 1:
        shoot_cmd_send.bullet_speed = SMALL_AMU_18;
        ui_data.bullet_speed = 18;
        break;
    default:
        shoot_cmd_send.bullet_speed = SMALL_AMU_30;
        ui_data.bullet_speed = 30;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_E] % 4) // E键设置射频
    {
    case 0:
        shoot_cmd_send.shoot_rate = 8;
        ui_data.shoot_rate = 8;
        break;
    case 1:
        shoot_cmd_send.shoot_rate = 10;
        ui_data.shoot_rate = 10;
        break;
    case 2:
        shoot_cmd_send.shoot_rate = 12;
        ui_data.shoot_rate = 12;
        break;
    default:
        shoot_cmd_send.shoot_rate = 14;
        ui_data.shoot_rate = 14;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_F] % 2) // F键开关摩擦轮
    {
    case 0:
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        ui_data.friction_mode = FRICTION_OFF;
        ui_data.shoot_mode = SHOOT_OFF;
        break;
    default:
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.friction_mode = FRICTION_ON;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        ui_data.friction_mode = FRICTION_ON;
        ui_data.shoot_mode = SHOOT_ON;
        break;
    }
    // switch (rc_data[TEMP].key_count[KEY_PRESS][Key_C] % 4) // C键设置底盘速度
    // {
    // case 0:
    //     chassis_cmd_send.chassis_speed_buff = 3;
    //     ui_data.chassis_speed_buff = 3;
    //     break;
    // case 1:
    //     chassis_cmd_send.chassis_speed_buff = 5;
    //     ui_data.chassis_speed_buff = 5;
    //     break;
    // case 2:
    //     chassis_cmd_send.chassis_speed_buff = 7;
    //     ui_data.chassis_speed_buff = 7;
    //     break;
    // default:
    //     chassis_cmd_send.chassis_speed_buff = 9;
    //     ui_data.chassis_speed_buff = 9;
    //     break;
    // }
    switch (rc_data[TEMP].key[KEY_PRESS].shift) // 待添加 按shift允许超功率 消耗缓冲能量
    {
    case 1:
        chassis_cmd_send.key_shift = 1;
        break;

    default:
        chassis_cmd_send.key_shift = 0;
        break;
    }

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_B] % 2) // B键小陀螺
    {
    case 0:
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        break;
    default:
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_ROTATE;
        break;
    }

    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_R] % 2) // R键过洞
    {
    case 0:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;
        break;
    default:
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON;
        break;
    }
    switch (rc_data[TEMP].key_count[KEY_PRESS][Key_G] % 2) // G
    {
    case 0:
        robot_state = ROBOT_READY;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
        break;
    default:
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
        break;
    }

    if (rc_data[TEMP].mouse.press_l) // 左键
    {
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        ui_data.shoot_mode = SHOOT_ON;
    }
    else
    {
        shoot_cmd_send.load_mode = LOAD_STOP;
        ui_data.shoot_mode = SHOOT_OFF;
    }
    if (rc_data[TEMP].mouse.press_r) // 右键
    {
        VisionControl();
        ui_data.vision_mode = VISION_ON;
    }
     else if(!rc_data[TEMP].mouse.press_l)
    {
        ui_data.vision_mode = VISION_OFF;
    }
}

/**
 * @brief  紧急停止,包括遥控器左上侧拨轮打满/重要模块离线/双板通信失效等
 *         停止的阈值'300'待修改成合适的值,或改为开关控制.
 *
 * @todo   后续修改为遥控器离线则电机停止(关闭遥控器急停),通过给遥控器模块添加daemon实现
 *
 */
static void EmergencyHandler()
{

    // 左下 拨上 停
    if (switch_is_down(rc_data[TEMP].rc.switch_left) && (rc_data[TEMP].rc.dial > 300 || robot_state == ROBOT_STOP)) // 还需添加重要应用和模块离线的判断
    {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    // 左中 正常
    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        robot_state = ROBOT_READY;
        // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        // gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        shoot_cmd_send.shoot_mode = SHOOT_ON;
        LOGINFO("[CMD] reinstate, robot ready");
    }
}

/**
 * @brief 根据左侧开关状态更新底盘和云台控制模式,防止模式切换时出现控制冲突(可能会导致数据残留以及数据覆盖)
 */
static void UpdateControlMode()
{

    // 更新云台控制模式
    if (rc_data[TEMP].key_count[KEY_PRESS][Key_R]) //
    {
        if (gimbal_control_mode != GIMBAL_CONTROL_VISION)
        {
            gimbal_control_mode = GIMBAL_CONTROL_VISION;
        }
    }
    else
    {
        if (gimbal_control_mode != GIMBAL_CONTROL_MOUSE)
        {
            gimbal_control_mode = GIMBAL_CONTROL_MOUSE;
        }
    }
}

/**
 * @brief 遥控器组合拨杆或键鼠触发电机重启和重新找零点
 */
static void RebootComboHandler()
{
    static uint8_t combo_last_state = 0;
    static uint16_t image_q_count_last = 0;
    uint8_t combo_now_state;
    uint8_t q_trigger;
    uint8_t image_fn_l_trigger;
    uint16_t image_q_count_now;

    // 左上+右下组合键（本车遥控映射下右下对应switch_is_up）
    combo_now_state = (switch_is_up(rc_data[TEMP].rc.switch_left) && switch_is_up(rc_data[TEMP].rc.switch_right));
    image_q_count_now = imageRoad_rc[TEMP].key_count[KEY_PRESS][Key_Q];
    // key_count 每次按下会累加，比较计数变化可保证每次按键都触发一次
    q_trigger = (image_q_count_now != image_q_count_last);
    image_fn_l_trigger = imageRC_key[3]; // 图传左自定义开关触发

    if ((combo_now_state && !combo_last_state) || q_trigger || image_fn_l_trigger)
    {
        chassis_cmd_send.chassis_mode = CHASSIS_FIND_ZERO;
        gimbal_cmd_send.reset_seq++;
    }

    imageRC_key[3] = 0; // one-shot触发，消费后清零
    combo_last_state = combo_now_state;
    image_q_count_last = image_q_count_now;
}

/* 机器人核心控制任务,1000Hz频率运行(必须高于视觉发送频率) */
void RobotCMDTask()
{
    // 从其他应用获取回传数据
#ifdef ONE_BOARD
    SubGetMessage(chassis_feed_sub, (void *)&chassis_fetch_data);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    chassis_fetch_data = *(Chassis_Upload_Data_s *)CANCommGet(cmd_can_comm);
#endif // GIMBAL_BOARD
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);
    SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    // gimbal_cmd_send. = chassis_fetch_data.yaw_total_angle;
    // 根据gimbal的反馈值计算云台和底盘正方向的夹角,不需要传参,通过static私有变量完成
    // CalcOffsetAngle();
    // 更新底盘和云台控制模式
    UpdateControlMode();

    if(imageRoad_rc[TEMP].rc.mode_sw==1 || imageRoad_rc[TEMP].rc.mode_sw==0)//开启图传遥控器控制
    {
        Imageroadcontrol();

    }
    else if(imageRoad_rc[TEMP].rc.mode_sw==2)//拨到右端，开启键鼠控制
    {
        imageMouseKeyset();
    }

    // robot_state = ROBOT_READY;
    // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
    if (gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE)
    {
        if (gimbal_cmd_send.hole_passing_mode == HOLE_PASSING_ON) // 过洞模式
        {
            // gimbal_cmd_send.pitch_up=0.0f;
            // gimbal_cmd_send.pitch_down=0.0f;
            first_non_hole_passing_set = 0; // 重置标志，方便下次退出过洞时预置俯仰角
            non_hole_passing_ready = 0;     // 重置非过洞模式完成标志
        }
        else if (gimbal_cmd_send.hole_passing_mode == HOLE_PASSING_OFF) // 非过洞模式
        {
            gimbal_cmd_send.pitch_down = PITCH_PRESET_DOWN_CMD;
            if (!first_non_hole_passing_set)
            {
                if (non_hole_passing_ready == 0)
                {
                    DWT_Delay(0.01f);
                    gimbal_cmd_send.pitch_up = gimbal_fetch_data.pitch_down_angle;
                    // gimbal_cmd_send.pitch_up = PITCH_PRESET_UP_CMD;
                }
                else
                {
                    non_hole_passing_ready = 0;
                    first_non_hole_passing_set = 1;
                }
                // DWT_Delay(0.001f);
            }
            if (fabsf(gimbal_fetch_data.pitch_down_angle - PITCH_PRESET_DOWN_CMD) <= 1.0f)
            {
                non_hole_passing_ready = 1;
            }
            // 上pitch俯仰角限幅
            if (gimbal_cmd_send.pitch_up > PITCH_UP_CMD_MAX)
            {
                gimbal_cmd_send.pitch_up = PITCH_UP_CMD_MAX;
            }
            else if (gimbal_cmd_send.pitch_up < PITCH_UP_CMD_MIN)
            {
                gimbal_cmd_send.pitch_up = PITCH_UP_CMD_MIN;
            }
        }
    }

    // 左中 遥控器控制
    if (switch_is_mid(rc_data[TEMP].rc.switch_left))
    {
        RemoteControlSet();
    }
    // 左上 过洞模式
    else if (switch_is_up(rc_data[TEMP].rc.switch_left))
    {
        // 跟随模式
        chassis_cmd_send.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        gimbal_cmd_send.gimbal_mode = GIMBAL_GYRO_MODE;
        ui_data.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        // //自由模式
        // chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        // gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;
        // ui_data.chassis_mode = CHASSIS_NO_FOLLOW;

        chassis_cmd_send.vy = 8.0f * (float)rc_data[TEMP].rc.rocker_r1; // 1竖直方向
        chassis_cmd_send.vx = 8.0f * (float)rc_data[TEMP].rc.rocker_r_; // _水平方向
        gimbal_cmd_send.yaw -= 0.0008f * (float)rc_data[TEMP].rc.rocker_l_;
        if (switch_is_mid(rc_data[TEMP].rc.switch_right)) // 右侧开关拨中，过洞模式
        {
            gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_ON;
        };
        // if(switch_is_up(rc_data[TEMP].rc.switch_right))  //右侧开关拨下，打弹
        // {
        //     shoot_cmd_send.shoot_mode = SHOOT_ON;
        //     shoot_cmd_send.friction_mode = FRICTION_ON;
        //     shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
        //     shoot_cmd_send.shoot_rate = 6;
        //     shoot_cmd_send.bullet_speed = 18;
        // }
        // if(switch_is_mid(rc_data[TEMP].rc.switch_right))  //右侧开关拨中，不打弹
        // {
        //     shoot_cmd_send.shoot_mode = SHOOT_OFF;
        // }

        // MouseKeySet();

        // if(switch_is_down(rc_data[TEMP].rc.switch_right))  //左右侧开关同时拨上，开启自瞄
        // {
        //     VisionControl();//目前关闭了摩擦轮和拨盘
        // }
        // else if(switch_is_mid(rc_data[TEMP].rc.switch_right))  //右侧开关拨中，不打弹
        // {
        //     VisionControl();//目前关闭了摩擦轮和拨盘
        //     shoot_cmd_send.friction_mode = FRICTION_OFF;
        // }
    }
    // 左侧开关状态为[下],(@todo或视觉未识别到目标),急停
    else if (switch_is_down(rc_data[TEMP].rc.switch_left))
    {
        first_non_hole_passing_set = 0; // 重置标志，方便下次退出过洞时预置俯仰角
        non_hole_passing_ready = 0;     // 重置非过洞模式完成标志
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;

        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        LOGERROR("[CMD] emergency stop!");
    }
    if (gimbal_fetch_data.gimbal_state == GIMBAL_DEAD) // 云台死了，正常情况下是被断电或者被打死了
    {
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
        gimbal_cmd_send.hole_passing_mode = HOLE_PASSING_OFF;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;      //!!!
    }
    // EmergencyHandler(); // 处理模块离线和遥控器急停等紧急情况

    // 跟随完成标志,由底盘上传,给云台用来判断是否完成跟随,以便进行下一步动作(比如过洞时调整俯仰角)
    gimbal_cmd_send.follow_complete_flag = chassis_fetch_data.follow_complete_flag;
    // 机器人等级和发射机构当前热量数据
    shoot_cmd_send.robot_level = chassis_fetch_data.robot_level;
    shoot_cmd_send.rest_heat = (uint8_t)chassis_fetch_data.shooter_17mm_1_barrel_heat;
    shoot_cmd_send.actual_bullet_speed = chassis_fetch_data.initial_speed / 10.0f; // 速度单位转换为m/s
    shoot_cmd_send.game_status = chassis_fetch_data.game_status;
    
    // 设置视觉发送数据
    VisionSet_Speed_Colour(24.5f,chassis_fetch_data.robot_color);
    if (gimbal_cmd_send.pitch_up > PITCH_UP_CMD_MAX)
    {
        gimbal_cmd_send.pitch_up = PITCH_UP_CMD_MAX;
    }
    else if (gimbal_cmd_send.pitch_up < PITCH_UP_CMD_MIN)
    {
        gimbal_cmd_send.pitch_up = PITCH_UP_CMD_MIN;
    }
              
    // 复位触发：左上+右下组合键 或 Q键
    RebootComboHandler();
    //如果车身倾斜90度及以上，认为车翻了，急停
    if (fabs(gimbal_fetch_data.roll) >= 90.0f)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;

        first_non_hole_passing_set = 0; // 重置标志，方便下次退出过洞时预置俯仰角
        non_hole_passing_ready = 0;     // 重置非过洞模式完成标志
        gimbal_cmd_send.yaw = gimbal_fetch_data.gimbal_imu_data.YawTotalAngle;
    }

    // UI部分
    chassis_cmd_send.hole_passing_mode = gimbal_cmd_send.hole_passing_mode; // 过洞模式
    chassis_cmd_send.shoot_rate = (uint8_t)shoot_cmd_send.shoot_rate; // 射频
    chassis_cmd_send.friction_mode = shoot_cmd_send.friction_mode; // 摩擦轮状态
    chassis_cmd_send.load_mode = shoot_cmd_send.load_mode; //  拨盘状态

    // 推送消息,双板通信,视觉通信等
    // 其他应用所需的控制数据在remotecontrolsetmode和mousekeysetmode中完成设置
#ifdef ONE_BOARD
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
#endif // ONE_BOARD
#ifdef GIMBAL_BOARD
    CANCommSend(cmd_can_comm, (void *)&chassis_cmd_send);
#endif // GIMBAL_BOARD
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
}
/**
 * mode = 1:支持连按,即一直是按下的值
 * mode = 0:不支持连按
 * */
uint8_t imageRC_Scan(uint8_t mode)
{
    static uint8_t key_up=1;//按键按松开标志
    if(mode)key_up=1;  //支持连按
    if(key_up&&(imageRoad_rc[TEMP].rc.pause||imageRoad_rc[TEMP].rc.trigger||imageRoad_rc[TEMP].rc.fn_l||imageRoad_rc[TEMP].rc.fn_r))
    {
        key_up=0;
        if(imageRoad_rc[TEMP].rc.pause)return 1;
        else if(imageRoad_rc[TEMP].rc.trigger)return 2;
        else if(imageRoad_rc[TEMP].rc.fn_l)return 3;
        else if(imageRoad_rc[TEMP].rc.fn_r)return 4;
    }else if(!imageRoad_rc[TEMP].rc.pause&&!imageRoad_rc[TEMP].rc.trigger&&!imageRoad_rc[TEMP].rc.fn_l&&!imageRoad_rc[TEMP].rc.fn_r)key_up=1;
    return 0;// 无按键按下
}

