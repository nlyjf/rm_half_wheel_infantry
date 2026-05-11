/**
 * @file referee.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2022-11-18
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "referee_task.h"
#include "robot_def.h"
#include "rm_referee.h"
#include "referee_UI.h"
#include "string.h"
#include "cmsis_os.h"
#include "remote_control.h"
extern RC_ctrl_t *rc_data; 
static Referee_Interactive_info_t *Interactive_data; // UI绘制需要的机器人状态数据
static referee_info_t *referee_recv_info;            // 接收到的裁判系统数据

uint8_t UI_Seq;                                      // 包序号，供整个referee文件使用
// @todo 不应该使用全局变量

/**
 * @brief  判断各种ID，选择客户端ID
 * @param  referee_info_t *referee_recv_info
 * @retval none
 * @attention
 */
static void DeterminRobotID()
{
    // id小于7是红色,大于7是蓝色,0为红色，1为蓝色   #define Robot_Red 0    #define Robot_Blue 1
    referee_recv_info->referee_id.Robot_Color = referee_recv_info->GameRobotState.robot_id > 7 ? Robot_Blue : Robot_Red;
    referee_recv_info->referee_id.Robot_ID = referee_recv_info->GameRobotState.robot_id;
    referee_recv_info->referee_id.Cilent_ID = 0x0100 + referee_recv_info->referee_id.Robot_ID; // 计算客户端ID
    referee_recv_info->referee_id.Receiver_Robot_ID = 0;
}

static void MyUIRefresh(referee_info_t *referee_recv_info, Referee_Interactive_info_t *_Interactive_data);
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data); // 模式切换检测
static void RobotModeTest(Referee_Interactive_info_t *_Interactive_data); // 测试用函数，实现模式自动变化

referee_info_t *UITaskInit(UART_HandleTypeDef *referee_usart_handle, Referee_Interactive_info_t *UI_data)
{
    referee_recv_info = RefereeInit(referee_usart_handle); // 初始化裁判系统的串口,并返回裁判系统反馈数据指针
    Interactive_data = UI_data;                            // 获取UI绘制需要的机器人状态数据
    referee_recv_info->init_flag = 1;
    return referee_recv_info;
}

void UITask()
{
    // RobotModeTest(Interactive_data); // 测试用函数，实现模式自动变化,用于检查该任务和裁判系统是否连接正常
    MyUIRefresh(referee_recv_info, Interactive_data);

    // MyUIRefresh(referee_recv_info,Interactive_data);
}
static Graph_Data_t UI_chassis_line[10];//底盘准线
static Graph_Data_t UI_shoot_line[10]; // 射击准线
static Graph_Data_t UI_Energy[3];      // 电容能量条
static String_Data_t UI_State_sta[7];  // 机器人状态,静态只需画一次
static String_Data_t UI_State_dyn[7];  // 机器人状态,动态先add才能change
static Graph_Data_t UI_state_dyn[5];
//static Graph_Data_t UI_state_dyn[8];//图形化状态，黄色代表关闭，绿色代表打开。底盘
static uint32_t shoot_line_location[10] = {540, 960, 490, 515, 565};

void MyUIInit()
{
    while (!referee_recv_info->init_flag);
    while (referee_recv_info->GameState.game_progress != 4)
        osDelay(100); // 若还未收到裁判系统数据,等待一段时间后再检查

    DeterminRobotID();                                            // 确定ui要发送到的目标客户端
    UIDelete(&referee_recv_info->referee_id, UI_Data_Del_ALL, 0); // 清空UI

    // 绘制发射基准线
    UILineDraw(&UI_chassis_line[0], "sl0", UI_Graph_ADD, 0, UI_Color_Yellow, 3,520, 50, 720, 260);
    UILineDraw(&UI_chassis_line[1], "sl1", UI_Graph_ADD, 0, UI_Color_Yellow, 3, 1575, 50, 1350, 260);
    // UILineDraw(&UI_shoot_line[2], "sl2", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[2], 1110, shoot_line_location[2]);
    // UILineDraw(&UI_shoot_line[3], "sl3", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[3], 1110, shoot_line_location[3]);
    // UILineDraw(&UI_shoot_line[4], "sl4", UI_Graph_ADD, 7, UI_Color_Yellow, 2, 810, shoot_line_location[4], 1110, shoot_line_location[4]);
    UIGraphRefresh(&referee_recv_info->referee_id, 5, UI_chassis_line[0], UI_chassis_line[1], UI_shoot_line[2], UI_shoot_line[3], UI_shoot_line[4]);

    // 绘制车辆状态标志指示
    UICharDraw(&UI_State_sta[0], "ss0", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 612, 800, "chassis:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[0]);
    UICharDraw(&UI_State_sta[1], "ss1", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 800, "vision:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[1]);
    UICharDraw(&UI_State_sta[2], "ss2", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 750, "shoot_mode:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[2]);
    UICharDraw(&UI_State_sta[3], "ss3", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 912, 800, "friction:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[3]);
    UICharDraw(&UI_State_sta[4], "ss4", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 700, "hole:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[4]);
    UICharDraw(&UI_State_sta[5], "ss5", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 650, "shoot_rate(E)");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[5]);
    // UICharDraw(&UI_State_sta[6], "ss6", UI_Graph_ADD, 8, UI_Color_Yellow, 15, 2, 150, 600, "chassis_speed");
    // UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[6]);
    // UICharDraw(&UI_State_sta[4], "ss4", UI_Graph_ADD, 8, UI_Color_Pink, 15, 2, 150, 550, "lid:");
    // UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[4]);

    // 绘制车辆状态标志，动态
    // 由于初始化时xxx_last_mode默认为0，所以此处对应UI也应该设为0时对应的UI，防止模式不变的情况下无法置位flag，导致UI无法刷新
    // UICircleDraw(&UI_state_dyn[0], "sd0", UI_Graph_ADD, 8, UI_Color_Black,20, 290, 790,10);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[0]);
    // UICircleDraw(&UI_state_dyn[1], "sd1", UI_Graph_ADD, 8, UI_Color_Yellow, 20, 290, 740, 10);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[1]);
    // UICircleDraw(&UI_state_dyn[2], "sd2", UI_Graph_ADD, 8, UI_Color_Yellow, 20, 290, 690, 10);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[2]);
    // UICircleDraw(&UI_state_dyn[3], "sd3", UI_Graph_ADD, 8, UI_Color_Yellow, 20, 290, 640, 10);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[3]);
    // UIIntDraw(&UI_state_dyn[4], "sd4", UI_Graph_ADD,8,UI_Color_Orange,20,2,310,600,1);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[4]);
    // UIIntDraw(&UI_state_dyn[5], "sd5", UI_Graph_ADD,8,UI_Color_Orange,20,2,310,550,1);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[5]);
    // UICharDraw(&UI_state_dyn[4], "sd4", UI_Graph_ADD, 8, UI_Color_Yellow, 15,2, 270, 550, );
    UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_ADD, 8, UI_Color_White, 15, 2, 732, 800, "zeroforce");//底盘
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[0]);
    UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 320, 800, "IDLE ");//vision
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[1]);
    UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 320, 750, "stop");//shoot_mode
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[2]);
    UICharDraw(&UI_State_dyn[3], "sd3", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 1050, 800, "off");//friction
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[3]);
    UICharDraw(&UI_State_dyn[4], "hp0", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 320, 700, "off");//hole_passing
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[4]);
    UICharDraw(&UI_State_dyn[5], "sd8", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 1050, 750, "cap off");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[5]);
    // UICharDraw(&UI_State_dyn[4], "sd7", UI_Graph_ADD, 8, UI_Color_Main, 15, 2, 732, 750, "stop");
    // UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[4]);
    // UIIntDraw(&UI_state_dyn[0], "sd4", UI_Graph_ADD,8,UI_Color_Main,20,2,310,700,1);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[0]);
    UIIntDraw(&UI_state_dyn[4], "sr0", UI_Graph_ADD,8,UI_Color_Main,20,2,380,650,1);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[4]);
    // UIIntDraw(&UI_state_dyn[2], "sd6", UI_Graph_ADD,8,UI_Color_Main,20,2,410,600,1);
    // UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[2]);

    // 底盘功率显示，静态
    UICharDraw(&UI_State_sta[6], "ss6", UI_Graph_ADD, 7, UI_Color_Green, 18, 2, 620, 230, "Power:");
    UICharRefresh(&referee_recv_info->referee_id, UI_State_sta[6]);
    // 能量条框
    UIRectangleDraw(&UI_Energy[0], "ss7", UI_Graph_ADD, 7, UI_Color_Green, 2, 720, 140, 1220, 180);
    UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_Energy[0]);

    // 底盘功率显示,动态
    UIFloatDraw(&UI_Energy[1], "sd5", UI_Graph_ADD, 8, UI_Color_Green, 18, 2, 2, 750, 230, 24000);
    // 能量条初始状态
    UILineDraw(&UI_Energy[2], "sd6", UI_Graph_ADD, 8, UI_Color_Pink, 30, 720, 160, 1020, 160);
    UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[1], UI_Energy[2]);
}

// 测试用函数，实现模式自动变化,用于检查该任务和裁判系统是否连接正常
static uint8_t count = 0;
static uint16_t count1 = 0;
static void RobotModeTest(Referee_Interactive_info_t *_Interactive_data) // 测试用函数，实现模式自动变化
{
    count++;
    if (count >= 50)
    {
        count = 0;
        count1++;
    }
    switch (count1 % 4)
    {
    case 0:
    {
        _Interactive_data->chassis_mode = CHASSIS_ZERO_FORCE;
        _Interactive_data->gimbal_mode = GIMBAL_ZERO_FORCE;
        _Interactive_data->shoot_mode = SHOOT_ON;
        _Interactive_data->friction_mode = FRICTION_ON;
        _Interactive_data->lid_mode = LID_OPEN;
        _Interactive_data->Chassis_Power_Data.chassis_power_mx += 3.5;
        if (_Interactive_data->Chassis_Power_Data.chassis_power_mx >= 18)
            _Interactive_data->Chassis_Power_Data.chassis_power_mx = 0;
        break;
    }
    case 1:
    {
        _Interactive_data->chassis_mode = CHASSIS_ROTATE;
        _Interactive_data->gimbal_mode = GIMBAL_FREE_MODE;
        _Interactive_data->shoot_mode = SHOOT_OFF;
        _Interactive_data->friction_mode = FRICTION_OFF;
        _Interactive_data->lid_mode = LID_CLOSE;
        break;
    }
    case 2:
    {
        _Interactive_data->chassis_mode = CHASSIS_NO_FOLLOW;
        _Interactive_data->gimbal_mode = GIMBAL_GYRO_MODE;
        _Interactive_data->shoot_mode = SHOOT_ON;
        _Interactive_data->friction_mode = FRICTION_ON;
        _Interactive_data->lid_mode = LID_OPEN;
        break;
    }
    case 3:
    {
        _Interactive_data->chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
        _Interactive_data->gimbal_mode = GIMBAL_ZERO_FORCE;
        _Interactive_data->shoot_mode = SHOOT_OFF;
        _Interactive_data->friction_mode = FRICTION_OFF;
        _Interactive_data->lid_mode = LID_CLOSE;
        break;
    }
    default:
        break;
    }
}

static void MyUIRefresh(referee_info_t *referee_recv_info, Referee_Interactive_info_t *_Interactive_data)
{
    UIChangeCheck(_Interactive_data);
    // chassis
    if (_Interactive_data->Referee_Interactive_Flag.chassis_flag == 1)
    {
        switch (_Interactive_data->chassis_mode)
        {
        case CHASSIS_ZERO_FORCE:
            UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_White, 15, 2, 732, 800, "zeroforce");
            break;
        case CHASSIS_ROTATE:
            UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_Orange, 15, 2, 732, 800, "rotate   ");
            // 此处注意字数对齐问题，字数相同才能覆盖掉
            break;
        case CHASSIS_NO_FOLLOW:
            UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 732, 800, "nofollow ");
            break;
        case CHASSIS_FOLLOW_GIMBAL_YAW:
            UICharDraw(&UI_State_dyn[0], "sd0", UI_Graph_Change, 8, UI_Color_Green, 15, 2, 732, 800, "follow   ");
            break;
        }
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[0]);
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 0;
    }
    // // gimbal
    // if (_Interactive_data->Referee_Interactive_Flag.gimbal_flag == 1)
    // {
    //     switch (_Interactive_data->gimbal_mode)
    //     {
    //     case GIMBAL_ZERO_FORCE:
    //     {
    //         UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 270, 700, "zeroforce");
    //         break;
    //     }
    //     case GIMBAL_FREE_MODE:
    //     {
    //         UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 270, 700, "free     ");
    //         break;
    //     }
    //     case GIMBAL_GYRO_MODE:
    //     {
    //         UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 270, 700, "gyro     ");
    //         break;
    //     }
    //     }
    //     UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[1]);
    //     _Interactive_data->Referee_Interactive_Flag.gimbal_flag = 0;
    // }
        //vision
    if (_Interactive_data->Referee_Interactive_Flag.vision_flag == 1)
    {
        switch (_Interactive_data->vision_mode)
        {
        case VISION_MODE_AUTO_AIM:
            UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Green, 15, 2, 320, 800, "AUTO ");
            break;
        case VISION_MODE_SMALL_BUFF:
            UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Cyan, 15, 2, 320, 800, "SMALL");
            break;
        case VISION_MODE_BIG_BUFF:
            UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Orange, 15, 2, 320, 800, "BIG  ");
            break;
        case VISION_MODE_RUN:
            UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 320, 800, "RUN  ");
            break;
        case VISION_MODE_IDLE:
        default:
            UICharDraw(&UI_State_dyn[1], "sd1", UI_Graph_Change, 8, UI_Color_Main, 15, 2, 320, 800, "IDLE ");
            break;
        }
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[1]);
        _Interactive_data->Referee_Interactive_Flag.vision_flag = 0;
    }
    if(_Interactive_data->Referee_Interactive_Flag.hole_passing_mode_flag==1)
    {
        if(_Interactive_data->hole_passing_mode==1)
        {
            UICharDraw(&UI_State_dyn[4], "hp0", UI_Graph_Change, 8, UI_Color_Green, 15, 2, 320, 700, "on");
        }
        else
        {
            UICharDraw(&UI_State_dyn[4], "hp0", UI_Graph_Change, 8, UI_Color_Main, 15, 2, 320, 700, "off");
        }
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[4]);
        _Interactive_data->Referee_Interactive_Flag.hole_passing_mode_flag = 0;
    }
    // shoot
    if (_Interactive_data->Referee_Interactive_Flag.shoot_flag == 1)
    {
        switch (_Interactive_data->shoot_mode)
        {
        case 0:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Main, 15, 2, 320, 750, "off     ");
            break;
        case 1:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Pink, 15, 2, 320, 750, "reverse ");
            break;
        case 2:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Cyan, 15, 2, 320, 750, "single  ");
            break;
        case 3:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Yellow, 15, 2, 320, 750, "triple  ");
            break;
        case 4:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Orange, 15, 2, 320, 750, "burst   ");
            break;
        default:
            UICharDraw(&UI_State_dyn[2], "sd2", UI_Graph_Change, 8, UI_Color_Main, 15, 2, 320, 750, "off     ");
            break;
        }
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[2]);
        _Interactive_data->Referee_Interactive_Flag.shoot_flag = 0;
    }
    // friction
    if (_Interactive_data->Referee_Interactive_Flag.friction_flag == 1)
    {
        uint32_t color = _Interactive_data->friction_mode == 1 ? UI_Color_Green : UI_Color_Main;
        UICharDraw(&UI_State_dyn[3], "sd3", UI_Graph_Change, 8, color, 15, 2, 1050, 800, _Interactive_data->friction_mode == 1 ? "on " : "off");
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[3]);
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 0;
    }
    if (_Interactive_data->Referee_Interactive_Flag.cap_flag == 1)
    {
        uint32_t color = _Interactive_data->cap_mode ? UI_Color_Green : UI_Color_Main;
        UICharDraw(&UI_State_dyn[5], "sd8", UI_Graph_Change, 8, color, 15, 2, 1050, 750, _Interactive_data->cap_mode ? "cap on " : "cap off");
        UICharRefresh(&referee_recv_info->referee_id, UI_State_dyn[5]);
        _Interactive_data->Referee_Interactive_Flag.cap_flag = 0;
    }
    // friction_rate
    // if (_Interactive_data->Referee_Interactive_Flag.speed_flag == 1)
    // {
    //     switch ((int)_Interactive_data->bullet_speed)
    //     {
    //     case 15:
    //     UIIntDraw(&UI_state_dyn[0], "sd4", UI_Graph_Change,8,UI_Color_Main,20,2,310,700,1);
    //         break;
    //     case 18:
    //     UIIntDraw(&UI_state_dyn[0], "sd4", UI_Graph_Change,8,UI_Color_Main,20,2,310,700,2);
    //         break;
    //     case 30:
    //     UIIntDraw(&UI_state_dyn[0], "sd4", UI_Graph_Change,8,UI_Color_Main,20,2,310,700,3);
    //         break;
    //     default:
    //     // UIIntDraw(&UI_state_dyn[4], "sd4", UI_Graph_Change,8,UI_Color_Orange,15,2,310,600,1);
    //         break;
    //     }
    //     UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[0]);
    //     _Interactive_data->Referee_Interactive_Flag.speed_flag = 0;

    // }
    //shoot_rate
    if (_Interactive_data->Referee_Interactive_Flag.shoot_rate_flag == 1)
    {
       UIIntDraw(&UI_state_dyn[4], "sr0", UI_Graph_Change,8,UI_Color_Main,20,2,380,650,(int)_Interactive_data->shoot_rate);
       UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[4]);
       _Interactive_data->Referee_Interactive_Flag.shoot_rate_flag = 0;
    }
    //chassis_speed
    // if(_Interactive_data->Referee_Interactive_Flag.chassis_speed_flag == 1)
    // {
    //     switch ((int)_Interactive_data->chassis_speed_buff)
    //     {
    //     case 3:
    //         UIIntDraw(&UI_state_dyn[2], "sd6", UI_Graph_Change,8,UI_Color_Main,20,2,410,600,1);
    //         break;
    //     case 5:
    //         UIIntDraw(&UI_state_dyn[2], "sd6", UI_Graph_Change,8,UI_Color_Main,20,2,410,600,2);
    //         break;
    //     case 7:
    //         UIIntDraw(&UI_state_dyn[2], "sd6", UI_Graph_Change,8,UI_Color_Main,20,2,410,600,3);
    //         break;
    //     case 9:
    //         UIIntDraw(&UI_state_dyn[2], "sd6", UI_Graph_Change,8,UI_Color_Main,20,2,410,600,4);
    //         break;
    //     default:
    //         break;
    //     }
    //     UIGraphRefresh(&referee_recv_info->referee_id, 1, UI_state_dyn[2]);
    //    _Interactive_data->Referee_Interactive_Flag.chassis_speed_flag = 0;
    // }


    if (_Interactive_data->Referee_Interactive_Flag.Power_flag == 1)
    {
        UIFloatDraw(&UI_Energy[1], "sd5", UI_Graph_Change, 8, UI_Color_Green, 18, 2, 2, 750, 230, _Interactive_data->Chassis_Power_Data.chassis_power_mx * 1000);
        UILineDraw(&UI_Energy[2], "sd6", UI_Graph_Change, 8, UI_Color_Pink, 30, 720, 160, (uint32_t)(720 + _Interactive_data->Chassis_Power_Data.chassis_power_mx * 5), 160);
        UIGraphRefresh(&referee_recv_info->referee_id, 2, UI_Energy[1], UI_Energy[2]);
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 0;
    }
}

/**
 * @brief  模式切换检测,模式发生切换时，对flag置位
 * @param  Referee_Interactive_info_t *_Interactive_data
 * @retval none
 * @attention
 */
static void UIChangeCheck(Referee_Interactive_info_t *_Interactive_data)
{
    if (_Interactive_data->chassis_mode != _Interactive_data->chassis_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.chassis_flag = 1;
        _Interactive_data->chassis_last_mode = _Interactive_data->chassis_mode;
    }

    if (_Interactive_data->gimbal_mode != _Interactive_data->gimbal_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.gimbal_flag = 1;
        _Interactive_data->gimbal_last_mode = _Interactive_data->gimbal_mode;
    }

    if (_Interactive_data->shoot_mode != _Interactive_data->shoot_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.shoot_flag = 1;
        _Interactive_data->shoot_last_mode = _Interactive_data->shoot_mode;
    }
    if(_Interactive_data->shoot_rate != _Interactive_data->shoot_last_rate)
    {
        _Interactive_data->Referee_Interactive_Flag.shoot_rate_flag = 1;
        _Interactive_data->shoot_last_rate = _Interactive_data->shoot_rate;
    }
    if (_Interactive_data->friction_mode != _Interactive_data->friction_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.friction_flag = 1;
        _Interactive_data->friction_last_mode = _Interactive_data->friction_mode;
    }

    if (_Interactive_data->lid_mode != _Interactive_data->lid_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.lid_flag = 1;
        _Interactive_data->lid_last_mode = _Interactive_data->lid_mode;
    }
    if(_Interactive_data->bullet_speed != _Interactive_data->bullet_speed_last)
    {
        _Interactive_data->Referee_Interactive_Flag.speed_flag = 1;
        _Interactive_data->bullet_speed_last = _Interactive_data->bullet_speed;
    }
    if (_Interactive_data->Chassis_Power_Data.chassis_power_mx != _Interactive_data->Chassis_last_Power_Data.chassis_power_mx)
    {
        _Interactive_data->Referee_Interactive_Flag.Power_flag = 1;
        _Interactive_data->Chassis_last_Power_Data.chassis_power_mx = _Interactive_data->Chassis_Power_Data.chassis_power_mx;
    }
    if (_Interactive_data->vision_mode != _Interactive_data->vision_last_mode){
        _Interactive_data->Referee_Interactive_Flag.vision_flag = 1;
        _Interactive_data->vision_last_mode = _Interactive_data->vision_mode;
    }
    if (_Interactive_data->chassis_speed_buff != _Interactive_data->chassis_last_speed)
    {
        _Interactive_data->Referee_Interactive_Flag.chassis_speed_flag = 1;
         _Interactive_data->chassis_last_speed =  _Interactive_data->chassis_speed_buff;
    }
    if (_Interactive_data->hole_passing_mode != _Interactive_data->hole_passing_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.hole_passing_mode_flag = 1;
        _Interactive_data->hole_passing_last_mode = _Interactive_data->hole_passing_mode;
    }
    if (_Interactive_data->cap_mode != _Interactive_data->cap_last_mode)
    {
        _Interactive_data->Referee_Interactive_Flag.cap_flag = 1;
        _Interactive_data->cap_last_mode = _Interactive_data->cap_mode;
    }
}
