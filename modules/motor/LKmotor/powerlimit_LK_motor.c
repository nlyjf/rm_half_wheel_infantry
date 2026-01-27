#include "powerlimit_LK_motor.h"
#include "stdlib.h"
#include "general_def.h"
#include "daemon.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static uint8_t idx;
static PowerLimitLKMotorInstance *lkmotor_instance[POWERLIMIT_LK_MOTOR_MX_CNT] = {NULL};
static CANInstance *sender_instance; // 多电机发送时使用的caninstance(当前保存的是注册的第一个电机的caninstance)
// 后续考虑兼容单电机和多电机指令.

/**
 * @brief 电机反馈报文解析
 *
 * @param _instance 发生中断的caninstance
 */
static void PowerLimitLKMotorDecode(CANInstance *_instance)
{
    PowerLimitLKMotorInstance *motor = (PowerLimitLKMotorInstance *)_instance->id; // 通过caninstance保存的father id获取对应的motorinstance
    PowerLimitLKMotor_Measure_t *measure = &motor->measure;
    uint8_t *rx_buff = _instance->rx_buff;

    DaemonReload(motor->daemon); // 喂狗
    measure->feed_dt = DWT_GetDeltaT(&measure->feed_dwt_cnt);

    measure->last_ecd = measure->ecd;
    measure->ecd = (uint16_t)((rx_buff[7] << 8) | rx_buff[6]);

    measure->angle_single_round = ECD_ANGLE_COEF_LK * measure->ecd;

    measure->speed_rads = (1 - SPEED_SMOOTH_COEF) * measure->speed_rads +
                          DEGREE_2_RAD * SPEED_SMOOTH_COEF * (float)((int16_t)(rx_buff[5] << 8 | rx_buff[4]));

    measure->real_current = (1 - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rx_buff[3] << 8 | rx_buff[2]));

    measure->temperature = rx_buff[1];

    if (measure->ecd - measure->last_ecd > 32768)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -32768)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
}

static void PowerLimitLKMotorLostCallback(void *motor_ptr)
{
    PowerLimitLKMotorInstance *motor = (PowerLimitLKMotorInstance *)motor_ptr;
    LOGWARNING("[PowerLimitLKMotor] motor lost, id: %d", motor->motor_can_ins->tx_id);
}

PowerLimitLKMotorInstance *PowerLimitLKMotorInit(Motor_Init_Config_s *config)
{
    PowerLimitLKMotorInstance *motor = (PowerLimitLKMotorInstance *)malloc(sizeof(PowerLimitLKMotorInstance));
    memset(motor, 0, sizeof(PowerLimitLKMotorInstance));

    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    motor->motor_type= config->motor_type;
    config->can_init_config.id = motor;
    config->can_init_config.can_module_callback = PowerLimitLKMotorDecode;
    config->can_init_config.rx_id = 0x140 + config->can_init_config.tx_id;
    config->can_init_config.tx_id = config->can_init_config.tx_id + 0x280 - 1; // 这样在发送写入buffer的时候更方便,因为下标从0开始,LK多电机发送id为0x280
    motor->motor_can_ins = CANRegister(&config->can_init_config);
    switch (motor->motor_type)
    {
    case LK7015:
        motor->A= 8.88216301e-12f;
        motor->KI2 = 0.253211814f;
        motor->KP  = 0.0962141794f;
        motor->KW1 = 6.55009322e-14f;
        break;
    default:
        break;
    }
    if (idx == 0) // 用第一个电机的can instance发送数据
    {
        sender_instance = motor->motor_can_ins;
        sender_instance->tx_id = 0x280; //  修改tx_id为0x280,用于多电机发送,不用管其他LKMotorInstance的tx_id,它们仅作初始化用
    }

    PowerLimitLKMotorEnable(motor);
    DWT_GetDeltaT(&motor->measure.feed_dwt_cnt);
    lkmotor_instance[idx++] = motor;

    Daemon_Init_Config_s daemon_config = {
        .callback = PowerLimitLKMotorLostCallback,
        .owner_id = motor,
        .reload_count = 5, // 50ms
    };
    motor->daemon = DaemonRegister(&daemon_config);

    return motor;
}
float PowerLimitLKMotorGetPowerEstimate(PowerLimitLKMotorInstance *motor)
{
    return motor->Power_Estimate;
}
void LK_Power_Limit_Control(PowerLimitLKMotorInstance *motor,float* ref)
{
    // 若功率为正则考虑功率控制限制
    if (motor->Power_Estimate > 0.0f)
    {
        if (motor->Power_Factor >= 1.0f)
        {
            // 无需功率控制
        }
        else
        {
            // 需要功率控制

            float gear = 1.0f;
            const float w = motor->measure.speed_rads / gear;
            const float wabs = fabs(w); // rad/s 输出轴

            // P_target = factor * P_estimate
            const float a = motor->KI2;
            const float b = motor->KP * w;
            const float c = motor->A + motor->KW1 * wabs  - motor->Power_Factor * motor->Power_Estimate;

            float I_A = 0.0f; // 目标电流(A)
            float delta = b * b - 4.0f * a * c;
            if (delta < 0.0f)
            {
                I_A = 0.0f;
            }
            else
            {
                float h;
                arm_sqrt_f32(delta, &h);
                float r1 = (-b + h) / (2.0f * a);
                float r2 = (-b - h) / (2.0f * a);
                // 依据原参考的符号择优，否则取绝对值较小
                if (((*ref) > 0 && r1 > 0) || ((*ref) < 0 && r1 < 0))
                    I_A = r1;
                else if (((*ref) > 0 && r2 > 0) || ((*ref) < 0 && r2 < 0))
                    I_A = r2;
                else
                    I_A = (fabsf(r1) < fabsf(r2)) ? r1 : r2;
            }

            // 将 A 转回电流指令计数（与 current_PID/real_current 一致）
            float I_cmd = I_A / LK_CURRENT_MAX_A * LK_CURRENT_CMD_MAX;

            *ref = I_cmd;
        }
    }
}
// 设置参考值
void PowerLimitLKMotorSetPowerFactor(PowerLimitLKMotorInstance *motor, float factor)
{
    motor->Power_Factor = factor;
}
/*
* @note 电机功率计算公式:
* P = K_0 * I * ω + K_1 * ω^2 + K_2 * I^2 + A
* @param motor 电机实例指针
* @param Current 电机电流值,需要转换为A再输入进来，因为瓴控的输入和输出不同
* @param Omega 电机角速度经过减速箱后,需要转换为rad/s
* @return 计算得到的功率值,单位W
*/
float PowerLimitLKMotorPowerCalculate(PowerLimitLKMotorInstance *motor,float Current)
{   
    switch (motor->motor_type)
    {
    case LK7015:
        return (motor->A + motor->KW1 * fabs(motor->measure.speed_rads)  + motor->KI2 * Current* Current + motor->KP * motor->measure.speed_rads*Current);
        break;

    default:
        break;
    }
}
/* 第一个电机的can instance用于发送数据,向其tx_buff填充数据 */
void PowerLimitLKMotorControl()
{
    float pid_measure, pid_ref;
    int16_t set;
    PowerLimitLKMotorInstance *motor;
    PowerLimitLKMotor_Measure_t *measure;
    Motor_Control_Setting_s *setting;

    for (size_t i = 0; i < idx; ++i)
    {
        motor = lkmotor_instance[i];
        measure = &motor->measure;
        setting = &motor->motor_settings;
        pid_ref = motor->pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1;

        if ((setting->close_loop_type & ANGLE_LOOP) && setting->outer_loop_type == ANGLE_LOOP)
        {
            if (setting->angle_feedback_source == OTHER_FEED)
                pid_measure = *motor->other_angle_feedback_ptr;
            else
                pid_measure = measure->real_current;
            pid_ref = PIDCalculate(&motor->angle_PID, pid_measure, pid_ref);
            if (setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor->speed_feedforward_ptr;
        }

        if ((setting->close_loop_type & SPEED_LOOP) && setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))
        {
            if (setting->angle_feedback_source == OTHER_FEED)
                pid_measure = *motor->other_speed_feedback_ptr;
            else
                pid_measure = measure->speed_rads*RAD_2_DEGREE;
            pid_ref = PIDCalculate(&motor->speed_PID, pid_measure, pid_ref);
            if (setting->feedforward_flag & CURRENT_FEEDFORWARD)
                pid_ref += *motor->current_feedforward_ptr;
        }

        if (setting->close_loop_type & CURRENT_LOOP)
        {
            motor->Power_Estimate=PowerLimitLKMotorPowerCalculate(motor,pid_ref/LK_CURRENT_CMD_MAX*LK_CURRENT_MAX_A);
            LK_Power_Limit_Control(motor,&pid_ref);
            pid_ref = PIDCalculate(&motor->current_PID, measure->real_current, pid_ref);
        }

        set = (int16_t)pid_ref;

        // 这里随便写的,为了兼容多电机命令.后续应该将tx_id以更好的方式表达电机id,单独使用一个CANInstance,而不是用第一个电机的CANInstance
        memcpy(sender_instance->tx_buff + (motor->motor_can_ins->tx_id - 0x280) * 2, &set, sizeof(uint16_t));

        if (motor->stop_flag == MOTOR_STOP)
        { // 若该电机处于停止状态,直接将发送buff置零
            memset(sender_instance->tx_buff + (motor->motor_can_ins->tx_id - 0x280) * 2, 0, sizeof(uint16_t));
        }
    }

    if (idx) // 如果有电机注册了
        CANTransmit(sender_instance, 0.2);
}

void PowerLimitLKMotorStop(PowerLimitLKMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void PowerLimitLKMotorEnable(PowerLimitLKMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

void PowerLimitLKMotorSetRef(PowerLimitLKMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

uint8_t PowerLimitLKMotorIsOnline(PowerLimitLKMotorInstance *motor)
{
    return DaemonIsOnline(motor->daemon);
}
