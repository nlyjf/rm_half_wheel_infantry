#ifndef CHASSIS_POWER_CTRL_H
#define CHASSIS_POWER_CTRL_H

#include <stdint.h>
#include "arm_math.h"
#include "RLS.h"

// 舵向电机 (Steer/Angle) = 0, 行进电机 (Drive/Velocity) = 1
typedef struct {
    float Torque[2];      // 当前电机反馈的力矩电流
    float Omiga[2];       // 当前电机反馈的角速度(转速)
    float Torque_2[2];    // 力矩电流平方
    float Omiga_2[2];     // 角速度平方
    float Power_In[2];    // 预测单个电机的功率
} Power_Target_TypeDef;

typedef struct {
    float Torque2_Sum;    // 力矩电流平方和
    float Omiga2_Sum;     // 角速度平方和
    float Power_Sum;      // 预测总功率
    float Err_Sum;        // PID误差总和
} Power_Sum_TypeDef;

typedef struct {
    float K1;             // Torque参数 (RLS拟合得到)
    float K2;             // Omega参数 (RLS拟合得到)
    float K3;             // 常数项

    float Err_Lower;      // 误差下限
    float Err_Upper;      // 误差上限

    float Power_Allin;    // 计算出来的该组(舵向/行进)总预测功率
    float Power_Max;      // 该组被分配的最大功率限制

    float Err[2];         // 传入的各电机当前PID闭环误差
    float K;              // 误差比例系数
    float Menbership[2];  // 隶属度分配因子
    float Power_Limit[2]; // 最终分配给各电机的极限功率

    // 求解限制方程用的二次方程系数: A*x^2 + B*x + C = 0
    float A;
    float B;
    float C;
    float Delta;
    float Sqrt;

    Power_Target_TypeDef Target;
    Power_Sum_TypeDef Sum;
} PowerCtrl_Info_TypeDef;

typedef struct {
    float max_chassis_power;   // 裁判系统下发的底盘总功率限制
    float actual_power;        // 裁判系统下发的底盘当前瞬时消耗功率(建议做低通滤波)
    float output_steer[2];     // 经过功率限制后的舵向输出 (解算为力矩电流前)
    float output_drive[2];     // 经过功率限制后的行进输出 (解算为力矩电流前)
} PowerCtrl_IO_TypeDef;
typedef struct
{
	uint8_t Initialized;       //��ʼ����־ 0:δ��ʼ�� 1����ʼ��
    float Input;          //��ǰ����
    float Output;         //���
    float Alpha;          //�˲�ϵ��
}LowPassFilter1p_Info_TypeDef;
extern PowerCtrl_Info_TypeDef PowerCtrl_Info[2];
extern RLS_Info_TypeDef RLS_Power_Info;
// 外部调用的接口函数
void PowerCtrl_Init(void);
void RLS_Process(PowerCtrl_IO_TypeDef *io, float pid_steer_err[2], float pid_drive_err[2], float fb_steer_vel[2], float fb_steer_curr[2], float fb_drive_vel[2], float fb_drive_curr[2], float pid_steer_out[2], float pid_drive_out[2]);

#endif // CHASSIS_POWER_CTRL_H
