#include "Chassis_Power_Ctrl.h"
#include <math.h>

#define VAL_LIMIT(x, min, max) \
    do { \
        if ((x) > (max)) (x) = (max); \
        else if ((x) < (min)) (x) = (min); \
    } while (0)

#define Q_sqrt(x) sqrtf(x)
#define POWERCTRL_EPSILON 1e-6f
#define POWERCTRL_STEER_TORQUE_PER_CMD (20.0f * 0.02f / 16384.0f)
#define POWERCTRL_DRIVE_TORQUE_PER_CMD (33.0f * 0.28f / 2048.0f)
#define POWERCTRL_STEER_CMD_LIMIT 16384.0f
#define POWERCTRL_DRIVE_CMD_LIMIT 2000.0f

static float PowerCtrl_SafeCurrentFromTorque(float torque, float torque_per_cmd, float cmd_limit, float fallback)
{
    if (fabsf(torque_per_cmd) < POWERCTRL_EPSILON)
    {
        return fallback;
    }

    float current_cmd = torque / torque_per_cmd;
    if (isnan(current_cmd) || isinf(current_cmd))
    {
        return fallback;
    }

    VAL_LIMIT(current_cmd, -cmd_limit, cmd_limit);
    return current_cmd;
}

static float PowerCtrl_SolveLimitedCurrent(PowerCtrl_Info_TypeDef *info, uint8_t index, float pid_out,
                                           float torque_per_cmd, float cmd_limit)
{
    if (info->Power_Max <= 0.0f)
    {
        return 0.0f;
    }
    if (fabsf(info->K1) < POWERCTRL_EPSILON)
    {
        return pid_out;
    }

    info->A = info->K1;
    info->B = info->Target.Omiga[index];
    info->C = info->Target.Omiga_2[index] * info->K2 + info->K3 - info->Power_Limit[index];
    info->Delta = info->B * info->B - 4.0f * info->A * info->C;

    if (isnan(info->Delta) || isinf(info->Delta) || info->Delta < 0.0f)
    {
        info->Delta = 0.0f;
    }

    info->Sqrt = Q_sqrt(info->Delta);
    float torque_positive = (-info->B + info->Sqrt) / (2.0f * info->A);
    float torque_negative = (-info->B - info->Sqrt) / (2.0f * info->A);
    float out_torque = (pid_out >= 0.0f) ? torque_positive : torque_negative;

    if (isnan(out_torque) || isinf(out_torque))
    {
        return pid_out;
    }

    return PowerCtrl_SafeCurrentFromTorque(out_torque, torque_per_cmd, cmd_limit, pid_out);
}

// 0 = 舵向电机的参数, 1 = 行进电机的参数
PowerCtrl_Info_TypeDef PowerCtrl_Info[2];
RLS_Info_TypeDef RLS_Power_Info;
LowPassFilter1p_Info_TypeDef LPF_ChassisPower;
float LowPassFilter1p_Update(LowPassFilter1p_Info_TypeDef *LPF,float Input)
{
  LPF->Input = Input;

  if(LPF->Initialized == 0)
  {
    LPF->Output = LPF->Input;
    LPF->Initialized = 1;
  }

    /*�˲���ϵ�� = Alhpa 0< Alhpa <1 ���˲�ϵ��ԽС���˲�����Խƽ�ȣ������ͺ��Ը���
                                   ���˲�ϵ��Խ���˲�����Խ�ӽ�ʵ��ֵ���ͺ���С�������˲����߸��� */

    //�˲�ֵ = Alhpa * ��һ����� + ��1 - Alhpa)*�������
  LPF->Output = LPF->Alpha * LPF->Output +(1.f - LPF->Alpha) * LPF->Input;

  return LPF->Output;
}
void PowerCtrl_Init(void) {
    // 舵向电机常数
    PowerCtrl_Info[0].K3 = 2.743f;
    PowerCtrl_Info[0].Err_Lower = 0.01f;
    PowerCtrl_Info[0].Err_Upper = 50.0f;

    // 行进电机常数
    PowerCtrl_Info[1].K3 = 3.057f;
    PowerCtrl_Info[1].Err_Lower = 0.001f;
    PowerCtrl_Info[1].Err_Upper = 500.0f;
    // RLS 初始化 (如果需要在线拟合)
    RLS_Init(&RLS_Power_Info, 4, 1, 0.999f, 50.0f);

    // K1, K2 默认使用自整定得到的收敛值 (固定参数, 减少运算量)
    RLS_Power_Info.Data.W[0] = 455.7164f; // 舵向 K1
    RLS_Power_Info.Data.W[1] = -0.00184797309f;  // 舵向 K2
    RLS_Power_Info.Data.W[2] = 3.18796015f; // 行进 K1
    RLS_Power_Info.Data.W[3] = -0.00865716115f;  // 行进 K2
}

/**
 * 核心功率分配计算
 *
 * io:            包含裁判系统最大功率和实际功率等数据的结构体指针。计算完毕后，结果写回 io->output_steer 和 io->output_drive。
 * pid_steer_err: 舵向PID闭环误差(2个轮子)
 * pid_drive_err: 行进PID闭环误差(2个轮子)
 * fb_steer_vel:  舵向电机反馈速度 (RPM或其它单位，自行换算)
 * fb_steer_curr: 舵向电机反馈电流
 * fb_drive_vel:  行进电机反馈速度
 * fb_drive_curr: 行进电机反馈电流
 * pid_steer_out: 原PID计算的舵向输出
 * pid_drive_out: 原PID计算的行进输出
 */
void RLS_Process(PowerCtrl_IO_TypeDef *io,
                       float pid_steer_err[2], float pid_drive_err[2],
                       float fb_steer_vel[2], float fb_steer_curr[2],
                       float fb_drive_vel[2], float fb_drive_curr[2],
                       float pid_steer_out[2], float pid_drive_out[2])
{
    // 获取最新的收敛系数 K1, K2
    PowerCtrl_Info[0].K1 = RLS_Power_Info.Data.W[0];
    PowerCtrl_Info[0].K2 = RLS_Power_Info.Data.W[1];
    PowerCtrl_Info[1].K1 = RLS_Power_Info.Data.W[2];
    PowerCtrl_Info[1].K2 = RLS_Power_Info.Data.W[3];

    for (int i = 0; i < 2; i++)
    {
        io->output_steer[i] = pid_steer_out[i];
        io->output_drive[i] = pid_drive_out[i];
    }

    // ====== 1. 根据当前反馈预测功率 ======
    for (int i = 0; i < 2; i++) {
        // 舵向电机预测
        PowerCtrl_Info[0].Target.Omiga[i] = (fb_steer_vel[i]);
        PowerCtrl_Info[0].Target.Torque[i] = (fb_steer_curr[i] /16384.0f*20.0f*0.02f); // 电流转力矩的换算，具体数值根据电机参数调整
        PowerCtrl_Info[0].Target.Omiga_2[i] = powf(PowerCtrl_Info[0].Target.Omiga[i], 2.0f);
        PowerCtrl_Info[0].Target.Torque_2[i] = powf(PowerCtrl_Info[0].Target.Torque[i], 2.0f);
        PowerCtrl_Info[0].Target.Power_In[i] = (PowerCtrl_Info[0].K1 * PowerCtrl_Info[0].Target.Torque_2[i] +
                                                PowerCtrl_Info[0].K2 * PowerCtrl_Info[0].Target.Omiga_2[i] +
                                                PowerCtrl_Info[0].Target.Omiga[i] * PowerCtrl_Info[0].Target.Torque[i]);

        // 行进电机预测
        PowerCtrl_Info[1].Target.Omiga[i] = (fb_drive_vel[i]);
        PowerCtrl_Info[1].Target.Torque[i] = (fb_drive_curr[i]/2048.0f*33.0f*0.28f); // 电流转力矩的换算，具体数值根据电机参数调整
        PowerCtrl_Info[1].Target.Omiga_2[i] = powf(PowerCtrl_Info[1].Target.Omiga[i], 2.0f);
        PowerCtrl_Info[1].Target.Torque_2[i] = powf(PowerCtrl_Info[1].Target.Torque[i], 2.0f);
        PowerCtrl_Info[1].Target.Power_In[i] = (PowerCtrl_Info[1].K1 * PowerCtrl_Info[1].Target.Torque_2[i] +
                                                PowerCtrl_Info[1].K2 * PowerCtrl_Info[1].Target.Omiga_2[i] +
                                                PowerCtrl_Info[1].Target.Omiga[i] * PowerCtrl_Info[1].Target.Torque[i]);
    }

    // 汇总特征值
    PowerCtrl_Info[0].Sum.Torque2_Sum = 0;
    PowerCtrl_Info[0].Sum.Omiga2_Sum = 0;
    PowerCtrl_Info[0].Sum.Power_Sum = PowerCtrl_Info[0].K3;
    PowerCtrl_Info[1].Sum.Torque2_Sum = 0;
    PowerCtrl_Info[1].Sum.Omiga2_Sum = 0;
    PowerCtrl_Info[1].Sum.Power_Sum = PowerCtrl_Info[1].K3;

    for(int i = 0; i < 2; i++){
        PowerCtrl_Info[0].Sum.Torque2_Sum += PowerCtrl_Info[0].Target.Torque_2[i];
        PowerCtrl_Info[0].Sum.Omiga2_Sum  += PowerCtrl_Info[0].Target.Omiga_2[i];
        PowerCtrl_Info[0].Sum.Power_Sum   += PowerCtrl_Info[0].Target.Power_In[i];

        PowerCtrl_Info[1].Sum.Torque2_Sum += PowerCtrl_Info[1].Target.Torque_2[i];
        PowerCtrl_Info[1].Sum.Omiga2_Sum  += PowerCtrl_Info[1].Target.Omiga_2[i];
        PowerCtrl_Info[1].Sum.Power_Sum   += PowerCtrl_Info[1].Target.Power_In[i];
    }

    // 设置最大可用功率上限：舵向分走80%，剩下给行进
    PowerCtrl_Info[0].Power_Allin = PowerCtrl_Info[0].Sum.Power_Sum;
    PowerCtrl_Info[0].Power_Max = 0.8f * io->max_chassis_power;
    VAL_LIMIT(PowerCtrl_Info[0].Power_Allin, -PowerCtrl_Info[0].Power_Max, PowerCtrl_Info[0].Power_Max);

    PowerCtrl_Info[1].Power_Allin = PowerCtrl_Info[1].Sum.Power_Sum;
    PowerCtrl_Info[1].Power_Max = io->max_chassis_power - fabsf(PowerCtrl_Info[0].Power_Allin);
    VAL_LIMIT(PowerCtrl_Info[1].Power_Allin, -PowerCtrl_Info[1].Power_Max, PowerCtrl_Info[1].Power_Max);

    // ====== 2. 计算误差总和和隶属度 ======
    PowerCtrl_Info[0].Sum.Err_Sum = 0;
    PowerCtrl_Info[1].Sum.Err_Sum = 0;
    for (int i = 0; i < 2; i++) {
        PowerCtrl_Info[0].Err[i] = pid_steer_err[i];
        PowerCtrl_Info[1].Err[i] = pid_drive_err[i];
        PowerCtrl_Info[0].Sum.Err_Sum += fabsf(PowerCtrl_Info[0].Err[i]);
        PowerCtrl_Info[1].Sum.Err_Sum += fabsf(PowerCtrl_Info[1].Err[i]);
    }

    // 舵向 K 计算
    if (PowerCtrl_Info[0].Sum.Err_Sum > PowerCtrl_Info[0].Err_Upper) PowerCtrl_Info[0].K = 1.0f;
    else if (PowerCtrl_Info[0].Sum.Err_Sum < PowerCtrl_Info[0].Err_Lower) PowerCtrl_Info[0].K = 0.0f;
    else PowerCtrl_Info[0].K = (PowerCtrl_Info[0].Sum.Err_Sum - PowerCtrl_Info[0].Err_Lower) / (PowerCtrl_Info[0].Err_Upper - PowerCtrl_Info[0].Err_Lower);

    // 行进 K 计算
    if (PowerCtrl_Info[1].Sum.Err_Sum > PowerCtrl_Info[1].Err_Upper) PowerCtrl_Info[1].K = 1.0f;
    else if (PowerCtrl_Info[1].Sum.Err_Sum < PowerCtrl_Info[1].Err_Lower) PowerCtrl_Info[1].K = 0.0f;
    else PowerCtrl_Info[1].K = (PowerCtrl_Info[1].Sum.Err_Sum - PowerCtrl_Info[1].Err_Lower) / (PowerCtrl_Info[1].Err_Upper - PowerCtrl_Info[1].Err_Lower);

    for (int i = 0; i < 2; i++) {
        // 计算每个电机的隶属度并乘上该组最大功率得到该电机的局部功率上限 Power_Limit
        PowerCtrl_Info[0].Menbership[i] = (PowerCtrl_Info[0].K * (fabsf(PowerCtrl_Info[0].Err[i]) / (PowerCtrl_Info[0].Sum.Err_Sum + 1e-6f)) +
                                           (1.0f - PowerCtrl_Info[0].K) * (fabsf(PowerCtrl_Info[0].Target.Power_In[i]) / (fabsf(PowerCtrl_Info[0].Sum.Power_Sum) + 1e-6f)));
        VAL_LIMIT(PowerCtrl_Info[0].Menbership[i], 0, 1);
        PowerCtrl_Info[0].Power_Limit[i] = PowerCtrl_Info[0].Menbership[i] * PowerCtrl_Info[0].Power_Max;

        PowerCtrl_Info[1].Menbership[i] = (PowerCtrl_Info[1].K * (fabsf(PowerCtrl_Info[1].Err[i]) / (PowerCtrl_Info[1].Sum.Err_Sum + 1e-6f)) +
                                           (1.0f - PowerCtrl_Info[1].K) * (fabsf(PowerCtrl_Info[1].Target.Power_In[i]) / (fabsf(PowerCtrl_Info[1].Sum.Power_Sum) + 1e-6f)));
        VAL_LIMIT(PowerCtrl_Info[1].Menbership[i], 0, 1);
        PowerCtrl_Info[1].Power_Limit[i] = PowerCtrl_Info[1].Menbership[i] * PowerCtrl_Info[1].Power_Max;
    }

    // ====== 3. 通过求根公式求解受限力矩电流 ======
    if (PowerCtrl_Info[0].Sum.Power_Sum >= PowerCtrl_Info[0].Power_Max) {
        for (int i = 0; i < 2; i++) {
            io->output_steer[i] = PowerCtrl_SolveLimitedCurrent(&PowerCtrl_Info[0], i, pid_steer_out[i],
                                                                POWERCTRL_STEER_TORQUE_PER_CMD,
                                                                POWERCTRL_STEER_CMD_LIMIT);
        }
    }

    if (PowerCtrl_Info[1].Sum.Power_Sum >= PowerCtrl_Info[1].Power_Max) {
        for (int i = 0; i < 2; i++) {
            io->output_drive[i] = PowerCtrl_SolveLimitedCurrent(&PowerCtrl_Info[1], i, pid_drive_out[i],
                                                                POWERCTRL_DRIVE_TORQUE_PER_CMD,
                                                                POWERCTRL_DRIVE_CMD_LIMIT);
        }
    }

    // RLS更新
    RLS_Power_Info.Data.U[0] = PowerCtrl_Info[0].Sum.Power_Sum + PowerCtrl_Info[1].Sum.Power_Sum;
    LowPassFilter1p_Update(&LPF_ChassisPower,io->actual_power);
    RLS_Power_Info.Data.X_mat[0] = PowerCtrl_Info[0].Sum.Torque2_Sum;
    RLS_Power_Info.Data.X_mat[1] = PowerCtrl_Info[0].Sum.Omiga2_Sum;
    RLS_Power_Info.Data.X_mat[2] = PowerCtrl_Info[1].Sum.Torque2_Sum;
    RLS_Power_Info.Data.X_mat[3] = PowerCtrl_Info[1].Sum.Omiga2_Sum;

    RLS_Power_Info.Data.Y_mat[0] = LPF_ChassisPower.Output;

    RLS_Update(&RLS_Power_Info);
}
