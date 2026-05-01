#include "Chassis_Power_Ctrl.h"
#include <math.h>

#define VAL_LIMIT(x, min, max) \
    do { \
        if ((x) > (max)) (x) = (max); \
        else if ((x) < (min)) (x) = (min); \
    } while (0)

#define Q_sqrt(x) sqrtf(x)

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

#if 0
    // 设置最大可用功率上限：舵向分走80%，剩下给行进
    PowerCtrl_Info[0].Power_Allin = PowerCtrl_Info[0].Sum.Power_S
    um;
    PowerCtrl_Info[0].Power_Max = 0.8f * io->max_chassis_p,<，‘；ower;
    VAL_LIMIT(PowerCtrl_Info[0].Power_Allin, -PowerCtrl_Info[0].Power_Max, PowerCtrl_Info[0].Power_Max);

    PowerCtrl_Info[1].Power_Allin = PowerCtrl_Info[1].Sum.Power_Sum;
    PowerCtrl_Info[1].Power_Max = io->max_chassis_power - fabs(PowerCtrl_Info[0].Power_Allin);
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
        PowerCtrl_Info[0].Menbership[i] = (PowerCtrl_Info[0].K * (fabs(PowerCtrl_Info[0].Err[i]) / (PowerCtrl_Info[0].Sum.Err_Sum + 1e-6f)) +
                                           (1 - PowerCtrl_Info[0].K) * (fabs(PowerCtrl_Info[0].Target.Power_In[i]) / (PowerCtrl_Info[0].Sum.Power_Sum + 1e-6f)));
        VAL_LIMIT(PowerCtrl_Info[0].Menbership[i], 0, 1);
        PowerCtrl_Info[0].Power_Limit[i] = PowerCtrl_Info[0].Menbership[i] * PowerCtrl_Info[0].Power_Max;

        PowerCtrl_Info[1].Menbership[i] = (PowerCtrl_Info[1].K * (fabs(PowerCtrl_Info[1].Err[i]) / (PowerCtrl_Info[1].Sum.Err_Sum + 1e-6f)) +
                                           (1 - PowerCtrl_Info[1].K) * (fabs(PowerCtrl_Info[1].Target.Power_In[i]) / (PowerCtrl_Info[1].Sum.Power_Sum + 1e-6f)));
        VAL_LIMIT(PowerCtrl_Info[1].Menbership[i], 0, 1);
        PowerCtrl_Info[1].Power_Limit[i] = PowerCtrl_Info[1].Menbership[i] * PowerCtrl_Info[1].Power_Max;
    }

    // ====== 3. 通过求根公式求解受限力矩电流 ======

    // 舵向电机计算
    if (PowerCtrl_Info[0].Sum.Power_Sum >= PowerCtrl_Info[0].Power_Max) {
        for (int i = 0; i < 2; i++) {
            PowerCtrl_Info[0].A = PowerCtrl_Info[0].K1;
            PowerCtrl_Info[0].B = PowerCtrl_Info[0].Target.Omiga[i];
            PowerCtrl_Info[0].C = PowerCtrl_Info[0].Target.Omiga_2[i] * PowerCtrl_Info[0].K2 + PowerCtrl_Info[0].K3 - PowerCtrl_Info[0].Power_Limit[i];
            PowerCtrl_Info[0].Delta = powf(PowerCtrl_Info[0].B, 2.f) - 4 * PowerCtrl_Info[0].A * PowerCtrl_Info[0].C;

            if (isnan(PowerCtrl_Info[0].Delta) || isinf(PowerCtrl_Info[0].Delta) || PowerCtrl_Info[0].Delta < 0)
                PowerCtrl_Info[0].Delta = 0;

            float out_torque = 0;
            if (PowerCtrl_Info[0].Delta >= 0) {
                PowerCtrl_Info[0].Sqrt = Q_sqrt(PowerCtrl_Info[0].Delta);
                out_torque = (-PowerCtrl_Info[0].B + PowerCtrl_Info[0].Sqrt) / (2 * PowerCtrl_Info[0].A); // 简化逻辑, 取正根(或者根据PID期望正负选取根)
            } else {
                out_torque = (-PowerCtrl_Info[0].B) / (2 * PowerCtrl_Info[0].A);
            }
            io->output_steer[i] = out_torque / 4.577e-5f;
        }
    } else {
        // 没有超过功率上限，直接使用原PID输出
        for (int i = 0; i < 2; i++) {
            io->output_steer[i] = pid_steer_out[i];
        }
    }

    // 行进电机计算
    if (PowerCtrl_Info[1].Sum.Power_Sum >= PowerCtrl_Info[1].Power_Max) {
        for (int i = 0; i < 2; i++) {
            PowerCtrl_Info[1].A = PowerCtrl_Info[1].K1;
            PowerCtrl_Info[1].B = PowerCtrl_Info[1].Target.Omiga[i];
            PowerCtrl_Info[1].C = PowerCtrl_Info[1].Target.Omiga_2[i] * PowerCtrl_Info[1].K2 + PowerCtrl_Info[1].K3 - PowerCtrl_Info[1].Power_Limit[i];
            PowerCtrl_Info[1].Delta = powf(PowerCtrl_Info[1].B, 2.f) - 4 * PowerCtrl_Info[1].A * PowerCtrl_Info[1].C;

            if (isnan(PowerCtrl_Info[1].Delta) || isinf(PowerCtrl_Info[1].Delta) || PowerCtrl_Info[1].Delta < 0)
                PowerCtrl_Info[1].Delta = 0;

            float out_torque = 0;
            if (PowerCtrl_Info[1].Delta >= 0) {
                PowerCtrl_Info[1].Sqrt = Q_sqrt(PowerCtrl_Info[1].Delta);
                if (pid_drive_out[i] >= 0) {
                    out_torque = (-PowerCtrl_Info[1].B + PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
                } else {
                    out_torque = (-PowerCtrl_Info[1].B - PowerCtrl_Info[1].Sqrt) / (2 * PowerCtrl_Info[1].A);
                }
            } else {
                out_torque = (-PowerCtrl_Info[1].B) / (2 * PowerCtrl_Info[1].A);
            }
            io->output_drive[i] = out_torque / 4.577e-5f;
        }
    } else {
        // 没有超过功率上限，直接使用原PID输出
        for (int i = 0; i < 2; i++) {
            io->output_drive[i] = pid_drive_out[i];
        }
    }
#endif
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
