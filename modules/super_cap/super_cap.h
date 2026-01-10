/*
 * @Descripttion:
 * @version:
 * @Author: Chenfu
 * @Date: 2022-12-02 21:32:47
 * @LastEditTime: 2022-12-05 15:25:46
 */
#ifndef SUPER_CAP_H
#define SUPER_CAP_H

#include "bsp_can.h"

#pragma pack(1)
typedef struct
{
    uint8_t enableDCDC: 1;                  // 允许启动DCDC
    uint8_t systemRestart: 1;               // 系统重启
    uint8_t resv0: 3;
    uint8_t clearError: 1;                  // 手动清除可清除的错误
    uint8_t enableActiveChargingLimit: 1;   // 是否启用主动充电限制
    uint8_t useNewFeedbackMessage: 1;       // 是否使用新的反馈消息格式

    uint16_t refereePowerLimit;             // 裁判限制功率，单位W
    uint16_t refereeEnergyBuffer;           // 裁判能量缓冲，单位J
    uint8_t activeChargingLimitRatio;       // 主动充电限制比例（能量），0-255
    int16_t resv2;
} TxData;
#pragma pack()

typedef struct
{ 
    float refereePower;
    float chassisPower;
    float refereeEnergyBuffer;
    float capEnergy;

} Super_Cap_Measure_s;
#pragma pack(1)
typedef struct
{
    uint8_t statusCode;             // 状态信息
    uint16_t chassisPower;          // 底盘功率，功率*64+16384 (-256W~+768W, 精度0.015625)
    uint16_t refereePower;          // 裁判系统功率，功率*64+16384 (-256W~+768W, 精度0.015625)
    uint16_t chassisPowerLimit;     // 底盘最大可用功率（包括裁判系统）
    uint8_t capEnergy;              // 电容现有能量，0-255
} RxData;
#pragma pack()

/* 超级电容实例 */
typedef struct
{
    CANInstance *can_ins; // CAN实例
    Super_Cap_Measure_s measure; // 超级电容测量数据
    TxData cap_msg_tx; // 超级电容发送命令
    RxData cap_msg_rx; // 超级电容接受命令
} SuperCapInstance;

/* 超级电容初始化配置 */
typedef struct
{
    CAN_Init_Config_s can_config;
} SuperCap_Init_Config_s;

/**
 * @brief 初始化超级电容
 * 
 * @param supercap_config 超级电容初始化配置
 * @return SuperCapInstance* 超级电容实例指针
 */
SuperCapInstance *SuperCapInit(SuperCap_Init_Config_s *supercap_config);

/**
 * @brief 发送超级电容控制信息
 * 
 * @param instance 超级电容实例
 * @param data 超级电容控制信息
 */
void SuperCapSend(SuperCapInstance *instance);

#endif // !SUPER_CAP_Hd
