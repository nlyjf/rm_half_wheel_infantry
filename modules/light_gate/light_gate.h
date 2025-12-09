/**
 * @file light_gate.h
 * @author yjf
 * @brief 
 * @version 0.1
 * @date 2025-10-03
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#ifndef LIGHT_GATE_H
#define LIGHT_GATE_H

#include "stm32f4xx_hal.h"
#include "general_def.h"
#include "stdint.h"
#include "main.h"
#include "stdlib.h"
#include "string.h"
#include "cmsis_os.h"

typedef enum { 
    GATE_NONE = 0,         //光电门无电平变化
    GATE_BLOCK_TO_UNBLOCK, //光电门从遮挡到未遮挡
    GATE_UNBLOCK_TO_BLOCK, //光电门从未遮挡到遮挡
} Gate_Change_State_e;

typedef struct { 
    GPIO_TypeDef* gpio_port;
    uint16_t gpio_pin;
} LightGate_Init_Config_s;

typedef struct { 
    GPIO_TypeDef* gpio_port;
    uint16_t gpio_pin;
    uint8_t gate_nowflog;
    uint8_t gate_lastflog;
    Gate_Change_State_e gate_change_state;
} LightGateInstance;

/**
 * @brief 光电门初始化
 * 
 * @param light_gate 光电门配置结构体指针
 * @return LightGateInstance* 返回初始化后的光电门实例指针
 */
LightGateInstance *LightGateInit(LightGate_Init_Config_s *light_gate);

/**
 * @brief 光电门任务处理函数
 * 
 * @param light_gate 光电门实例指针
 * @return uint8_t 返回光电门状态变化
 */
uint8_t LightGateTask(LightGateInstance *light_gate);

#endif // !LIGHT_GATE_H

