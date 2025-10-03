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

#include "stm32f4xx_hal_def.h"
#include "general_def.h"
#include "stdint.h"

#define BLOCK_TO_UNBLOCK 0
#define UNBLOCK_TO_BLOCK 1

typedef struct { 
    uint8_t gpio_port;
    uint8_t gpio_pin;
    uint8_t gate_nowflog;
    uint8_t gate_lastflog;
    Gate_Change_State_e gate_change_state;
} LightGateInstance;

typedef enum { 
    GATE_NONE = 0,
    GATE_BLOCK_TO_UNBLOCK,
    GATE_UNBLOCK_TO_BLOCK,
} Gate_Change_State_e;

#endif // !LIGHT_GATE_H