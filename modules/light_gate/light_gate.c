/**
 * @file light_gate.c
 * @author yjf 
 * @brief 
 * @version 0.1
 * @date 2025-10-03
 * 
 * @copyright Copyright (c) 2025
 * 
 */
#include "light_gate.h"
LightGateInstance *LightGateInit(Light_Gate_Init_s *light_gate)
{
    LightGateInstance *instance = (LightGateInstance*)malloc(sizeof(LightGateInstance));
    memset(instance, 0, sizeof(LightGateInstance));

    instance->gate_change_state = GATE_NONE;
    instance->gpio_port = light_gate->gpio_port;
    instance->gpio_pin = light_gate->gpio_pin;
    instance->gate_nowflog = HAL_GPIO_ReadPin(light_gate->gpio_port,light_gate->gpio_pin);

    return instance;
}
uint8_t LightGateTask(LightGateInstance *light_gate)
{
    light_gate->gate_lastflog = light_gate->gate_nowflog;
    osDelay(1);
    light_gate->gate_nowflog = HAL_GPIO_ReadPin(light_gate->gpio_port,light_gate->gpio_pin);

    if(light_gate->gate_lastflog == GPIO_PIN_RESET && light_gate->gate_nowflog == GPIO_PIN_SET)
    {
        light_gate->gate_change_state = GATE_BLOCK_TO_UNBLOCK;
    }
    else if(light_gate->gate_lastflog == GPIO_PIN_SET && light_gate->gate_nowflog == GPIO_PIN_RESET)
    {
        light_gate->gate_change_state = GATE_UNBLOCK_TO_BLOCK;
    }
    else
    {
        light_gate->gate_change_state = GATE_NONE;
    }
    return light_gate->gate_change_state;
}
