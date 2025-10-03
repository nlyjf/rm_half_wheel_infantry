#include "light_gate.h"


LightGateInstance *LightGateInit(uint16_t GPIO_Pin)//因为3pin可配置io口只在gpioc上（c板中），所以不用传入gpio组
{
    
    LightGateInstance *instance = (LightGateInstance*)malloc(sizeof(LightGateInstance));
    instance->gpio_instance = GPIO_Pin;
    instance->Init_state = HAL_GPIO_ReadPin(GPIOC,instance->gpio_instance);
    instance-> now_state = HAL_GPIO_ReadPin(GPIOC,instance->gpio_instance);
    return instance;
}

bool LightGateUpdate(LightGateInstance *instance)
{
    instance->now_state = HAL_GPIO_ReadPin(GPIOC,instance->gpio_instance);
    if(instance->now_state == instance->Init_state)
    {
        return false;
    }
    else
    {
        return true;
    }
}