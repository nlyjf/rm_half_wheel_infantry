#include "light_gate.h"


LightGateInstance *LightGateInit(uint16_t GPIO_Pin)//因为3pin可配置io口只在gpioe上（c板中），所以不用传入gpio组
{
    
    LightGateInstance *instance = (LightGateInstance*)malloc(sizeof(LightGateInstance));
    GPIO_Init_Config_s GPIO_config = {
        .GPIO_Pin = GPIO_Pin,
        .GPIOx = GPIOE,
        .exti_mode = GPIO_EXTI_MODE_NONE,
        .id = NULL,
        .pin_state = GPIO_PIN_SET,
        .gpio_model_callback = NULL
    };
    memset(instance, 0, sizeof(LightGateInstance));
    instance->gpio_instance = GPIORegister(&GPIO_config);
    instance->Init_state = GPIORead(instance->gpio_instance);
    instance->now_state = instance->Init_state;
    return instance;
}

uint8_t LightGateUpdate(LightGateInstance *instance)
{
    instance->now_state = GPIORead(instance->gpio_instance);
    if(instance->now_state ==1 && instance->Init_state==0)//遮挡到未遮挡
    {
        return 1;
    }
    else if(instance->now_state ==0 && instance->Init_state==1)
    {
        return 2;
    }
    return 0;
}
void LightGateReset(LightGateInstance *instance)
{
    if (instance == NULL || instance->gpio_instance == NULL) return;
    instance->Init_state = GPIORead(instance->gpio_instance);
    instance->now_state  = instance->Init_state;
}
