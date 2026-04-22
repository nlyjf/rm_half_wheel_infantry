#include "debug_uart6.h"

#include "stm32f4xx_hal.h"
#include "usart.h"
#include "bsp_usart.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

extern UART_HandleTypeDef huart6;

#define DEBUG_UART6_MAX_FLOATS 16U

static USARTInstance *s_usart_instance;
static uint8_t s_float_count;
static uint16_t s_period_ms;

static float s_float_buf[DEBUG_UART6_MAX_FLOATS];
static uint8_t s_tx_buf[DEBUG_UART6_MAX_FLOATS * sizeof(float) + 4U];

static void DebugUart6_RxCallback(void)
{
    /* RX plumbing only: keep lightweight. */
    (void)s_usart_instance;
}

void DebugUart6_Init(uint8_t float_count, uint16_t period_ms, uint8_t enable_rx)
{
    if (float_count == 0U)
        float_count = 1U;
    if (float_count > DEBUG_UART6_MAX_FLOATS)
        float_count = DEBUG_UART6_MAX_FLOATS;

    s_float_count = float_count;
    s_period_ms = period_ms;

    if (enable_rx)
    {
        USART_Init_Config_s conf = {
            .module_callback = DebugUart6_RxCallback,
            .recv_buff_size = 64,
            .usart_handle = &huart6,
        };
        s_usart_instance = USARTRegister(&conf);
    }
}

void DebugUart6_SetFloats(const float *vals, uint8_t n)
{
    if (vals == NULL)
        return;

    if (n > s_float_count)
        n = s_float_count;

    taskENTER_CRITICAL();
    memcpy(s_float_buf, vals, (size_t)n * sizeof(float));
    taskEXIT_CRITICAL();
}

void DebugUart6_SendOnce(void)
{
    static const uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};

    if (s_float_count == 0U)
        return;

    /* Follow existing proven logic (shoot.c): check huart6.gState directly. */
    if (huart6.gState != HAL_UART_STATE_READY)
        return;

    taskENTER_CRITICAL();
    memcpy(&s_tx_buf[0], s_float_buf, (size_t)s_float_count * sizeof(float));
    taskEXIT_CRITICAL();

    memcpy(&s_tx_buf[(size_t)s_float_count * sizeof(float)], tail, sizeof(tail));

    HAL_UART_Transmit_IT(&huart6, s_tx_buf, (uint16_t)((size_t)s_float_count * sizeof(float) + sizeof(tail)));
}

uint8_t DebugUart6_GetFloatCount(void)
{
    return s_float_count;
}

uint16_t DebugUart6_GetPeriodMs(void)
{
    return s_period_ms;
}
