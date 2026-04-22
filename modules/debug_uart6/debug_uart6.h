#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Init USART6 debug (VOFA+ JustFloat) module.
 * @param float_count  Number of floats per frame.
 * @param period_ms    Default period used by DebugUart6_DelayMs().
 * @param enable_rx    If non-zero, registers USART6 RX callback (plumbing only).
 */
void DebugUart6_Init(uint8_t float_count, uint16_t period_ms, uint8_t enable_rx);

/**
 * @brief Update the float payload to be sent.
 *        Copies @p n floats from @p vals into internal buffer.
 */
void DebugUart6_SetFloats(const float *vals, uint8_t n);

/**
 * @brief Try to send one JustFloat frame (non-blocking).
 */
void DebugUart6_SendOnce(void);

/**
 * @brief Get configured float count.
 */
uint8_t DebugUart6_GetFloatCount(void);

/**
 * @brief Get configured period (ms).
 */
uint16_t DebugUart6_GetPeriodMs(void);

#ifdef __cplusplus
}
#endif
