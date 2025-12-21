/**
 * @file zf_abs_encoder.h
 * @brief [逐飞绝对式编码器，SPI]
 * @author Univs_he
 * @date 2025-12-16
 */

#ifndef ZF_ABS_ENCODER_H
#define ZF_ABS_ENCODER_H

#include <stdint.h>
#include "main.h"
#include "bsp_spi.h"
#include "bsp_gpio.h"

#define ABS_ENCODER_SPI_CSN(x) HAL_GPIO_WritePin(CS1_ZF_ABS_ENCODER_GPIO_Port, CS1_ZF_ABS_ENCODER_Pin,(GPIO_PinState)x)

//角度传感器参数
#define ZF_ABS_ENCODER_ECD_MAX       4095
#define ZF_ENCODER_ECD_TO_DEGREE       (360.0/ZF_ABS_ENCODER_ECD_MAX)

//角度传感器参数
#define ABS_ENCODER_SPI_W       0x80
#define ABS_ENCODER_SPI_R       0x40

#define ZERO_L_REG              0x00
#define ZERO_H_REG              0x01
#define DIR_REG                 0X09

typedef struct
{
    float angle;           // 绝对式位置，0-360°
    uint16_t position;     // 绝对式位置，0-4095
    uint16_t last_position;

    float total_angle;     // 总角度,顺时针为正
    int32_t total_round;   // 总圈数,顺时针为正
} ZF_ABS_ENCODER_Data_t;

/* ENCODER实例结构体定义 */
typedef struct
{
    // SPI接口
    SPI_HandleTypeDef *spi_handle;
    ZF_ABS_ENCODER_Data_t measure;

} ENCODERInstance;

/**
 * @brief 初始化ENCODER,返回ENCODER实例指针
 * @note  一般一个开发板只有一个ENCODER
 * @return ENCODERInstance* 实例指针
 */
ENCODERInstance * zf_abs_encoder_Init(SPI_HandleTypeDef *encoder_SPI);

/**
 * @brief 读取ENCODER数据
 * @return 
 */
uint8_t zf_abs_encoder_Acquire(void);

#endif // ZF_ABS_ENCODER_H