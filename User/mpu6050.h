/******************************************************************************
 * 文件名 : mpu6050.h
 * 模块   : MPU6050 六轴传感器软件 I2C 驱动（野火指南者 STM32F103VET6）
 *
 * 接线   :
 *   SCL -> PB6（软件 I2C 时钟，开漏输出）
 *   SDA -> PB7（软件 I2C 数据，开漏输出）
 *   VCC -> 3.3V 或 5V（按模块要求），GND -> GND
 *   AD0 悬空或接地时 I2C 地址为 0x68
 ******************************************************************************/
#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"

/* 软件 I2C 引脚定义：SCL=PB6，SDA=PB7 */
#define MPU6050_SCL_PORT        GPIOB
#define MPU6050_SCL_PIN         GPIO_Pin_6
#define MPU6050_SDA_PORT        GPIOB
#define MPU6050_SDA_PIN         GPIO_Pin_7

/* 7 位 I2C 地址（AD0=0） */
#define MPU6050_I2C_ADDR        0x68U

/* 返回值 */
#define MPU6050_OK              0U
#define MPU6050_ERR_NACK        1U
#define MPU6050_ERR_ID          2U

uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az);
uint8_t MPU6050_ReadId(void);

#endif /* __MPU6050_H */
