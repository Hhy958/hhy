/**
  ******************************************************************************
  * @file    bsp_xpt2046_lcd.h
  * @brief   野火指南者 3.2 寸 LCD 电阻触摸驱动（XPT2046，软件 SPI）
  *          引脚按野火官方例程：CS=PD13、CLK=PE0、MOSI=PE2、MISO=PE3、PENIRQ=PE4
  ******************************************************************************
  */

#ifndef __BSP_XPT2046_LCD_H
#define __BSP_XPT2046_LCD_H

#include "stm32f10x.h"

/* 触摸笔中断引脚 PENIRQ：PE4，按下为低电平 */
#define XPT2046_PENIRQ_GPIO_CLK      RCC_APB2Periph_GPIOE
#define XPT2046_PENIRQ_GPIO_PORT     GPIOE
#define XPT2046_PENIRQ_GPIO_PIN      GPIO_Pin_4
#define XPT2046_PENIRQ_ActiveLevel   0
#define XPT2046_PENIRQ_Read()        GPIO_ReadInputDataBit(XPT2046_PENIRQ_GPIO_PORT, XPT2046_PENIRQ_GPIO_PIN)

/* 软件模拟 SPI 引脚 */
#define XPT2046_SPI_GPIO_CLK         (RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE)

#define XPT2046_SPI_CS_PIN           GPIO_Pin_13
#define XPT2046_SPI_CS_PORT          GPIOD

#define XPT2046_SPI_CLK_PIN          GPIO_Pin_0
#define XPT2046_SPI_CLK_PORT         GPIOE

#define XPT2046_SPI_MOSI_PIN         GPIO_Pin_2
#define XPT2046_SPI_MOSI_PORT        GPIOE

#define XPT2046_SPI_MISO_PIN         GPIO_Pin_3
#define XPT2046_SPI_MISO_PORT        GPIOE

/* 低电平片选（与原厂驱动保持一致：初始化后片选保持低电平） */
#define XPT2046_CS_ENABLE()          GPIO_SetBits(XPT2046_SPI_CS_PORT, XPT2046_SPI_CS_PIN)
#define XPT2046_CS_DISABLE()         GPIO_ResetBits(XPT2046_SPI_CS_PORT, XPT2046_SPI_CS_PIN)

#define XPT2046_CLK_HIGH()           GPIO_SetBits(XPT2046_SPI_CLK_PORT, XPT2046_SPI_CLK_PIN)
#define XPT2046_CLK_LOW()            GPIO_ResetBits(XPT2046_SPI_CLK_PORT, XPT2046_SPI_CLK_PIN)

#define XPT2046_MOSI_1()             GPIO_SetBits(XPT2046_SPI_MOSI_PORT, XPT2046_SPI_MOSI_PIN)
#define XPT2046_MOSI_0()             GPIO_ResetBits(XPT2046_SPI_MOSI_PORT, XPT2046_SPI_MOSI_PIN)

#define XPT2046_MISO()               GPIO_ReadInputDataBit(XPT2046_SPI_MISO_PORT, XPT2046_SPI_MISO_PIN)

/* XPT2046 通道命令：读 X/Y 时官方例程做了交叉，保持与原厂一致 */
#define macXPT2046_CHANNEL_X         0x90U
#define macXPT2046_CHANNEL_Y         0xD0U

void XPT2046_Init(void);
uint16_t XPT2046_ReadAdc_Fliter(uint8_t channel);

#endif /* __BSP_XPT2046_LCD_H */
