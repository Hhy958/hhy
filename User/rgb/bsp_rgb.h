/**
  ******************************************************************************
  * @file    bsp_rgb.h
  * @brief   RGB 七彩灯驱动（野火 指南者 STM32F103VET6）
  *          R -> PB5 (TIM3_CH2)
  *          G -> PB0 (TIM3_CH3)
  *          B -> PB1 (TIM3_CH4)
  *          共阳极接 3V3：引脚拉低点亮，PWM 占空比越高越亮（程序内已做反相）
  ******************************************************************************
  */

#ifndef __BSP_RGB_H
#define __BSP_RGB_H

#include "stm32f10x.h"

#define RGB_MAX     1000U       /* PWM 满量程（ARR + 1） */

void RGB_Init(void);
void RGB_SetColor(uint16_t r, uint16_t g, uint16_t b);
void HSV_SetColor(uint16_t hue);

#endif /* __BSP_RGB_H */
