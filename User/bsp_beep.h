/**
  ******************************************************************************
  * @file    bsp_beep.h
  * @brief   蜂鸣器驱动头文件（野火 指南者 STM32F103VET6）
  *          蜂鸣器接 PA8，经三极管驱动，高电平鸣响
  ******************************************************************************
  */

#ifndef __BSP_BEEP_H
#define __BSP_BEEP_H

#include "stm32f10x.h"

/* 蜂鸣器端口与引脚定义（按原理图：BEEP -> PA8） */
#define BEEP_GPIO_PORT      GPIOA
#define BEEP_GPIO_PIN       GPIO_Pin_8
#define BEEP_GPIO_CLK       RCC_APB2Periph_GPIOA

/* 高电平鸣响：PA8 输出高 -> 三极管导通 -> 蜂鸣器响 */
#define BEEP_ON()           GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

void BEEP_Init(void);

#endif /* __BSP_BEEP_H */
