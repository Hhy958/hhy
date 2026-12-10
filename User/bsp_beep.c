/**
  ******************************************************************************
  * @file    bsp_beep.c
  * @brief   蜂鸣器驱动（野火 指南者 STM32F103VET6，BEEP -> PA8，高电平鸣响）
  ******************************************************************************
  */

#include "bsp_beep.h"

/**
  * @brief  初始化蜂鸣器控制引脚 PA8 为推挽输出，默认关闭蜂鸣器
  */
void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 使能 PA8 所在端口时钟 */
    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    /* PA8 配置为 50MHz 推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    /* 上电默认不响 */
    BEEP_OFF();
}
