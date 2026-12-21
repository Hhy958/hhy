/**
  ******************************************************************************
  * @file    GUI_X_Touch_Analog.c
  * @brief   STemWin 模拟触摸接口：对接 XPT2046 驱动程序
  ******************************************************************************
  */

#include "GUI.h"
#include "bsp_xpt2046_lcd.h"

void GUI_TOUCH_X_ActivateX(void)
{
}

void GUI_TOUCH_X_ActivateY(void)
{
}

int GUI_TOUCH_X_MeasureX(void)
{
    return (int)XPT2046_ReadAdc_Fliter(macXPT2046_CHANNEL_Y);
}

int GUI_TOUCH_X_MeasureY(void)
{
    return (int)XPT2046_ReadAdc_Fliter(macXPT2046_CHANNEL_X);
}
