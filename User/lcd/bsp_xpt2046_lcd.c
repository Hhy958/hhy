/**
  ******************************************************************************
  * @file    bsp_xpt2046_lcd.c
  * @brief   野火指南者 3.2 寸 LCD 电阻触摸 XPT2046 驱动（软件 SPI）
  ******************************************************************************
  */

#include "bsp_xpt2046_lcd.h"

#define XPT2046_SAMP_CNT      4U

static void XPT2046_DelayUS(__IO uint32_t ulCount);
static void XPT2046_WriteCMD(uint8_t ucCmd);
static uint16_t XPT2046_ReadCMD(void);

void XPT2046_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(XPT2046_SPI_GPIO_CLK | XPT2046_PENIRQ_GPIO_CLK, ENABLE);

    gpio.GPIO_Speed = GPIO_Speed_10MHz;

    gpio.GPIO_Pin  = XPT2046_SPI_CLK_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(XPT2046_SPI_CLK_PORT, &gpio);

    gpio.GPIO_Pin  = XPT2046_SPI_MOSI_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(XPT2046_SPI_MOSI_PORT, &gpio);

    gpio.GPIO_Pin  = XPT2046_SPI_MISO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(XPT2046_SPI_MISO_PORT, &gpio);

    gpio.GPIO_Pin  = XPT2046_SPI_CS_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(XPT2046_SPI_CS_PORT, &gpio);

    XPT2046_CS_DISABLE();

    /* PENIRQ 上拉输入，触摸按下时被拉低 */
    gpio.GPIO_Pin  = XPT2046_PENIRQ_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(XPT2046_PENIRQ_GPIO_PORT, &gpio);
}

static void XPT2046_DelayUS(__IO uint32_t ulCount)
{
    uint32_t i;

    for (i = 0U; i < ulCount; i++)
    {
        uint8_t uc = 12U;       /* 72MHz 下约 1us */

        while (uc-- != 0U)
        {
        }
    }
}

static void XPT2046_WriteCMD(uint8_t ucCmd)
{
    uint8_t i;

    XPT2046_MOSI_0();
    XPT2046_CLK_LOW();

    for (i = 0U; i < 8U; i++)
    {
        if (((ucCmd >> (7U - i)) & 0x01U) != 0U)
        {
            XPT2046_MOSI_1();
        }
        else
        {
            XPT2046_MOSI_0();
        }

        XPT2046_DelayUS(5U);
        XPT2046_CLK_HIGH();
        XPT2046_DelayUS(5U);
        XPT2046_CLK_LOW();
    }
}

static uint16_t XPT2046_ReadCMD(void)
{
    uint8_t  i;
    uint16_t usBuf = 0U;
    uint16_t usTemp;

    XPT2046_MOSI_0();
    XPT2046_CLK_HIGH();

    for (i = 0U; i < 12U; i++)
    {
        XPT2046_CLK_LOW();
        usTemp = XPT2046_MISO();
        usBuf |= (uint16_t)(usTemp << (11U - i));
        XPT2046_CLK_HIGH();
    }

    return usBuf;
}

/* 读一个通道的 12 位 ADC 并做 4 次中值滤波；未触摸时返回 0 */
uint16_t XPT2046_ReadAdc_Fliter(uint8_t channel)
{
    uint8_t  i;
    uint8_t  j;
    uint8_t  min_idx;
    uint16_t temp;
    uint16_t tempXY[XPT2046_SAMP_CNT];
    static uint16_t adc_x = 0U;
    static uint16_t adc_y = 0U;

    if (XPT2046_PENIRQ_Read() == XPT2046_PENIRQ_ActiveLevel)
    {
        for (i = 0U; i < XPT2046_SAMP_CNT; i++)
        {
            XPT2046_WriteCMD(channel);
            tempXY[i] = XPT2046_ReadCMD();
        }

        /* 简单选择排序 */
        for (i = 0U; i < (XPT2046_SAMP_CNT - 1U); i++)
        {
            min_idx = i;
            for (j = (uint8_t)(i + 1U); j < XPT2046_SAMP_CNT; j++)
            {
                if (tempXY[min_idx] > tempXY[j])
                {
                    min_idx = j;
                }
            }
            temp = tempXY[i];
            tempXY[i] = tempXY[min_idx];
            tempXY[min_idx] = temp;
        }

        /* 中间两个值差太大说明抖动，沿用上次结果 */
        if ((tempXY[2] - tempXY[1]) > 5U)
        {
            if (channel == macXPT2046_CHANNEL_Y)
            {
                return adc_x;
            }
            else
            {
                return adc_y;
            }
        }

        if (channel == macXPT2046_CHANNEL_Y)
        {
            adc_x = (uint16_t)((tempXY[2] + tempXY[1]) / 2U);
            return adc_x;
        }
        else
        {
            adc_y = (uint16_t)((tempXY[2] + tempXY[1]) / 2U);
            return adc_y;
        }
    }

    return 0U;
}
