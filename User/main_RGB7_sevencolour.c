/**
  ******************************************************************************
  * @file    main_RGB7_sevencolour.c
  * @brief   野火 指南者 STM32F103VET6 —— 七彩灯（七色循环渐变）
  *
  *          R -> PB5 (TIM3_CH2)
  *          G -> PB0 (TIM3_CH3)
  *          B -> PB1 (TIM3_CH4)
  *          RGBLED 共阳极，引脚拉低才亮，程序内做反相
  *
  *          本文件是独立的"纯七彩灯版本"，静音、只变色。
  *          与 main.c 二选一：Keil 工程里只让其中一个参与编译即可。
  ******************************************************************************
  */

#include "stm32f10x.h"

#define RGB_PWM_MAX     255U        /* 占空比 0~255 */
#define PWM_ARR         (RGB_PWM_MAX)
#define PWM_PSC         (72U - 1U)  /* 72MHz/72/256 ≈ 3.9kHz */
#define COLOR_DELAY_MS  400U        /* 每种颜色显示时长 */

/**
  * @brief  毫秒级延时（SysTick，时钟源 HCLK/8 = 9MHz）
  */
static void Delay_ms(uint32_t n)
{
    uint32_t i;

    SysTick->LOAD = 9000U - 1U;                 /* 9MHz 下 9000 次 = 1ms */
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;    /* CLKSOURCE=0：HCLK/8 */

    for (i = 0; i < n; i++)
    {
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }

    SysTick->CTRL = 0U;
    SysTick->VAL  = 0U;
}

/* 七彩表：红 橙 黄 绿 青 蓝 紫 */
typedef struct
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
} RGB_Color_t;

static const RGB_Color_t s_rainbow[7] =
{
    { 255,   0,   0 },      /* 0 红 */
    { 255, 128,   0 },      /* 1 橙 */
    { 255, 255,   0 },      /* 2 黄 */
    {   0, 255,   0 },      /* 3 绿 */
    {   0, 255, 255 },      /* 4 青 */
    {   0,   0, 255 },      /* 5 蓝 */
    { 128,   0, 255 }       /* 6 紫 */
};

/**
  * @brief  RGB 三路 PWM 初始化（TIM3 CH2/CH3/CH4 -> PB5/PB0/PB1）
  */
static void RGB_Init(void)
{
    GPIO_InitTypeDef        GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef       TIM_OCInitStructure;

    /* 时钟：GPIOB + 复用功能 + TIM3 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* PB5 / PB0 / PB1 配置为复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_5 | GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 时基：72MHz / 72 = 1MHz，计数 256 次 = 256us，即约 3.9kHz */
    TIM_TimeBaseStructure.TIM_Period        = PWM_ARR;
    TIM_TimeBaseStructure.TIM_Prescaler     = PWM_PSC;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    /* 三个通道统一 PWM1 模式 */
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_Pulse       = 0;

    TIM_OC2Init(TIM3, &TIM_OCInitStructure);    /* CH2 -> PB5 -> R */
    TIM_OC3Init(TIM3, &TIM_OCInitStructure);    /* CH3 -> PB0 -> G */
    TIM_OC4Init(TIM3, &TIM_OCInitStructure);    /* CH4 -> PB1 -> B */

    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);

    TIM_Cmd(TIM3, ENABLE);
}

/**
  * @brief  设置 RGB 颜色
  * @param  r/g/b：0 ~ 255，数值越大越亮
  * @note   共阳极：CCR 越大 -> 输出高电平越久 -> 灯越暗，故取反
  */
static void RGB_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    TIM_SetCompare2(TIM3, (uint16_t)(RGB_PWM_MAX - r));     /* 红 PB5 */
    TIM_SetCompare3(TIM3, (uint16_t)(RGB_PWM_MAX - g));     /* 绿 PB0 */
    TIM_SetCompare4(TIM3, (uint16_t)(RGB_PWM_MAX - b));     /* 蓝 PB1 */
}

int main(void)
{
    uint8_t color;

    RGB_Init();
    RGB_SetColor(0, 0, 0);      /* 上电先灭灯 */

    while (1)
    {
        /* 红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫 循环 */
        for (color = 0; color < 7U; color++)
        {
            RGB_SetColor(s_rainbow[color].r,
                         s_rainbow[color].g,
                         s_rainbow[color].b);

            Delay_ms(COLOR_DELAY_MS);   /* 每种颜色之间的停顿 */
        }
    }
}

/*********************************************END OF FILE**********************/
