/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 指南者 STM32F103VET6 —— 两套演示功能，宏切换
  *
  *          功能一：七彩灯（红橙黄绿青蓝紫循环，默认静音纯变色）
  *                  逻辑取自原有 rgb_buzzer 代码，按本板硬件重新映射：
  *                    R -> PB5 (TIM3_CH2)
  *                    G -> PB0 (TIM3_CH3)
  *                    B -> PB1 (TIM3_CH4)
  *                    RGBLED 共阳极，引脚拉低才亮，程序内做反相
  *                    BEEP -> PA8，高电平鸣响（声音可选，默认关闭）
  *
  *          功能二：蜂鸣器播放摩尔斯 SOS（保留，随时切回）
  *
  *          切换方式：只改下面 MODE_RGB_RAINBOW 这一行
  *              1 = 七彩灯      0 = SOS 蜂鸣器
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "bsp_beep.h"

/* ============================ 功能选择 ============================ */
#define MODE_RGB_RAINBOW    1       /* 1：七彩灯    0：SOS 蜂鸣器 */

/* 七彩灯模式下是否叠加蜂鸣器提示音：0 = 静音只变色，1 = 每种颜色响 N 声 */
#define RAINBOW_BEEP        0
/* ================================================================= */

/**
  * @brief  毫秒级延时（SysTick，时钟源 HCLK/8 = 9MHz）
  * @note   依赖 SystemInit 把系统时钟配到 72MHz，两套功能共用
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


#if (MODE_RGB_RAINBOW == 1)

/* ============ 功能一：七彩灯 + 蜂鸣器提示 ============ */

#define RGB_PWM_MAX     255U                        /* 占空比 0~255 */
#define PWM_ARR         (RGB_PWM_MAX)               /* ARR = 255，计 256 次 */
#define PWM_PSC         (72U - 1U)                  /* 72MHz/72/256 ≈ 3.9kHz */
#define COLOR_DELAY_MS  400U                        /* 每种颜色显示时长 */
#define BEEP_MS         80U                         /* 短提示音时长 */
#define BEEP_GAP_MS     80U                         /* 提示音间隔 */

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

#if (RAINBOW_BEEP == 1)
/**
  * @brief  短促提示音：响 BEEP_MS，停 BEEP_GAP_MS
  */
static void Buzzer_BeepShort(void)
{
    BEEP_ON();
    Delay_ms(BEEP_MS);
    BEEP_OFF();
    Delay_ms(BEEP_GAP_MS);
}
#endif

int main(void)
{
    uint8_t color;
#if (RAINBOW_BEEP == 1)
    uint8_t beep;
#endif

    RGB_Init();
#if (RAINBOW_BEEP == 1)
    BEEP_Init();                /* 蜂鸣器 PA8 初始化，默认关闭 */
#endif
    RGB_SetColor(0, 0, 0);      /* 上电先灭灯 */

    while (1)
    {
        /* 红 -> 橙 -> 黄 -> 绿 -> 青 -> 蓝 -> 紫 循环 */
        for (color = 0; color < 7U; color++)
        {
            RGB_SetColor(s_rainbow[color].r,
                         s_rainbow[color].g,
                         s_rainbow[color].b);

#if (RAINBOW_BEEP == 1)
            /* 第 color 种颜色响 color+1 声，用响声次数区分颜色 */
            for (beep = 0; beep <= color; beep++)
            {
                Buzzer_BeepShort();
            }
#endif

            Delay_ms(COLOR_DELAY_MS);   /* 每种颜色之间的停顿 */
        }
    }
}

#else   /* ============ 功能二：SOS 蜂鸣器（保留） ============ */

/* 摩尔斯码时长（1 个单位 = 200ms） */
#define DOT_MS          200U    /* 点 ·  1 个单位 */
#define DASH_MS         600U    /* 划 —  3 个单位 */
#define GAP_MS          200U    /* 码元间隔    */
#define LETTER_GAP_MS   600U    /* 字母间隔    */
#define WORD_GAP_MS     1400U   /* 单词间隔    */

/**
  * @brief  鸣响指定时长
  */
static void Beep(uint32_t ms)
{
    BEEP_ON();
    Delay_ms(ms);
    BEEP_OFF();
}

int main(void)
{
    BEEP_Init();                /* 蜂鸣器 PA8 初始化，默认关闭 */

    while (1)
    {
        /* S：··· */
        Beep(DOT_MS);   Delay_ms(GAP_MS);
        Beep(DOT_MS);   Delay_ms(GAP_MS);
        Beep(DOT_MS);   Delay_ms(LETTER_GAP_MS);

        /* O：--- */
        Beep(DASH_MS);  Delay_ms(GAP_MS);
        Beep(DASH_MS);  Delay_ms(GAP_MS);
        Beep(DASH_MS);  Delay_ms(LETTER_GAP_MS);

        /* S：··· */
        Beep(DOT_MS);   Delay_ms(GAP_MS);
        Beep(DOT_MS);   Delay_ms(GAP_MS);
        Beep(DOT_MS);

        Delay_ms(WORD_GAP_MS);  /* 一轮结束，循环 */
    }
}

#endif

/*********************************************END OF FILE**********************/
