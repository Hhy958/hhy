/**
  ******************************************************************************
  * @file    main.c
  * @brief   野火 指南者 STM32F103VET6 —— 蜂鸣器播放摩尔斯 SOS
  *          蜂鸣器：PA8（BEEP），高电平鸣响
  *          节奏：S（···）  O（---）  S（···），循环往复
  ******************************************************************************
  * 摩尔斯码标准时序（以 1 个单位 time 为基准）
  *   点 ·       = 1 个单位
  *   划 —       = 3 个单位
  *   码元间隔   = 1 个单位
  *   字母间隔   = 3 个单位
  *   单词间隔   = 7 个单位
  *   本程序取 1 个单位 = 200ms
  ******************************************************************************
  */

#include "stm32f10x.h"
#include "bsp_beep.h"

/* ---------------- 摩尔斯码时长配置（单位 ms） ---------------- */
#define DOT_MS          200U    /* 短音（点）  1 个单位 */
#define DASH_MS         600U    /* 长音（划）  3 个单位 */
#define GAP_MS          200U    /* 码元间隔    1 个单位 */
#define LETTER_GAP_MS   600U    /* 字母间隔    3 个单位 */
#define WORD_GAP_MS     1400U   /* 单词间隔    7 个单位 */

/**
  * @brief  毫秒级延时（基于 SysTick，时钟源 HCLK/8 = 9MHz）
  * @param  n：延时长度，单位 ms
  * @note   需保证 SystemInit() 已将系统时钟配置为 72MHz（本工程默认配置）
  */
static void Delay_ms(uint32_t n)
{
    uint32_t i;

    SysTick->LOAD = 9000U - 1U;                 /* 9MHz 下计 9000 次为 1ms */
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;    /* CLKSOURCE=0：时钟源 HCLK/8 */

    for (i = 0; i < n; i++)
    {
        /* COUNTFLAG 在计数器减到 0 时由硬件置 1，读后自动清零 */
        while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U)
        {
        }
    }

    SysTick->CTRL = 0U;
    SysTick->VAL  = 0U;
}

/**
  * @brief  鸣响指定时长
  * @param  ms：鸣响时长，单位 ms
  */
static void Beep(uint32_t ms)
{
    BEEP_ON();
    Delay_ms(ms);
    BEEP_OFF();
}

int main(void)
{
    /* 蜂鸣器引脚初始化 */
    BEEP_Init();

    while (1)
    {
        /* ---------- S：··· 三个短音 ---------- */
        Beep(DOT_MS);
        Delay_ms(GAP_MS);
        Beep(DOT_MS);
        Delay_ms(GAP_MS);
        Beep(DOT_MS);
        Delay_ms(LETTER_GAP_MS);        /* 字母间隔 3 个单位 */

        /* ---------- O：--- 三个长音 ---------- */
        Beep(DASH_MS);
        Delay_ms(GAP_MS);
        Beep(DASH_MS);
        Delay_ms(GAP_MS);
        Beep(DASH_MS);
        Delay_ms(LETTER_GAP_MS);        /* 字母间隔 3 个单位 */

        /* ---------- S：··· 三个短音 ---------- */
        Beep(DOT_MS);
        Delay_ms(GAP_MS);
        Beep(DOT_MS);
        Delay_ms(GAP_MS);
        Beep(DOT_MS);

        /* ---------- 一个 SOS 单词结束，停顿 7 个单位后重复 ---------- */
        Delay_ms(WORD_GAP_MS);
    }
}

/*********************************************END OF FILE**********************/
