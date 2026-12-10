/******************************************************************************
 * 文件名 : main_K1K2.c
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    K1 (PA0)  —— 按一次：七彩灯开始彩虹渐变；再按一次：关灯
 *    K2 (PC13) —— 按一次：蜂鸣器播放"一轮"短 SOS（约 1.6 秒），播完自动停
 *                 不按就完全不响，不需要再按一次去停
 *    两个按键都是"按一次动一次"，按住不放不会连发
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    RGB  : PB5 = TIM3_CH2（部分重映射）→ R
 *           PB0 = TIM3_CH3             → G
 *           PB1 = TIM3_CH4             → B
 *           共阳极接 3.3V，GPIO 输出低电平才点亮 → CCR 越大越暗
 *
 *    BEEP : PA8 → R44(100Ω) → Q3(S8550, PNP) 基极
 *           PNP 低电平导通 → PA8 拉低时蜂鸣器响
 *
 *    KEY1 : PA0  ，R4 4.7K 下拉到地，按下接 3V3（读到 1）
 *    KEY2 : PC13 ，R5 4.7K 下拉到地，按下接 3V3（读到 1）
 *
 * 版本记录：
 *    V1.0  2026-12-10  按键切换版：K1 开关七彩灯，K2 开关 SOS
 *    V1.1  2026-12-10  修正蜂鸣器极性（PA8 高电平鸣响，上电静音）；
 *                      K2 改为按一次只播一轮短 SOS（约 1.6 秒），播完自动停；
 *                      按键去抖改为"稳定电平变化"，按住不放不会连发
 ******************************************************************************/

#include "stm32f10x.h"

/* ======================= 引脚定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0

#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* 实测这块板子是"高电平鸣响"（PA8 输出高 -> 三极管导通 -> 蜂鸣器响），
 * 所以这里取 0：BEEP_ON() = 输出高，BEEP_OFF() = 输出低（上电即静音）。
 * 如果换板子实测是低电平才响，把这里改回 1。 */
#define BEEP_ACTIVE_LOW     0

#if BEEP_ACTIVE_LOW
  #define BEEP_ON()         GPIO_ResetBits(BEEP_PORT, BEEP_PIN)
  #define BEEP_OFF()        GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#else
  #define BEEP_ON()         GPIO_SetBits(BEEP_PORT, BEEP_PIN)
  #define BEEP_OFF()        GPIO_ResetBits(BEEP_PORT, BEEP_PIN)
#endif

#define RGB_PORT            GPIOB
#define RGB_R_PIN           GPIO_Pin_5
#define RGB_G_PIN           GPIO_Pin_0
#define RGB_B_PIN           GPIO_Pin_1

#define PWM_TOP             255         /* PWM 满量程 0~255 */

#define KEY_SCAN_MS         10          /* 10ms 扫一次按键 */
#define KEY_DEBOUNCE        3           /* 连续 3 次读到同一电平才认（30ms 去抖） */

/* ======================= 运行状态 ======================= */
static uint32_t s_now      = 0;         /* 毫秒计时，主循环里累加 */
static uint8_t  s_rgb_run  = 0;         /* 七彩灯：1 = 正在跑 */
static uint8_t  s_sos_run  = 0;         /* SOS   ：1 = 正在响（一轮） */

/* ======================= 1ms 节拍（轮询 SysTick，不用中断） ======================= */
/* 注意：SysTick 只初始化一次！
 * 若每等一次就重写 LOAD/VAL，写 VAL=0 会让计数器立刻溢出置 COUNTFLAG，
 * “等 1ms”退化成“几乎不等”，主循环狂奔，SOS 会在微秒内跑完并反复重启，
 * 听起来就是连续长鸣、停不下来。 */
static void SysTick_Init_1ms(void)
{
    SysTick->CTRL = 0x00000000;
    SysTick->LOAD = 72000 - 1;                          /* 72MHz -> 72000 次 = 1ms */
    SysTick->VAL  = 71999;
    SysTick->CTRL = 0x00000005;                         /* 时钟=HCLK，使能，不开中断 */
}

static void SysTick_1ms_Wait(void)
{
    while ((SysTick->CTRL & 0x00010000) == 0)            /* 读 CTRL 会自动清 COUNTFLAG */
    {
    }
}

/* ======================= GPIO 初始化 ======================= */
static void KEY_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    /* K1 = PA0：板上 R4 4.7K 下拉到地，按下接 3V3 -> 读到 1 */
    gpio.GPIO_Pin   = KEY1_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &gpio);

    /* K2 = PC13：板上 R5 4.7K 下拉到地，按下接 3V3 -> 读到 1 */
    gpio.GPIO_Pin   = KEY2_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY2_PORT, &gpio);
}

static void BEEP_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    BEEP_OFF();                                          /* 上电先不响 */
}

static void RGB_PWM_Init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    /* TIM3 部分重映射：CH2 从 PA7 挪到 PB5，CH3/CH4 仍是 PB0/PB1 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);

    /* PB5 / PB0 / PB1 复用推挽输出 */
    gpio.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &gpio);

    /* 1MHz 计数，周期 256 -> PWM 约 3.9kHz */
    tb.TIM_Prescaler     = 71;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = PWM_TOP;                      /* ARR = 255 */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;            /* 高电平有效，配合下面反相计算 */
    oc.TIM_Pulse       = PWM_TOP;                        /* 初始占空比 100% -> 灯灭 */
    TIM_OC2Init(TIM3, &oc);                              /* CH2 -> PB5 -> R */
    TIM_OC3Init(TIM3, &oc);                              /* CH3 -> PB0 -> G */
    TIM_OC4Init(TIM3, &oc);                              /* CH4 -> PB1 -> B */

    TIM_Cmd(TIM3, ENABLE);
}

/* ======================= 七彩灯 ======================= */
/* 红、橙、黄、绿、青、蓝、紫 */
static const uint8_t COLOR_TAB[7][3] =
{
    {255,   0,   0},
    {255, 128,   0},
    {255, 255,   0},
    {  0, 255,   0},
    {  0, 255, 255},
    {  0,   0, 255},
    {128,   0, 255}
};

#define COLOR_NUM     7
#define STEP_NUM      40            /* 40 步走完一次颜色过渡 */
#define STEP_MS       30            /* 每 30ms 一步 -> 约 1.2 秒换一个颜色 */

static uint8_t  s_col_idx  = 0;
static uint8_t  s_step     = 0;
static uint32_t s_rgb_last = 0;

/* 共阳极：写入的 CCR 越大，灯越暗 */
static void RGB_SetLevel(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP - b);
}

static void RGB_AllOff(void)
{
    RGB_SetLevel(0, 0, 0);
}

static void RGB_Restart(void)
{
    s_col_idx  = 0;
    s_step     = 0;
    s_rgb_last = s_now;
}

static void RGB_Tick(void)
{
    uint8_t  next;
    uint8_t  r, g, b;
    uint16_t inv;

    if ((uint32_t)(s_now - s_rgb_last) < STEP_MS)
    {
        return;
    }
    s_rgb_last = s_now;

    next = (uint8_t)((s_col_idx + 1) % COLOR_NUM);

    /* 在两个颜色之间做线性插值，第 s_step 步 */
    inv = (uint16_t)(STEP_NUM - s_step);
    r = (uint8_t)((COLOR_TAB[s_col_idx][0] * inv + COLOR_TAB[next][0] * s_step) / STEP_NUM);
    g = (uint8_t)((COLOR_TAB[s_col_idx][1] * inv + COLOR_TAB[next][1] * s_step) / STEP_NUM);
    b = (uint8_t)((COLOR_TAB[s_col_idx][2] * inv + COLOR_TAB[next][2] * s_step) / STEP_NUM);

    RGB_SetLevel(r, g, b);

    s_step++;
    if (s_step >= STEP_NUM)
    {
        s_step    = 0;
        s_col_idx = next;
    }
}

/* ======================= SOS 蜂鸣（只播一轮，短版） ======================= */
typedef struct
{
    uint16_t ms;        /* 这一步持续多少毫秒 */
    uint8_t  level;     /* 1 = 响，0 = 停 */
} SosStep;

/*
 * S : 滴 滴 滴       O : 嗒 嗒 嗒       S : 滴 滴 滴
 * 点 60ms，划 180ms，间隔 60ms，字母之间停 180ms
 * 整轮约 1.6 秒，播完就静音
 */
static const SosStep SOS_SEQ[] =
{
    { 60, 1}, { 60, 0}, { 60, 1}, { 60, 0}, { 60, 1}, {180, 0},     /* S + 字母间隔 */
    {180, 1}, { 60, 0}, {180, 1}, { 60, 0}, {180, 1}, {180, 0},     /* O + 字母间隔 */
    { 60, 1}, { 60, 0}, { 60, 1}, { 60, 0}, { 60, 1}, {  0, 0}      /* S 结束 */
};

#define SOS_LEN      (sizeof(SOS_SEQ) / sizeof(SOS_SEQ[0]))

static uint8_t  s_sos_idx  = 0;
static uint32_t s_sos_next = 0;

/* 开始播放一轮（重复调用不会叠加） */
static void SOS_PlayOnce(void)
{
    if (s_sos_run)
    {
        return;
    }
    s_sos_idx  = 0;
    s_sos_next = s_now;
    s_sos_run  = 1;
    BEEP_OFF();
}

/* 每 1ms 调一次：按表推进，播完自动关蜂鸣器 */
static void SOS_Tick(void)
{
    if ((int32_t)(s_now - s_sos_next) < 0)              /* 还没到下一步的时间 */
    {
        return;
    }

    if (s_sos_idx >= SOS_LEN)                           /* 一轮播完 -> 静音收工 */
    {
        BEEP_OFF();
        s_sos_run = 0;
        return;
    }

    if (SOS_SEQ[s_sos_idx].level)
    {
        BEEP_ON();
    }
    else
    {
        BEEP_OFF();
    }

    s_sos_next = s_now + SOS_SEQ[s_sos_idx].ms;
    s_sos_idx++;
}

/* ======================= 按键扫描 ======================= */
/* 每 10ms 调用一次。
 * 规则：连续 3 次（30ms）读到同一电平才认为电平真的变了，
 *       只有"松开(0) -> 按下(1)"这一下才动作，按住不放不会重复触发。
 * 板上按键是 4.7K 下拉 + 按下接 3V3，所以松开读 0、按下读 1。 */
static uint8_t s_k1_prev   = 0;        /* 上一次采样值 */
static uint8_t s_k1_stable = 0;        /* 已确认的稳定电平 */
static uint8_t s_k1_cnt    = 0;
static uint8_t s_k2_prev   = 0;
static uint8_t s_k2_stable = 0;
static uint8_t s_k2_cnt    = 0;

/* 上电时用当前电平做初始值：若引脚本来就是高，也不会误触发一次 */
static void Key_State_Init(void)
{
    s_k1_stable = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    s_k1_prev   = s_k1_stable;
    s_k1_cnt    = 0;

    s_k2_stable = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);
    s_k2_prev   = s_k2_stable;
    s_k2_cnt    = 0;
}

static void Key_Scan(void)
{
    uint8_t k1 = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    uint8_t k2 = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);

    /* ---------- K1：七彩灯开 / 关 ---------- */
    if (k1 != s_k1_prev)
    {
        s_k1_prev = k1;
        s_k1_cnt  = 0;
    }
    else if (s_k1_cnt < KEY_DEBOUNCE)
    {
        s_k1_cnt++;
    }

    if ((s_k1_cnt >= KEY_DEBOUNCE) && (s_k1_stable != k1))
    {
        s_k1_stable = k1;
        if (k1 == 1)                                     /* 松 -> 按：切一次 */
        {
            s_rgb_run = (uint8_t)(!s_rgb_run);
            if (s_rgb_run)
            {
                RGB_Restart();
            }
            else
            {
                RGB_AllOff();
            }
        }
    }

    /* ---------- K2：播一轮短 SOS ---------- */
    if (k2 != s_k2_prev)
    {
        s_k2_prev = k2;
        s_k2_cnt  = 0;
    }
    else if (s_k2_cnt < KEY_DEBOUNCE)
    {
        s_k2_cnt++;
    }

    if ((s_k2_cnt >= KEY_DEBOUNCE) && (s_k2_stable != k2))
    {
        s_k2_stable = k2;
        if (k2 == 1)                                     /* 松 -> 按：播一轮 */
        {
            SOS_PlayOnce();
        }
    }
}

/* ======================= 主函数 ======================= */
int main(void)
{
    KEY_GPIO_Init();
    BEEP_GPIO_Init();
    RGB_PWM_Init();

    SysTick_Init_1ms();                 /* 节拍定时器只配一次 */

    RGB_AllOff();
    BEEP_OFF();                         /* 上电不响，静音待命 */

    Key_State_Init();                   /* 记录按键上电时的电平 */

    while (1)
    {
        SysTick_1ms_Wait();                 /* 主循环 1ms 一拍 */
        s_now++;

        if ((s_now % KEY_SCAN_MS) == 0)     /* 每 10ms 扫一次按键 */
        {
            Key_Scan();
        }

        if (s_rgb_run)
        {
            RGB_Tick();
        }

        if (s_sos_run)
        {
            SOS_Tick();
        }
    }
}
