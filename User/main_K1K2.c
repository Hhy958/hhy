/******************************************************************************
 * 文件名 : main_K1K2.c
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    K1 (PA0)  —— 按一次：七彩灯开始彩虹渐变；再按一次：关灯
 *    K2 (PC13) —— 按一次：蜂鸣器循环播放 SOS；再按一次：停止
 *    两个按键互相独立，都是一次按下切换一次状态（按住不放不会连发）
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
 ******************************************************************************/

#include "stm32f10x.h"

/* ======================= 引脚定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0

#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* S8550 是 PNP：低电平鸣响。
 * 如果你的板子实测是反的（高电平才响），把这里改成 0 即可。 */
#define BEEP_ACTIVE_LOW     1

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

/* ======================= 运行状态 ======================= */
static uint32_t s_now      = 0;         /* 毫秒计时，主循环里累加 */
static uint8_t  s_rgb_run  = 0;         /* 七彩灯：1 = 正在跑 */
static uint8_t  s_sos_run  = 0;         /* SOS   ：1 = 正在响 */

/* ======================= 1ms 节拍（轮询 SysTick，不用中断） ======================= */
/* 注意：SysTick 只初始化一次！
 * 以前是每等一次就重写 LOAD/VAL/CTRL，而写 VAL=0 会让计数器在下一个时钟
 * 立刻溢出并置 COUNTFLAG，于是“等 1ms”退化成“几乎不等”，主循环狂奔，
 * SOS 的 18 步在微秒内跑完并不断循环，蜂鸣器听起来就是连续长鸣、停不下来。 */
static void SysTick_Init_1ms(void)
{
    SysTick->CTRL = 0x00000000;
    SysTick->LOAD = 72000 - 1;                          /* 72MHz -> 72000 次 = 1ms */
    SysTick->VAL  = 71999;                              /* 从接近满值起跑，避免立刻置标志 */
    SysTick->CTRL = 0x00000005;                         /* 时钟=HCLK，使能，不开中断 */
}

static void SysTick_1ms_Wait(void)
{
    while ((SysTick->CTRL & 0x00010000) == 0)            /* 读 CTRL 会自动清 COUNTFLAG */
    {
    }
}

static void Delay_ms(uint32_t ms)
{
    while (ms--)
    {
        SysTick_1ms_Wait();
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

/* ======================= SOS 蜂鸣 ======================= */
typedef struct
{
    uint16_t ms;        /* 这一步持续多少毫秒 */
    uint8_t  level;     /* 1 = 响，0 = 停 */
} SosStep;

/*
 * S : 滴 滴 滴       O : 嗒 嗒 嗒       S : 滴 滴 滴
 * 点 200ms，划 600ms，点与点之间停 200ms，
 * 字母之间停 600ms，单词之间停 1400ms
 */
static const SosStep SOS_SEQ[] =
{
    {200, 1}, {200, 0}, {200, 1}, {200, 0}, {200, 1}, {600, 0},     /* S + 字母间隔 */
    {600, 1}, {200, 0}, {600, 1}, {200, 0}, {600, 1}, {600, 0},     /* O + 字母间隔 */
    {200, 1}, {200, 0}, {200, 1}, {200, 0}, {200, 1}, {1400, 0}     /* S + 单词间隔 */
};

#define SOS_LEN      (sizeof(SOS_SEQ) / sizeof(SOS_SEQ[0]))

static uint8_t  s_sos_idx    = 0;
static uint32_t s_sos_next   = 0;
static uint8_t  s_sos_started = 0;

static void SOS_Stop(void)
{
    BEEP_OFF();
    s_sos_started = 0;
    s_sos_idx     = 0;
}

static void SOS_Start(void)
{
    s_sos_idx     = 0;
    s_sos_started = 0;          /* 让 Tick 里从头开始 */
}

static void SOS_Tick(void)
{
    if (s_sos_started == 0)
    {
        s_sos_started = 1;
        s_sos_next    = s_now;                      /* 立刻执行第一步 */
    }

    if ((uint32_t)(s_now - s_sos_next) > 0x7FFFFFFF) /* s_now 还没到 */
    {
        return;
    }
    if (s_now < s_sos_next)
    {
        return;
    }

    if (s_sos_idx >= SOS_LEN)
    {
        /* 一轮 SOS 播完：关蜂鸣器，结束本次工作；再按 K2 会重新播一轮 */
        BEEP_OFF();
        s_sos_run     = 0;
        s_sos_started = 0;
        s_sos_idx     = 0;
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
 * 判定规则：必须先读到 0（松开）才“武装”，之后连续 3 次（30ms）读到 1 才算一次按下；
 * 触发后立即解除武装，按住不放不会连发，上电时引脚若是高电平也不会误触发。
 * 板上按键是 4.7K 下拉 + 按下接 3V3，所以松开读 0、按下读 1。 */
static void Key_Scan(void)
{
    static uint8_t k1_cnt   = 0;
    static uint8_t k2_cnt   = 0;
    static uint8_t k1_armed = 0;
    static uint8_t k2_armed = 0;

    uint8_t k1 = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    uint8_t k2 = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);

    /* ---- K1：七彩灯开关 ---- */
    if (k1 == 0)
    {
        k1_armed = 1;
        k1_cnt   = 0;
    }
    else if (k1_armed)
    {
        if (k1_cnt < 3)
        {
            k1_cnt++;
        }
        if (k1_cnt == 3)
        {
            k1_armed = 0;                            /* 一次按下只切一次 */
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

    /* ---- K2：SOS 开关 ---- */
    if (k2 == 0)
    {
        k2_armed = 1;
        k2_cnt   = 0;
    }
    else if (k2_armed)
    {
        if (k2_cnt < 3)
        {
            k2_cnt++;
        }
        if (k2_cnt == 3)
        {
            k2_armed = 0;                            /* 一次按下只切一次 */
            s_sos_run = (uint8_t)(!s_sos_run);
            if (s_sos_run)
            {
                SOS_Start();
            }
            else
            {
                SOS_Stop();
            }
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
    BEEP_OFF();

    Delay_ms(50);                       /* 上电等电源稳定 */

    while (1)
    {
        SysTick_1ms_Wait();                 /* 主循环 1ms 一拍 */
        s_now++;

        if ((s_now % 10) == 0)              /* 每 10ms 扫一次按键 */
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
