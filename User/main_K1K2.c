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
 * 【中断版 V2.0】全部工作都在中断里完成，主循环只睡觉（WFI）：
 *    SysTick 中断 1ms 一次  —— 系统时基，并推进按键消抖、七彩过渡、SOS 节奏
 *    EXTI0 中断            —— K1 (PA0) 上升沿（按下接 3V3）
 *    EXTI15_10 中断        —— K2 (PC13) 上升沿
 *    中断服务函数直接写在本文件里，所以工程里的 stm32f10x_it.c 保持"排除编译"；
 *    若以后要在 stm32f10x_it.c 里写中断，先把本文件末尾的三个函数删掉，
 *    否则会出现重复定义。
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    RGB  : PB5 = TIM3_CH2（部分重映射）→ R
 *           PB0 = TIM3_CH3             → G
 *           PB1 = TIM3_CH4             → B
 *           共阳极接 3.3V，GPIO 输出低电平才点亮 → CCR 越大越暗
 *
 *    BEEP : PA8 —— 实测高电平鸣响（PA8 输出高 -> 三极管导通 -> 响）
 *
 *    KEY1 : PA0  ，R4 4.7K 下拉到地，按下接 3V3（读到 1，上升沿）
 *    KEY2 : PC13 ，R5 4.7K 下拉到地，按下接 3V3（读到 1，上升沿）
 *
 * 版本记录：
 *    V1.0  2026-12-10  按键切换版：K1 开关七彩灯，K2 开关 SOS
 *    V1.1  2026-12-10  修正蜂鸣器极性（高电平鸣响，上电静音）；
 *                      K2 改为按一次只播一轮短 SOS（约 1.6 秒），播完自动停；
 *                      按键去抖改为"稳定电平变化"，按住不放不会连发
 *    V2.0  2026-12-14  改为中断驱动：SysTick 1ms 时基 + EXTI 外部中断按键，
 *                      主循环只 WFI 休眠，不再用任何阻塞延时
 ******************************************************************************/

#include "stm32f10x.h"

/* ======================= 引脚定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY1_EXTI_LINE      EXTI_Line0
#define KEY1_EXTI_PORT_SRC  GPIO_PortSourceGPIOA
#define KEY1_EXTI_PIN_SRC   GPIO_PinSource0

#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY2_EXTI_LINE      EXTI_Line13
#define KEY2_EXTI_PORT_SRC  GPIO_PortSourceGPIOC
#define KEY2_EXTI_PIN_SRC   GPIO_PinSource13

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* 实测这块板子是高电平鸣响（PA8 输出高 -> 三极管导通 -> 蜂鸣器响），
 * 所以这里取 0：BEEP_ON() = 输出高，BEEP_OFF() = 输出低（上电即静音）。 */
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

#define KEY_DEBOUNCE_MS     15          /* 捕获到上升沿后，等 15ms 再确认电平 */

/* ======================= 运行状态（中断与主循环共享，加 volatile） ======================= */
static volatile uint32_t s_ms      = 0;    /* 系统时基，SysTick 中断里每 1ms +1 */
static volatile uint8_t  s_rgb_run = 0;    /* 七彩灯：1 = 正在跑 */
static volatile uint8_t  s_sos_run = 0;    /* SOS   ：1 = 正在播 */

/* 按键消抖：EXTI 只负责"捕获到一次上升沿"，真正的判定放 SysTick 里做 */
typedef struct
{
    volatile uint8_t pend;          /* 1 = 已捕获边沿，正在等消抖 */
    volatile uint8_t cnt;           /* 剩余消抖毫秒数 */
} KeyDb_t;

static KeyDb_t s_k1;
static KeyDb_t s_k2;

/* ======================= SysTick：1ms 中断时基 ======================= */
/* 注意：只在这里配置一次，之后不再碰 LOAD/VAL。
 * 以前在延时函数里每轮写 VAL=0，会让计数器立刻溢出置 COUNTFLAG，
 * "等 1ms"退化成"几乎不等"，SOS 就会变成连续长鸣。 */
static void SysTick_Init_1ms_IT(void)
{
    SysTick->CTRL = 0x00000000;
    SysTick->LOAD = 72000 - 1;                          /* 72MHz -> 72000 次 = 1ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = 0x00000007;                         /* 时钟=HCLK，中断使能，计数使能 */
}

/* ======================= GPIO 初始化 ======================= */
static void KEY_EXTI_Init(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    /* K1 = PA0：板上 R4 4.7K 下拉到地，按下接 3V3 -> 读到 1 */
    gpio.GPIO_Pin   = KEY1_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &gpio);

    /* K2 = PC13：板上 R5 4.7K 下拉到地，按下接 3V3 -> 读到 1 */
    gpio.GPIO_Pin   = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* 把 EXTI0 连到 PA0、EXTI13 连到 PC13 */
    GPIO_EXTILineConfig(KEY1_EXTI_PORT_SRC, KEY1_EXTI_PIN_SRC);
    GPIO_EXTILineConfig(KEY2_EXTI_PORT_SRC, KEY2_EXTI_PIN_SRC);

    /* 上升沿触发：松手是低，按下变高 */
    exti.EXTI_Mode    = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;

    exti.EXTI_Line = KEY1_EXTI_LINE;
    EXTI_Init(&exti);

    exti.EXTI_Line = KEY2_EXTI_LINE;
    EXTI_Init(&exti);

    /* 清掉上电时可能残留的挂起标志，避免一上电就误触发一次 */
    EXTI_ClearITPendingBit(KEY1_EXTI_LINE | KEY2_EXTI_LINE);

    /* NVIC：K2 所在的是 EXTI15_10 共用中断 */
    nvic.NVIC_IRQChannel                   = EXTI0_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel                   = EXTI15_10_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);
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
    tb.TIM_Prescaler         = 71;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = PWM_TOP;                  /* ARR = 255 */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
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
static uint8_t  s_step_cnt = 0;     /* 30ms 计数（1ms 中断里累加） */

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
    s_step_cnt = 0;
    RGB_SetLevel(COLOR_TAB[0][0], COLOR_TAB[0][1], COLOR_TAB[0][2]);
}

/* 在 SysTick 中断里每 1ms 调一次 */
static void RGB_Tick_ISR(void)
{
    uint8_t  next;
    uint8_t  r, g, b;
    uint16_t inv;

    if (++s_step_cnt < STEP_MS)
    {
        return;
    }
    s_step_cnt = 0;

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
    { 60, 1}, { 60, 0}, { 60, 1}, { 60, 0}, { 60, 1}                /* S */
};

#define SOS_LEN      (sizeof(SOS_SEQ) / sizeof(SOS_SEQ[0]))

static uint8_t  s_sos_idx  = 0;
static uint16_t s_sos_left = 0;     /* 当前这一步还剩多少毫秒 */

static void SOS_Start(void)
{
    s_sos_idx  = 0;
    s_sos_left = 0;
    s_sos_run  = 1;
    BEEP_OFF();
}

/* 在 SysTick 中断里每 1ms 调一次：按表推进，播完自动关蜂鸣器 */
static void SOS_Tick_ISR(void)
{
    if (s_sos_left > 0)
    {
        s_sos_left--;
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

    s_sos_left = SOS_SEQ[s_sos_idx].ms;
    s_sos_idx++;
}

/* ======================= 按键消抖（在 SysTick 中断里做） ======================= */
/* 流程：EXTI 捕获到上升沿 -> 屏蔽该线 -> 15ms 后回读电平
 *       仍为高 => 确认按下，执行动作
 *       重新开放 EXTI，等下一次上升沿（必须先松手，所以按住不放不会连发） */
static void Key_Tick_ISR(void)
{
    /* ---------- K1：七彩灯开 / 关 ---------- */
    if (s_k1.pend)
    {
        if (s_k1.cnt > 0)
        {
            s_k1.cnt--;
        }
        if (s_k1.cnt == 0)
        {
            s_k1.pend = 0;

            if (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN))     /* 仍是高 -> 确认按下 */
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

            EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
            EXTI->IMR |= (uint32_t)KEY1_EXTI_LINE;              /* 重新开放中断 */
        }
    }

    /* ---------- K2：播一轮短 SOS ---------- */
    if (s_k2.pend)
    {
        if (s_k2.cnt > 0)
        {
            s_k2.cnt--;
        }
        if (s_k2.cnt == 0)
        {
            s_k2.pend = 0;

            if (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN))     /* 仍是高 -> 确认按下 */
            {
                SOS_Start();
            }

            EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
            EXTI->IMR |= (uint32_t)KEY2_EXTI_LINE;
        }
    }
}

/* ======================= 中断服务函数 ======================= */

/* K1：PA0 上升沿 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        EXTI->IMR &= ~(uint32_t)KEY1_EXTI_LINE;             /* 先屏蔽，消抖期间不再进中断 */
        EXTI_ClearITPendingBit(KEY1_EXTI_LINE);
        s_k1.cnt  = KEY_DEBOUNCE_MS;
        s_k1.pend = 1;
    }
}

/* K2：PC13 上升沿（与 EXTI10~15 共用中断） */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        EXTI->IMR &= ~(uint32_t)KEY2_EXTI_LINE;
        EXTI_ClearITPendingBit(KEY2_EXTI_LINE);
        s_k2.cnt  = KEY_DEBOUNCE_MS;
        s_k2.pend = 1;
    }
}

/* SysTick：1ms 一次，系统的所有节拍都在这里推进 */
void SysTick_Handler(void)
{
    s_ms++;                                                 /* 系统时基 */

    Key_Tick_ISR();                                         /* 按键消抖与动作 */

    if (s_rgb_run)
    {
        RGB_Tick_ISR();                                     /* 七彩过渡 */
    }

    if (s_sos_run)
    {
        SOS_Tick_ISR();                                     /* SOS 节奏 */
    }
}

/* ======================= 主函数 ======================= */
int main(void)
{
    BEEP_GPIO_Init();                   /* 先把蜂鸣器拉低，上电静音 */
    RGB_PWM_Init();
    RGB_AllOff();

    KEY_EXTI_Init();                    /* 按键 + EXTI + NVIC */
    SysTick_Init_1ms_IT();              /* 1ms 中断时基，最后再开 */

    while (1)
    {
        __WFI();                        /* 全部工作在中断里完成，主循环睡眠 */
    }
}

/*********************************************END OF FILE**********************/
