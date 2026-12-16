/******************************************************************************
 * 文件名 : main_TWO.K1K2.c（中断版：SysTick 1ms 时基 + EXTI 按键，主循环 WFI；轮询版见 main_K1K2.c）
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
 *    若以后要在 stm32f10x_it.c 里写中断，先把本文件里的中断函数删掉，
 *    否则会出现重复定义。
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    RGB  : PB5 = TIM3_CH2（部分重映射）→ R
 *           PB0 = TIM3_CH3             → G
 *           PB1 = TIM3_CH4             → B
 *           共阳极：D3 的公共端接 3V3，引脚拉低才点亮，所以 CCR = 255-亮度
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
 *    V2.1  2026-12-14  RGB 极性修正：D3 公共端接 3V3 为共阳极，引脚拉低点亮，
 *                      CCR 用 255-亮度 反相计算，上电 CCR=255 灯全灭
 *    V2.2  2026-12-16  重构：两个按键的消抖/捕获合并为 Key_Debounce_ISR、Key_Capture_Edge
 *                      一份通用逻辑；颜色插值抽成 RGB_Lerp；SysTick 重装值改用
 *                      SystemCoreClock 计算；补全函数注释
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

#define KEY_NUM             2U              /* 按键个数 */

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

#define PWM_TOP             255U            /* PWM 满量程 0~255 */

#define KEY_DEBOUNCE_MS     15U             /* 捕获到上升沿后，等 15ms 再确认电平 */

/* ======================= 运行状态（中断与主循环共享，加 volatile） ======================= */
static volatile uint32_t s_ms      = 0;     /* 系统时基，SysTick 中断里每 1ms +1 */
static volatile uint8_t  s_rgb_run = 0;     /* 七彩灯：1 = 正在跑 */
static volatile uint8_t  s_sos_run = 0;     /* SOS   ：1 = 正在播 */

/* 按键消抖：EXTI 只负责"捕获到一次上升沿"，真正的判定放 SysTick 里做 */
typedef struct
{
    volatile uint8_t pend;              /* 1 = 已捕获边沿，正在等消抖 */
    volatile uint8_t cnt;               /* 剩余消抖毫秒数 */
} KeyDb_t;

/* ======================= SysTick：1ms 中断时基 ======================= */
/* 注意：只在这里配置一次，之后不再碰 LOAD/VAL。
 * 以前在延时函数里每轮写 VAL=0，会让计数器立刻溢出置 COUNTFLAG，
 * "等 1ms"退化成"几乎不等"，SOS 就会变成连续长鸣。 */
static void SysTick_Init_1ms_IT(void)
{
    SysTick->CTRL = 0x00000000;
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;       /* 72MHz -> 71999，即 1ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;            /* 时钟=HCLK，中断使能，计数使能 */
}

/* ======================= GPIO / EXTI 初始化 ======================= */
/* 配置 K1/K2 为下拉输入 + 上升沿触发 EXTI 中断（按下接 3V3，读到 1） */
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

/* 蜂鸣器引脚 PA8：推挽输出，上电先拉低静音 */
static void BEEP_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    BEEP_OFF();
}

/* RGB 三路 PWM 初始化（TIM3 CH2/3/4，初始 CCR=256 灯全灭） */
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
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = PWM_TOP + 1U;                    /* CCR=256 > ARR -> 恒高 -> 灯全灭 */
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

#define COLOR_NUM     7U
#define STEP_NUM      40U           /* 40 步走完一次颜色过渡 */
#define STEP_MS       30U           /* 每 30ms 一步 -> 约 1.2 秒换一个颜色 */

static uint8_t  s_col_idx  = 0;
static uint8_t  s_step     = 0;
static uint8_t  s_step_cnt = 0;     /* 30ms 计数（1ms 中断里累加） */

/* 共阳极（D3 公共端接 3V3）：引脚低电平点亮，所以 CCR 要取反。
 * 注意：ARR = 255 时 CCR = 255 每个周期还剩 1/256 的低电平（灯会微亮），
 * 所以灭灯要写 CCR = 256（大于 ARR -> 恒高 -> 真正全灭）。 */
static void RGB_SetLevel(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP + 1U - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP + 1U - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP + 1U - b);
}

/* 三路全灭 */
static void RGB_AllOff(void)
{
    RGB_SetLevel(0, 0, 0);
}

/* 从第一个颜色（红）重新开始渐变 */
static void RGB_Restart(void)
{
    s_col_idx  = 0;
    s_step     = 0;
    s_step_cnt = 0;
    RGB_SetLevel(COLOR_TAB[0][0], COLOR_TAB[0][1], COLOR_TAB[0][2]);
}

/* 开 / 关切换（K1 按下时调用） */
static void RGB_Toggle(void)
{
    s_rgb_run = (uint8_t)(!s_rgb_run);
    if (s_rgb_run != 0)
    {
        RGB_Restart();
    }
    else
    {
        RGB_AllOff();
    }
}

/* 单通道线性插值：step=0 返回 a，step=STEP_NUM 返回 b（这里 step 取 0..STEP_NUM-1） */
static uint8_t RGB_Lerp(uint8_t a, uint8_t b, uint8_t step)
{
    uint16_t inv = (uint16_t)(STEP_NUM - step);

    return (uint8_t)(((uint16_t)a * inv + (uint16_t)b * step) / STEP_NUM);
}

/* 在 SysTick 中断里每 1ms 调一次：每 30ms 走一步颜色过渡 */
static void RGB_Tick_ISR(void)
{
    uint8_t  next;
    uint8_t  r, g, b;

    if (++s_step_cnt < STEP_MS)
    {
        return;
    }
    s_step_cnt = 0;

    next = (uint8_t)((s_col_idx + 1U) % COLOR_NUM);

    /* 在当前颜色与下一个颜色之间做线性插值，第 s_step 步 */
    r = RGB_Lerp(COLOR_TAB[s_col_idx][0], COLOR_TAB[next][0], s_step);
    g = RGB_Lerp(COLOR_TAB[s_col_idx][1], COLOR_TAB[next][1], s_step);
    b = RGB_Lerp(COLOR_TAB[s_col_idx][2], COLOR_TAB[next][2], s_step);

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

#define SOS_LEN     ((uint8_t)(sizeof(SOS_SEQ) / sizeof(SOS_SEQ[0])))

static uint8_t  s_sos_idx  = 0;
static uint16_t s_sos_left = 0;     /* 当前这一步还剩多少毫秒 */

/* 开始播放一轮（K2 按下时调用）；重复调用从头开始 */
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

    if (SOS_SEQ[s_sos_idx].level != 0)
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

/* ======================= 按键（EXTI 捕获边沿 + SysTick 消抖） ======================= */
/* 每个按键一份配置：端口、引脚、EXTI 线、确认按下后的动作。
 * 两个按键共用同一套捕获/消抖函数，不再各写一遍重复逻辑。 */
typedef struct
{
    KeyDb_t       db;
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint32_t      exti_line;
    void        (*on_press)(void);
} Key_t;

static Key_t s_keys[KEY_NUM] =
{
    { {0, 0}, KEY1_PORT, KEY1_PIN, KEY1_EXTI_LINE, RGB_Toggle },    /* K1：七彩灯开/关 */
    { {0, 0}, KEY2_PORT, KEY2_PIN, KEY2_EXTI_LINE, SOS_Start  }     /* K2：播一轮短 SOS */
};

/* EXTI 中断里调用：捕获到上升沿后先屏蔽该线，并启动消抖计时 */
static void Key_Capture_Edge(Key_t *k)
{
    EXTI->IMR &= ~(uint32_t)k->exti_line;               /* 消抖期间不再进中断 */
    EXTI_ClearITPendingBit(k->exti_line);
    k->db.cnt  = KEY_DEBOUNCE_MS;
    k->db.pend = 1;
}

/* SysTick 中断里每 1ms 调一次：消抖计时到 0 后回读电平，
 * 仍为高 => 确认按下，执行动作；随后重新开放 EXTI（必须先松手才有下一次上升沿）。 */
static void Key_Debounce_ISR(Key_t *k)
{
    if (k->db.pend == 0)
    {
        return;
    }
    if (k->db.cnt > 0)
    {
        k->db.cnt--;
    }
    if (k->db.cnt != 0)
    {
        return;
    }
    k->db.pend = 0;

    if (GPIO_ReadInputDataBit(k->port, k->pin) != 0)    /* 仍是高 -> 确认按下 */
    {
        if (k->on_press != 0)
        {
            k->on_press();
        }
    }

    EXTI_ClearITPendingBit(k->exti_line);
    EXTI->IMR |= (uint32_t)k->exti_line;                /* 重新开放中断 */
}

/* ======================= 中断服务函数 ======================= */

/* K1：PA0 上升沿 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY1_EXTI_LINE) != RESET)
    {
        Key_Capture_Edge(&s_keys[0]);
    }
}

/* K2：PC13 上升沿（与 EXTI10~15 共用中断） */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetITStatus(KEY2_EXTI_LINE) != RESET)
    {
        Key_Capture_Edge(&s_keys[1]);
    }
}

/* SysTick：1ms 一次，系统的所有节拍都在这里推进 */
void SysTick_Handler(void)
{
    uint8_t i;

    s_ms++;                                                 /* 系统时基 */

    for (i = 0; i < KEY_NUM; i++)                           /* 按键消抖与动作 */
    {
        Key_Debounce_ISR(&s_keys[i]);
    }

    if (s_rgb_run != 0)
    {
        RGB_Tick_ISR();                                     /* 七彩过渡 */
    }

    if (s_sos_run != 0)
    {
        SOS_Tick_ISR();                                     /* SOS 节奏 */
    }
}

/* ======================= 串口调试输出（USART1: PA9=TX, PA10=RX, 115200） ======================= */
#define DBG_UART            0       /* 1 = 打开串口调试输出，0 = 关闭（正式使用关掉，释放 PA9/PA10） */

#if DBG_UART
/* 初始化 USART1 为只发送调试口 */
static void DBG_UART_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;                       /* TX */
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin   = GPIO_Pin_10;                      /* RX */
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = 115200;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

/* 阻塞发送一个字节 */
static void DBG_PutC(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == 0)
    {
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

/* 发送字符串 */
static void DBG_Puts(const char *s)
{
    while (*s != '\0')
    {
        DBG_PutC(*s);
        s++;
    }
}

/* 发送无符号十进制整数 */
static void DBG_PutU(uint32_t v)
{
    char buf[12];
    int  i = 0;

    if (v == 0)
    {
        DBG_PutC('0');
        return;
    }
    while ((v > 0) && (i < 11))
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (i-- > 0)
    {
        DBG_PutC(buf[i]);
    }
}
#endif

/* ======================= LED 硬件自检（临时排查用） ======================= */
#define LED_SELFTEST        0           /* 1 = 上电只跑彩灯自检，0 = 正常程序 */

#if LED_SELFTEST
/* 粗略软件延时（仅自检用） */
static void SELFTEST_Delay(uint32_t ms)
{
    volatile uint32_t n;
    while (ms--)
    {
        for (n = 0; n < 6000; n++)
        {
        }
    }
}

/* 绕开定时器，直接拉高 PB5/PB0/PB1（共阳极 -> 全灭） */
static void SELFTEST_Pins(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin   = RGB_R_PIN | RGB_G_PIN | RGB_B_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RGB_PORT, &gpio);
    GPIO_SetBits(RGB_PORT, RGB_R_PIN | RGB_G_PIN | RGB_B_PIN);
}

/* 依次：只 R 亮 / 只 G 亮 / 只 B 亮 / 全灭 / 全亮，每个 1.5 秒 */
static void SELFTEST_Run(void)
{
    for (;;)
    {
        TIM3->CCR2 = 0;   TIM3->CCR3 = 255; TIM3->CCR4 = 255;   /* 只 R 亮 */
        SELFTEST_Delay(1500);

        TIM3->CCR2 = 255; TIM3->CCR3 = 0;   TIM3->CCR4 = 255;   /* 只 G 亮 */
        SELFTEST_Delay(1500);

        TIM3->CCR2 = 255; TIM3->CCR3 = 255; TIM3->CCR4 = 0;     /* 只 B 亮 */
        SELFTEST_Delay(1500);

        TIM3->CCR2 = 255; TIM3->CCR3 = 255; TIM3->CCR4 = 255;   /* 全高 -> 灭 */
        SELFTEST_Delay(1500);

        TIM3->CCR2 = 0;   TIM3->CCR3 = 0;   TIM3->CCR4 = 0;     /* 全低 -> 全亮 */
        SELFTEST_Delay(1500);
    }
}
#endif

/* ======================= 主函数 ======================= */
int main(void)
{
    BEEP_GPIO_Init();                   /* 先把蜂鸣器拉低，上电静音 */

#if LED_SELFTEST
    RGB_PWM_Init();                     /* 自检走 PWM 通道 */
    SELFTEST_Run();
#endif

    RGB_PWM_Init();
    RGB_AllOff();

    KEY_EXTI_Init();                    /* 按键 + EXTI + NVIC */
#if DBG_UART
    DBG_UART_Init();
#endif
    SysTick_Init_1ms_IT();              /* 1ms 中断时基，最后再开 */

    while (1)
    {
#if DBG_UART
        {
            static uint32_t dbg_last = 0;
            if ((uint32_t)(s_ms - dbg_last) >= 500U)
            {
                dbg_last = s_ms;
                DBG_Puts("t=");     DBG_PutU(s_ms);
                DBG_Puts(" CNT=");  DBG_PutU(TIM3->CNT);
                DBG_Puts(" PSC=");  DBG_PutU(TIM3->PSC);
                DBG_Puts(" ARR=");  DBG_PutU(TIM3->ARR);
                DBG_Puts(" CR1=");  DBG_PutU(TIM3->CR1);
                DBG_Puts(" CFGR="); DBG_PutU(RCC->CFGR);
                DBG_Puts(" CCR=");  DBG_PutU(TIM3->CCR2);
                DBG_PutC(',');      DBG_PutU(TIM3->CCR3);
                DBG_PutC(',');      DBG_PutU(TIM3->CCR4);
                DBG_Puts(" K1=");   DBG_PutU(GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN));
                DBG_Puts(" K2=");   DBG_PutU(GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN));
                DBG_Puts(" RGB=");  DBG_PutU(s_rgb_run);
                DBG_Puts(" SOS=");  DBG_PutU(s_sos_run);
                DBG_Puts(" MAPR="); DBG_PutU(AFIO->MAPR);
                DBG_Puts(" CRL=");  DBG_PutU(GPIOB->CRL);
                DBG_Puts(" ODR=");  DBG_PutU(GPIOB->ODR);
                DBG_Puts(" IDR=");  DBG_PutU(GPIOB->IDR);
                DBG_Puts("\r\n");
            }
        }
#endif
        __WFI();                        /* 其余时间睡眠，靠中断唤醒 */
    }
}

/*********************************************END OF FILE**********************/
