/******************************************************************************
 * 文件名 : main_K1K2_char_echo.c（串口通信版快照：逐字符回显 + 指令控制七彩灯 / SOS）
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    串口指令（USART1，PA9=TX / PA10=RX，115200 8N1）
 *      1 / rgb    —— 七彩灯 开 / 关（同 K1）
 *      2 / sos    —— 播一轮短 SOS（同 K2）
 *      0 / off    —— 全部关闭
 *      ? / help   —— 打印指令表
 *      status     —— 查询状态
 *      echo       —— 回显 开 / 关 切换（echoon / echooff 可明确开关）
 *    回显：收到一个 char 就原样发回一个 char（逐字符，默认开启），
 *          串口助手发什么就回来什么，跟本地打字一样
 *    上电：板子主动发一段提示（=== STM32F103 USART1 RXNE interrupt echo ===），
 *          串口助手开得晚也没关系，会补发 Ready. 直到收到第一个字符
 *    每条指令后面要带回车（串口助手勾"发送新行"）
 *
 *    按键仍然保留（可不用）：
 *      K1 (PA0)  —— 七彩灯开 / 关
 *      K2 (PC13) —— 播一轮短 SOS（约 1.6 秒），播完自动停
 *
 * 说明   : 本文件是逐字符回显版本的快照（不在 Keil 工程编译列表里），
 *          与 main_K1K2.c 共用 uart_cmd.c 里的环形缓冲 / 行组装 / 指令查表。
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    RGB  : PB5 = TIM3_CH2（部分重映射）→ R
 *           PB0 = TIM3_CH3             → G
 *           PB1 = TIM3_CH4             → B
 *           共阳极接 3.3V，GPIO 输出低电平才点亮 → CCR 越大越暗；
 *           灭灯要写 CCR = 256（大于 ARR），否则每个周期还剩 1/256 低电平会微亮
 *
 *    BEEP : PA8，实测高电平鸣响；若换板子实测低电平才响，把 BEEP_ACTIVE_LOW 改成 1
 *
 *    KEY1 : PA0  ，R4 4.7K 下拉到地，按下接 3V3（读到 1）
 *    KEY2 : PC13 ，R5 4.7K 下拉到地，按下接 3V3（读到 1）
 *
 * 版本记录 :
 *    V1.0  2026-12-14  串口指令 + 逐字符回显
 *    V1.1  2026-12-16  重构：接入 uart_cmd 公共模块；按键扫描通用化；指令查表；
 *                      删掉 echo 命令里空的 if 冗余分支；补注释与边界处理
 ******************************************************************************/

#include "stm32f10x.h"
#include "uart_cmd.h"

/* ======================= 引脚与参数定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY_NUM             2U

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8

/* 实测这块板子是"高电平鸣响"（PA8 输出高 -> 三极管导通 -> 蜂鸣器响），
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

#define PWM_TOP             255U        /* PWM 满量程 0~255 */

#define KEY_SCAN_MS         10U         /* 10ms 扫一次按键 */
#define KEY_DEBOUNCE        3U          /* 连续 3 次读到同一电平才认（30ms 去抖） */

/* ======================= 运行状态 ======================= */
static uint32_t s_now      = 0;         /* 毫秒计时，主循环里累加 */
static uint8_t  s_rgb_run  = 0;         /* 七彩灯：1 = 正在跑 */
static uint8_t  s_sos_run  = 0;         /* SOS   ：1 = 正在响（一轮） */

static void UART_Puts(const char *s);   /* 串口发送，实现在文件后半部分（SOS_Tick 会用到） */

/* ======================= 1ms 节拍（轮询 SysTick，不用中断） ======================= */
/* 注意：SysTick 只初始化一次！
 * 若每等一次就重写 LOAD/VAL，写 VAL=0 会让计数器立刻溢出置 COUNTFLAG，
 * "等 1ms"退化成"几乎不等"，主循环狂奔，SOS 会在微秒内跑完并反复重启，
 * 听起来就是连续长鸣、停不下来。 */
static void SysTick_Init_1ms(void)
{
    SysTick->CTRL = 0x00000000;
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;       /* 72MHz -> 71999，即 1ms */
    SysTick->VAL  = 71999;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_ENABLE_Msk;            /* 时钟=HCLK，使能，不开中断 */
}

/* 轮询等待 1ms 节拍：读 CTRL 的 COUNTFLAG（读后自动清零） */
static void SysTick_1ms_Wait(void)
{
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0)
    {
    }
}

/* ======================= GPIO 初始化 ======================= */
/* 按键 GPIO：PA0 / PC13 下拉输入，按下读到 1 */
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

/* 蜂鸣器引脚 PA8：推挽输出，上电先静音 */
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
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;            /* 高电平有效，配合下面反相计算 */
    oc.TIM_Pulse       = PWM_TOP + 1U;                   /* CCR=256 > ARR -> 恒高 -> 灯全灭 */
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

#define COLOR_NUM     7U            /* 颜色个数 */
#define STEP_NUM      40U           /* 40 步走完一次颜色过渡 */
#define STEP_MS       30U           /* 每 30ms 一步 -> 约 1.2 秒换一个颜色 */

static uint8_t  s_col_idx  = 0;
static uint8_t  s_step     = 0;
static uint32_t s_rgb_last = 0;

/* 共阳极：写入的 CCR 越大，灯越暗；灭灯用 CCR=256（>ARR）才是真正的 100% 高电平 */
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
    s_rgb_last = s_now;
}

/* 开 / 关 切换：按键和串口指令共用 */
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

/* 单通道线性插值：step 取 0..STEP_NUM-1，step=0 返回 a，越接近 STEP_NUM 越接近 b */
static uint8_t RGB_Lerp(uint8_t a, uint8_t b, uint8_t step)
{
    uint16_t inv = (uint16_t)(STEP_NUM - step);

    return (uint8_t)(((uint16_t)a * inv + (uint16_t)b * step) / STEP_NUM);
}

/* 主循环每 1ms 调一次：每 30ms 走一步颜色过渡 */
static void RGB_Tick(void)
{
    uint8_t next;
    uint8_t r, g, b;

    if ((uint32_t)(s_now - s_rgb_last) < STEP_MS)
    {
        return;
    }
    s_rgb_last = s_now;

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
static uint32_t s_sos_next = 0;         /* 下一步开始播放的时刻 */

/* 开始播放一轮（重复调用不会叠加） */
static void SOS_PlayOnce(void)
{
    if (s_sos_run != 0)
    {
        return;
    }
    s_sos_idx  = 0;
    s_sos_next = s_now;
    s_sos_run  = 1;
    BEEP_OFF();
}

/* 主循环每 1ms 调一次：按表推进，播完自动关蜂鸣器并回报 SOS:DONE */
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
        UART_Puts("SOS:DONE\r\n");                      /* 播完回报一声 */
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

    s_sos_next = s_now + SOS_SEQ[s_sos_idx].ms;
    s_sos_idx++;
}

/* ======================= 按键扫描 ======================= */
/* 每 10ms 调用一次：连续 3 次（30ms）读到同一电平才认为电平真的变了，
 * 只在"松开(0) -> 按下(1)"这一下动作，按住不放不会重复触发。
 * 两个按键共用 Key_ScanOne，不再各写一遍相同的去抖代码。 */
typedef struct
{
    GPIO_TypeDef *port;                 /* 按键端口 */
    uint16_t      pin;                  /* 按键引脚 */
    uint8_t       prev;                 /* 上一次采样值 */
    uint8_t       stable;               /* 已确认的稳定电平 */
    uint8_t       cnt;                  /* 连续相同采样次数 */
    void        (*on_press)(void);      /* 确认按下时执行的动作 */
} Key_t;

/* K1：七彩灯开 / 关 */
static void Key1_OnPress(void)
{
    RGB_Toggle();
}

/* K2：播一轮短 SOS */
static void Key2_OnPress(void)
{
    SOS_PlayOnce();
}

static Key_t s_keys[KEY_NUM] =
{
    { KEY1_PORT, KEY1_PIN, 0, 0, 0, Key1_OnPress },
    { KEY2_PORT, KEY2_PIN, 0, 0, 0, Key2_OnPress }
};

/* 上电时用当前电平做初始值：若引脚本来就是高，也不会误触发一次 */
static void Key_State_Init(void)
{
    uint8_t i;

    for (i = 0; i < KEY_NUM; i++)
    {
        s_keys[i].stable = GPIO_ReadInputDataBit(s_keys[i].port, s_keys[i].pin);
        s_keys[i].prev   = s_keys[i].stable;
        s_keys[i].cnt    = 0;
    }
}

/* 扫描一个按键（每 10ms 调一次） */
static void Key_ScanOne(Key_t *k)
{
    uint8_t level = GPIO_ReadInputDataBit(k->port, k->pin);

    if (level != k->prev)
    {
        k->prev = level;
        k->cnt  = 0;
    }
    else if (k->cnt < KEY_DEBOUNCE)
    {
        k->cnt++;
    }

    if ((k->cnt >= KEY_DEBOUNCE) && (k->stable != level))
    {
        k->stable = level;
        if ((level == 1) && (k->on_press != 0))          /* 松 -> 按：触发一次 */
        {
            k->on_press();
        }
    }
}

/* 扫描全部按键（每 10ms 调一次） */
static void Key_Scan(void)
{
    uint8_t i;

    for (i = 0; i < KEY_NUM; i++)
    {
        Key_ScanOne(&s_keys[i]);
    }
}

/* ======================= 串口通信（USART1: PA9=TX / PA10=RX, 115200 8N1） ======================= */
static RingBuf_t s_rx;                  /* 接收环形缓冲：中断写，主循环读 */
static LineAsm_t s_line;                /* 行组装：把字节拼成一条指令 */
static uint8_t   s_echo_on = 1;         /* 1 = 回显开启（默认开）：收到什么原样发回什么 */

/* 初始化 USART1：115200 8N1，开接收中断 */
static void UART_GPIO_Init(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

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
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);      /* 收到一个字节就进中断 */

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

/* 阻塞发送一个字节：等 TXE 置位后写入 DR */
static void UART_PutC(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == 0)
    {
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

/* 发送字符串 */
static void UART_Puts(const char *s)
{
    while (*s != '\0')
    {
        UART_PutC(*s);
        s++;
    }
}

/* 发送无符号十进制整数 */
static void UART_PutU(uint32_t v)
{
    char buf[12];
    int  i = 0;

    if (v == 0)
    {
        UART_PutC('0');
        return;
    }
    while ((v > 0) && (i < 11))
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (i-- > 0)
    {
        UART_PutC(buf[i]);
    }
}

/* USART1 中断：收到一个字节 -> 放进环形缓冲；回显开启时再原样回发一个字节 */
void USART1_IRQHandler(void)
{
    uint8_t ch;

    /* 溢出错误(ORE)：读 SR 后读 DR 清除并丢弃该字节 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
        return;
    }

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        ch = (uint8_t)USART_ReceiveData(USART1);        /* 读 DR 自动清 RXNE */

        /* 逐字符回显：收到什么 char 就发回什么 char（115200 下一字节约 87us） */
        if (s_echo_on != 0)
        {
            UART_PutC((char)ch);
        }

        (void)RingBuf_Put(&s_rx, ch);                   /* 缓冲满时内部丢弃新字节并计数 */
    }
}

/* ======================= 串口指令处理 ======================= */
/* 指令编号：作为 switch 的标签，字符串匹配交给下面的别名表 */
typedef enum
{
    ECHO_CMD_UNKNOWN = 0,
    ECHO_CMD_RGB,
    ECHO_CMD_SOS,
    ECHO_CMD_ALL_OFF,
    ECHO_CMD_HELP,
    ECHO_CMD_STATUS,
    ECHO_CMD_ECHO_TOGGLE,
    ECHO_CMD_ECHO_ON,
    ECHO_CMD_ECHO_OFF
} EchoCmdId_t;

/* 指令别名表：新增写法只改这张表 */
static const CmdAlias_t ECHO_CMD_TABLE[] =
{
    { "1",         (uint8_t)ECHO_CMD_RGB         },
    { "rgb",       (uint8_t)ECHO_CMD_RGB         },
    { "2",         (uint8_t)ECHO_CMD_SOS         },
    { "sos",       (uint8_t)ECHO_CMD_SOS         },
    { "0",         (uint8_t)ECHO_CMD_ALL_OFF     },
    { "off",       (uint8_t)ECHO_CMD_ALL_OFF     },
    { "all",       (uint8_t)ECHO_CMD_ALL_OFF     },
    { "?",         (uint8_t)ECHO_CMD_HELP        },
    { "help",      (uint8_t)ECHO_CMD_HELP        },
    { "status",    (uint8_t)ECHO_CMD_STATUS      },
    { "echo",      (uint8_t)ECHO_CMD_ECHO_TOGGLE },
    { "echoon",    (uint8_t)ECHO_CMD_ECHO_ON     },
    { "echo on",   (uint8_t)ECHO_CMD_ECHO_ON     },
    { "echooff",   (uint8_t)ECHO_CMD_ECHO_OFF    },
    { "echo off",  (uint8_t)ECHO_CMD_ECHO_OFF    }
};
#define ECHO_CMD_NUM    ((uint8_t)(sizeof(ECHO_CMD_TABLE) / sizeof(ECHO_CMD_TABLE[0])))

/* 打印开关类命令的统一回应："ECHO:ON" / "ECHO:OFF" */
static void CMD_ReportEcho(void)
{
    UART_Puts((s_echo_on != 0) ? "ECHO:ON\r\n" : "ECHO:OFF\r\n");
}

/* 执行一条已规范化的指令（小写、无首尾空白、非空） */
static void CMD_Exec(const char *cmd)
{
    uint8_t id = Cmd_Lookup(ECHO_CMD_TABLE, ECHO_CMD_NUM, cmd, (uint8_t)ECHO_CMD_UNKNOWN);

    switch (id)
    {
    case ECHO_CMD_RGB:
        RGB_Toggle();
        UART_Puts((s_rgb_run != 0) ? "RGB:ON\r\n" : "RGB:OFF\r\n");
        break;

    case ECHO_CMD_SOS:
        if (s_sos_run != 0)
        {
            UART_Puts("SOS:BUSY\r\n");                  /* 上一轮还没播完 */
        }
        else
        {
            SOS_PlayOnce();
            UART_Puts("SOS:PLAY\r\n");
        }
        break;

    case ECHO_CMD_ALL_OFF:
        s_rgb_run = 0;
        RGB_AllOff();
        s_sos_run = 0;
        BEEP_OFF();
        UART_Puts("ALL:OFF\r\n");
        break;

    case ECHO_CMD_HELP:
        UART_Puts("CMD: 1=RGB 2=SOS 0=OFF ?=HELP status echo\r\n");
        break;

    case ECHO_CMD_STATUS:
        UART_Puts("STATUS RGB=");
        UART_PutU((uint32_t)s_rgb_run);
        UART_Puts(" SOS=");
        UART_PutU((uint32_t)s_sos_run);
        UART_Puts(" ECHO=");
        UART_PutU((uint32_t)s_echo_on);
        UART_Puts("\r\n");
        break;

    case ECHO_CMD_ECHO_TOGGLE:                          /* echo：单纯切换 */
        s_echo_on = (uint8_t)(!s_echo_on);
        CMD_ReportEcho();
        break;

    case ECHO_CMD_ECHO_ON:                              /* 明确要求开 */
        s_echo_on = 1;
        CMD_ReportEcho();
        break;

    case ECHO_CMD_ECHO_OFF:                             /* 明确要求关 */
        s_echo_on = 0;
        CMD_ReportEcho();
        break;

    default:
        /* 不是指令就不回话：回显模式下发什么就回什么，别插一行 ERR 添乱 */
        break;
    }
}

/* 主循环随时调用：从环形缓冲取字节拼成一行（回显已经在中断里做完），
 * 收到回车 / 换行就结束一行并执行指令。 */
static void CMD_Poll(void)
{
    uint8_t c;
    uint8_t result;

    while (RingBuf_Get(&s_rx, &c) != 0)
    {
        if ((c == '\r') || (c == '\n'))                 /* 回车 / 换行 = 一条指令结束 */
        {
            result = LineAsm_End(&s_line);
            if (result == LINE_OK)
            {
                CMD_Exec(s_line.buf);
            }
            else if (result == LINE_OVERFLOW)
            {
                UART_Puts("\r\nERR:TOO_LONG\r\n");
            }
        }
        else
        {
            LineAsm_Put(&s_line, (char)c);
        }
    }
}

/* ======================= 上电打招呼 ======================= */
/* 串口助手经常比板子晚开：先等 300ms 枚举，再每秒补发一次 "Ready."，
 * 最多补 3 次；一旦收到第一个字符就停止打扰。 */
static void Boot_Greeting(void)
{
    uint8_t  i;
    uint16_t d;

    for (d = 0; d < 300U; d++)                      /* 给电脑端一点枚举时间 */
    {
        SysTick_1ms_Wait();
    }

    UART_Puts("\r\n=== STM32F103 USART1 RXNE interrupt echo ===\r\n");
    UART_Puts("Baud 115200 8-N-1. Type a char, MCU echoes it.\r\n");
    UART_Puts("Ready.\r\n");

    for (i = 0; i < 3U; i++)
    {
        for (d = 0; d < 1000U; d++)
        {
            SysTick_1ms_Wait();
        }
        if (RingBuf_Pending(&s_rx) != 0)
        {
            break;                                  /* 已经有人发字符了，不打扰 */
        }
        UART_Puts("Ready.\r\n");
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
    RingBuf_Init(&s_rx);
    LineAsm_Init(&s_line);

    UART_GPIO_Init();                   /* 串口：PA9/PA10，115200 */

    Boot_Greeting();

    while (1)
    {
        SysTick_1ms_Wait();             /* 主循环 1ms 一拍 */
        s_now++;
        CMD_Poll();                     /* 处理串口指令 */

        if ((s_now % KEY_SCAN_MS) == 0U)    /* 每 10ms 扫一次按键 */
        {
            Key_Scan();
        }

        if (s_rgb_run != 0)
        {
            RGB_Tick();
        }

        if (s_sos_run != 0)
        {
            SOS_Tick();
        }
    }
}
