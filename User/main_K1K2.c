/******************************************************************************
 * 文件名 : main_K1K2.c（串口通信版：USART1 收发指令控制七彩灯 / SOS 蜂鸣）
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    串口指令（USART1，PA9=TX / PA10=RX，115200 8N1）
 *      1 / rgb    —— 七彩灯 开 / 关（同 K1）
 *      2 / sos    —— 播一轮短 SOS（同 K2）
 *      0 / off    —— 全部关闭
 *      ? / help   —— 打印指令表
 *      status     —— 查询状态
 *      echo       —— 回显 开 / 关 切换
 *    回显：按"帧"来算，一帧只回最后一个字符（默认开启）
 *          串口助手发 123 -> 只回来 1 个字符 '3'；发 234 -> 只回来 '4'
 *          帧的分界是"连续 30ms 没有新字节"，所以发完等一下就能看到
 *    上电：板子主动发一段提示（=== STM32F103 USART1 RXNE interrupt echo ===），
 *          串口助手开得晚也没关系，会每秒补一句 Ready. 直到你发第一个字符
 *    每条指令后面要带回车（串口助手勾"发送新行"）
 *
 *    按键仍然保留（可不用）：
 *      K1 (PA0)  —— 七彩灯开 / 关
 *      K2 (PC13) —— 播一轮短 SOS（约 1.6 秒），播完自动停
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    RGB  : PB5 = TIM3_CH2（部分重映射）→ R
 *           PB0 = TIM3_CH3             → G
 *           PB1 = TIM3_CH4             → B
 *           共阳极接 3.3V，GPIO 输出低电平才点亮 → CCR 越大越暗；
 *           灭灯要写 CCR = 256（大于 ARR），否则每个周期还剩 1/256 低电平会微亮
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

static void UART_Puts(const char *s);   /* 串口发送，实现在文件后半部分 */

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
    oc.TIM_Pulse       = PWM_TOP + 1;                    /* CCR=256 > ARR -> 恒高 -> 灯全灭 */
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

/* 共阳极：写入的 CCR 越大，灯越暗；灭灯用 CCR=256（>ARR）才是真正的 100% 高电平 */
static void RGB_SetLevel(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP + 1 - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP + 1 - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP + 1 - b);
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

/* 开 / 关 切换：按键和串口指令共用 */
static void RGB_Toggle(void)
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
        UART_Puts("SOS:DONE\r\n");                      /* 播完回报一声 */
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
            RGB_Toggle();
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

/* ======================= 串口通信（USART1: PA9=TX / PA10=RX, 115200 8N1） ======================= */
#define UART_RX_SIZE        64          /* 接收环形缓冲，2 的整数倍最好 */
#define CMD_MAX             16          /* 单条指令最大长度 */

static volatile uint8_t s_rx_buf[UART_RX_SIZE];
static volatile uint8_t s_rx_head = 0;      /* 中断里写 */
static volatile uint8_t s_rx_tail = 0;      /* 主循环读 */

static char    s_line[CMD_MAX];
static uint8_t s_line_len = 0;

/* 一帧 = 连续收到的一串字符，中间不断开超过 FRAME_GAP_MS 毫秒 */
#define FRAME_GAP_MS   30
static uint8_t s_rx_idle    = 0;    /* 距上一次收到字节过了几毫秒 */
static uint8_t s_frame_any  = 0;    /* 这一帧里有没有收到过字节 */
static char    s_last_ch    = 0;    /* 这一帧最后一个可见字符（丢掉 \r \n） */

static uint8_t s_echo_on   = 1;     /* 1 = 回显开启（默认开）：每帧只回最后一个字符 */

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

/* USART1 中断：只收字节、塞进环形缓冲；回显放到主循环做，
   否则中断回发和主循环回指令会抢同一个 DR，字节会互相覆盖（实测出现过 "1\rR\nGB:ON"） */
void USART1_IRQHandler(void)
{
    uint8_t next;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        char ch = (char)(USART_ReceiveData(USART1) & 0xFF);
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);

        next = (uint8_t)((s_rx_head + 1) % UART_RX_SIZE);
        if (next != s_rx_tail)                          /* 缓冲满了就丢新字节，不覆盖旧数据 */
        {
            s_rx_buf[s_rx_head] = (uint8_t)ch;
            s_rx_head = next;
        }
    }
}

static void UART_PutC(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == 0)
    {
    }
    USART1->DR = (uint16_t)c;
}

static void UART_Puts(const char *s)
{
    while (*s)
    {
        UART_PutC(*s++);
    }
}

static void UART_PutU(uint32_t v)
{
    char buf[12];
    int  i = 0;

    if (v == 0)
    {
        UART_PutC('0');
        return;
    }
    while (v > 0 && i < 11)
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }
    while (i-- > 0)
    {
        UART_PutC(buf[i]);
    }
}

static uint8_t UART_GetC(uint8_t *c)
{
    if (s_rx_tail == s_rx_head)
    {
        return 0;
    }
    *c = s_rx_buf[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1) % UART_RX_SIZE);
    return 1;
}

static uint8_t StrEq(const char *a, const char *b)
{
    while (*a != 0 && *b != 0)
    {
        if (*a != *b)
        {
            return 0;
        }
        a++;
        b++;
    }
    return (uint8_t)(*a == 0 && *b == 0);
}

static void CMD_Exec(char *cmd)
{
    char *p;

    for (p = cmd; *p != 0; p++)                         /* 不区分大小写 */
    {
        if (*p >= 'A' && *p <= 'Z')
        {
            *p = (char)(*p - 'A' + 'a');
        }
    }

    if (StrEq(cmd, "1") || StrEq(cmd, "rgb"))
    {
        RGB_Toggle();
        UART_Puts(s_rgb_run ? "RGB:ON\r\n" : "RGB:OFF\r\n");
    }
    else if (StrEq(cmd, "2") || StrEq(cmd, "sos"))
    {
        if (s_sos_run)
        {
            UART_Puts("SOS:BUSY\r\n");                  /* 上一轮还没播完 */
        }
        else
        {
            SOS_PlayOnce();
            UART_Puts("SOS:PLAY\r\n");
        }
    }
    else if (StrEq(cmd, "0") || StrEq(cmd, "off") || StrEq(cmd, "all"))
    {
        s_rgb_run = 0;
        RGB_AllOff();
        s_sos_run = 0;
        BEEP_OFF();
        UART_Puts("ALL:OFF\r\n");
    }
    else if (StrEq(cmd, "?") || StrEq(cmd, "help"))
    {
        UART_Puts("CMD: 1=RGB 2=SOS 0=OFF ?=HELP status echo\r\n");
    }
    else if (StrEq(cmd, "status"))
    {
        UART_Puts("STATUS RGB=");
        UART_PutU(s_rgb_run);
        UART_Puts(" SOS=");
        UART_PutU(s_sos_run);
        UART_Puts(" ECHO=");
        UART_PutU(s_echo_on);
        UART_Puts("\r\n");
    }
    else if (StrEq(cmd, "echo") || StrEq(cmd, "echoon") ||
             StrEq(cmd, "echo on") || StrEq(cmd, "echooff") ||
             StrEq(cmd, "echo off"))
    {
        if (StrEq(cmd, "echo") || StrEq(cmd, "echo on") || StrEq(cmd, "echoon"))
        {
            s_echo_on = (uint8_t)(!s_echo_on);          /* echo：单纯切换 */
            if (StrEq(cmd, "echoon") || StrEq(cmd, "echo on"))
            {
                s_echo_on = 1;                          /* 明确要求开 */
            }
        }
        else
        {
            s_echo_on = 0;                              /* 明确要求关 */
        }

        UART_Puts("\r\n");
        UART_Puts(s_echo_on ? "ECHO:ON\r\n" : "ECHO:OFF\r\n");
    }
    else
    {
        /* 不是指令就不回话：回显模式下发什么就回什么，别插一行 ERR 添乱 */
    }
}

/* 把攒好的一行拿去执行 */
static void CMD_ExecLine(void)
{
    if (s_line_len > 0)
    {
        s_line[s_line_len] = 0;
        s_line_len = 0;
        CMD_Exec(s_line);
    }
}

/* 一帧收完：只回这一帧的最后一个字符，指令照常执行 */
static void CMD_FrameEnd(void)
{
    s_frame_any = 0;
    s_rx_idle   = 0;

    if (s_echo_on && s_last_ch != 0)
    {
        UART_PutC(s_last_ch);                       /* 只输出一个字符 */
    }
    s_last_ch = 0;

    CMD_ExecLine();
}

/* 主循环里每 1ms 调一次：收字节 -> 判帧 -> 回最后一个字符 */
static void CMD_Poll(void)
{
    uint8_t c;

    while (UART_GetC(&c))
    {
        s_rx_idle   = 0;
        s_frame_any = 1;

        if (c != '\r' && c != '\n')                 /* 只记可见字符 */
        {
            s_last_ch = (char)c;
        }

        if (c == '\r' || c == '\n')
        {
            continue;                               /* 换行不算内容，等 30ms 静默判帧结束 */
        }

        if (s_line_len < CMD_MAX - 1)
        {
            char ch = (char)c;

            if (ch >= 'A' && ch <= 'Z')             /* 统一存小写，方便整词比对 */
            {
                ch = (char)(ch - 'A' + 'a');
            }
            s_line[s_line_len++] = ch;
            s_line[s_line_len]   = 0;
        }
        else
        {
            s_line_len = 0;                         /* 太长，丢掉这一行 */
        }
    }

    if (s_frame_any)
    {
        s_rx_idle++;
        if (s_rx_idle >= FRAME_GAP_MS)              /* 30ms 没新字节 = 这一帧结束了 */
        {
            CMD_FrameEnd();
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

    UART_GPIO_Init();                   /* 串口：PA9/PA10，115200 */

    /* ---- 上电主动打招呼：只发一次，不再重复 ---- */
    {
        uint16_t d;

        for (d = 0; d < 500; d++)                   /* 等电脑端把串口打开 */
        {
            SysTick_1ms_Wait();
        }

        UART_Puts("\r\n=== STM32F103 USART1 RXNE interrupt echo ===\r\n");
        UART_Puts("Baud 115200 8-N-1. Type a char, MCU echoes it.\r\n");
        UART_Puts("Ready.\r\n");
    }

    while (1)
    {
        SysTick_1ms_Wait();                 /* 主循环 1ms 一拍 */
        s_now++;
        CMD_Poll();                         /* 处理串口指令 */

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
