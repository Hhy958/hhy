/******************************************************************************
 * 文件名 : main_K1K2.c（上位机控制蜂鸣器 / 闪灯）
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    串口指令（USART1，PA9=TX / PA10=RX，115200 8N1，带回车结束）
 *      1 —— 红灯 以 200ms 间隔一亮一灭（再发一次 1 关闭）
 *      2 —— 绿灯 以 200ms 间隔一亮一灭（再发一次 2 关闭）
 *      3 —— 蓝灯 以 200ms 间隔一亮一灭（再发一次 3 关闭）
 *      4 —— 蜂鸣器 开 / 关
 *      0 —— 全部关闭
 *    串口助手勾“发送新行”；无回显，只回执行结果
 *
 *    按键保留：K1 (PA0) = 红灯闪烁开关，K2 (PC13) = 蜂鸣器开关
 *
 *    定时统一用 SysTick：1ms 中断一次，s_now 只在中断中累加，
 *    上电 500ms、闪烁 200ms 都按中断次数计算，不用软件 delay。
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    LED  : PB5=TIM3_CH2(部分重映射)=R、PB0=TIM3_CH3=G、PB1=TIM3_CH4=B
 *           共阳极接 3.3V，引脚拉低点亮，灭灯写 CCR=256（大于 ARR）
 *    BEEP : PA8，高电平鸣响
 *    KEY  : PA0 / PC13，4.7K 下拉，按下接 3V3（读到 1）
 ******************************************************************************/

#include "stm32f10x.h"

/* ======================= 引脚定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0

#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define LED_PORT            GPIOB
#define LED_R_PIN           GPIO_Pin_5
#define LED_G_PIN           GPIO_Pin_0
#define LED_B_PIN           GPIO_Pin_1

#define KEY_SCAN_MS         10          /* 10ms 扫一次按键 */
#define KEY_DEBOUNCE        3           /* 连续 3 次（30ms）确认一次动作 */
#define BLINK_MS            200         /* 每 200ms 翻转一次 = 一亮一灭各 200ms */
#define BOOT_WAIT_MS        500U        /* 上电精确等待 500ms */

/* ======================= 1ms 系统时基（SysTick 中断） ======================= */
/* 72MHz / 72000 = 1000Hz：每 72000 个内核时钟产生一次中断，即 1ms。
 * s_now 只在中断中累加；500ms = 500 次中断，不用软件 delay。 */
static volatile uint32_t s_now = 0;

static void SysTick_Init_1ms(void)
{
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;   /* 重装值 71999 */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;       /* HCLK + 中断 + 使能 */
}

void SysTick_Handler(void)
{
    s_now++;                                        /* 中断里只做计时 */
}

/* ======================= GPIO 初始化 ======================= */
static void GPIO_All_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); /* 释放 PB5 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);     /* TIM3_CH2 挪到 PB5 */

    /* K1=PA0、K2=PC13：4.7K 下拉，按下接 3V3 */
    gpio.GPIO_Pin   = KEY1_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &gpio);
    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* BEEP=PA8 推挽输出 */
    gpio.GPIO_Pin  = BEEP_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(BEEP_PORT, &gpio);
    BEEP_OFF();

    /* LED=PB5/PB0/PB1 复用推挽，交给 TIM3 PWM 驱动 */
    gpio.GPIO_Pin  = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(LED_PORT, &gpio);
}

/* ======================= LED PWM ======================= */
#define PWM_TOP 255

static void LED_PWM_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    tb.TIM_Prescaler     = 71;                      /* 1MHz 计数 */
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = PWM_TOP;                 /* PWM 约 3.9kHz */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = PWM_TOP + 1;               /* CCR=256 -> 恒高 -> 灯灭 */
    TIM_OC2Init(TIM3, &oc);                         /* PB5 -> R */
    TIM_OC3Init(TIM3, &oc);                         /* PB0 -> G */
    TIM_OC4Init(TIM3, &oc);                         /* PB1 -> B */

    TIM_Cmd(TIM3, ENABLE);
}

/* 共阳极：写入的 CCR 越大灯越暗；r/g/b 为 0 灭、255 全亮 */
static void LED_Set(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP + 1 - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP + 1 - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP + 1 - b);
}

static void LED_AllOff(void)
{
    LED_Set(0, 0, 0);
}

/* ======================= 闪烁状态（1红 2绿 3蓝） ======================= */
#define COLOR_OFF  0
#define COLOR_R    1
#define COLOR_G    2
#define COLOR_B    3

static uint8_t  s_color      = COLOR_OFF;   /* 当前选中的颜色，0 = 没在闪 */
static uint8_t  s_blink_on   = 0;           /* 当前半周期是亮还是灭 */
static uint32_t s_blink_last = 0;           /* 上一次翻转的 SysTick 时刻 */

static void Blink_Apply(void)
{
    if (s_blink_on)
    {
        LED_Set((s_color == COLOR_R) ? 255 : 0,
                (s_color == COLOR_G) ? 255 : 0,
                (s_color == COLOR_B) ? 255 : 0);
    }
    else
    {
        LED_AllOff();
    }
}

/* 同一颜色再发一次 = 关闭；发别的颜色 = 直接切换过去 */
static void Blink_Toggle(uint8_t color)
{
    if (s_color == color)
    {
        s_color = COLOR_OFF;
        LED_AllOff();
    }
    else
    {
        s_color      = color;
        s_blink_on   = 1;
        s_blink_last = s_now;
        Blink_Apply();
    }
}

/* 每个 SysTick 毫秒节拍调用：到 200ms 就翻转亮灭 */
static void Blink_Tick(void)
{
    if (s_color == COLOR_OFF)
    {
        return;
    }
    if ((uint32_t)(s_now - s_blink_last) < BLINK_MS)
    {
        return;
    }
    s_blink_last += BLINK_MS;               /* 沿固定时间轴推进，不累积误差 */
    s_blink_on   = (uint8_t)(!s_blink_on);
    Blink_Apply();
}

/* ======================= 蜂鸣器 ======================= */
static uint8_t s_beep_run = 0;

static void BEEP_Toggle(void)
{
    s_beep_run = (uint8_t)(!s_beep_run);
    if (s_beep_run)
    {
        BEEP_ON();
    }
    else
    {
        BEEP_OFF();
    }
}

/* ======================= 按键扫描 ======================= */
static uint8_t s_k1_prev = 0, s_k1_stable = 0, s_k1_cnt = 0;
static uint8_t s_k2_prev = 0, s_k2_stable = 0, s_k2_cnt = 0;

static void Key_State_Init(void)
{
    s_k1_stable = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    s_k1_prev   = s_k1_stable;
    s_k2_stable = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);
    s_k2_prev   = s_k2_stable;
}

static void Key_Scan(void)
{
    uint8_t k1 = GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN);
    uint8_t k2 = GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN);

    if (k1 != s_k1_prev) { s_k1_prev = k1; s_k1_cnt = 0; }
    else if (s_k1_cnt < KEY_DEBOUNCE) { s_k1_cnt++; }
    if (s_k1_cnt >= KEY_DEBOUNCE && s_k1_stable != k1)
    {
        s_k1_stable = k1;
        if (k1 == 1) { Blink_Toggle(COLOR_R); }     /* K1：红灯闪烁开关 */
    }

    if (k2 != s_k2_prev) { s_k2_prev = k2; s_k2_cnt = 0; }
    else if (s_k2_cnt < KEY_DEBOUNCE) { s_k2_cnt++; }
    if (s_k2_cnt >= KEY_DEBOUNCE && s_k2_stable != k2)
    {
        s_k2_stable = k2;
        if (k2 == 1) { BEEP_Toggle(); }             /* K2：蜂鸣器开关 */
    }
}

/* ======================= 串口通信（USART1: PA9=TX / PA10=RX, 115200 8N1） ======================= */
#define UART_RX_SIZE 64
#define CMD_MAX      16

static volatile uint8_t s_rx_buf[UART_RX_SIZE];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

static char    s_line[CMD_MAX];
static uint8_t s_line_len  = 0;
static uint32_t s_rx_last  = 0;
static uint8_t s_frame_any = 0;

static void UART_Init_115200(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = 115200;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority        = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

/* 中断只收字节进环形缓冲，不回发，避免和主循环输出抢 DR */
void USART1_IRQHandler(void)
{
    uint8_t next;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART1);
        USART_ClearITPendingBit(USART1, USART_IT_RXNE);

        next = (uint8_t)((s_rx_head + 1) % UART_RX_SIZE);
        if (next != s_rx_tail)
        {
            s_rx_buf[s_rx_head] = ch;
            s_rx_head = next;
        }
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

static uint8_t StrEq(const char *a, const char *b)
{
    while (*a && *b && *a == *b)
    {
        a++;
        b++;
    }
    return (uint8_t)(*a == 0 && *b == 0);
}

static void CMD_Exec(const char *cmd)
{
    if (StrEq(cmd, "1") || StrEq(cmd, "r") || StrEq(cmd, "red"))
    {
        Blink_Toggle(COLOR_R);
        UART_Puts(s_color == COLOR_R ? "RED:ON\r\n" : "RED:OFF\r\n");
    }
    else if (StrEq(cmd, "2") || StrEq(cmd, "g") || StrEq(cmd, "green"))
    {
        Blink_Toggle(COLOR_G);
        UART_Puts(s_color == COLOR_G ? "GREEN:ON\r\n" : "GREEN:OFF\r\n");
    }
    else if (StrEq(cmd, "3") || StrEq(cmd, "b") || StrEq(cmd, "blue"))
    {
        Blink_Toggle(COLOR_B);
        UART_Puts(s_color == COLOR_B ? "BLUE:ON\r\n" : "BLUE:OFF\r\n");
    }
    else if (StrEq(cmd, "4") || StrEq(cmd, "beep"))
    {
        BEEP_Toggle();
        UART_Puts(s_beep_run ? "BEEP:ON\r\n" : "BEEP:OFF\r\n");
    }
    else if (StrEq(cmd, "0") || StrEq(cmd, "off") || StrEq(cmd, "all"))
    {
        s_color = COLOR_OFF;
        LED_AllOff();
        s_beep_run = 0;
        BEEP_OFF();
        UART_Puts("ALL:OFF\r\n");
    }
    else if (StrEq(cmd, "?") || StrEq(cmd, "help"))
    {
        UART_Puts("1=RED 2=GREEN 3=BLUE 4=BEEP 0=OFF\r\n");
    }
}

/* 收字节，连续 30ms 没有新字节就认为一帧结束，然后执行 */
static void CMD_Poll(void)
{
    uint8_t c;

    while (UART_GetC(&c))
    {
        s_rx_last   = s_now;
        s_frame_any = 1;

        if (c == '\r' || c == '\n')
        {
            continue;
        }
        if (s_line_len < CMD_MAX - 1)
        {
            if (c >= 'A' && c <= 'Z')
            {
                c = (uint8_t)(c - 'A' + 'a');
            }
            s_line[s_line_len++] = (char)c;
        }
        else
        {
            s_line_len = 0;                         /* 太长，丢掉这一帧 */
        }
    }

    if (s_frame_any && (uint32_t)(s_now - s_rx_last) >= 30U)
    {
        s_frame_any = 0;
        s_line[s_line_len] = 0;
        s_line_len = 0;
        CMD_Exec(s_line);
    }
}

/* ======================= 主函数 ======================= */
int main(void)
{
    uint32_t last_ms;

    GPIO_All_Init();
    LED_PWM_Init();
    SysTick_Init_1ms();
    LED_AllOff();
    BEEP_OFF();
    Key_State_Init();
    UART_Init_115200();

    /* 上电精确等待 500ms：等满 500 个 SysTick 中断，不用软件 delay */
    {
        uint32_t start = s_now;
        while ((uint32_t)(s_now - start) < BOOT_WAIT_MS)
        {
        }
    }
    UART_Puts("Ready.\r\n");

    last_ms = s_now;

    while (1)
    {
        uint32_t now = s_now;

        CMD_Poll();                                 /* 串口随时处理 */

        if (now != last_ms)                         /* 每个 1ms 节拍处理一次 */
        {
            last_ms = now;

            if ((now % KEY_SCAN_MS) == 0)           /* 每 10ms 扫一次按键 */
            {
                Key_Scan();
            }

            Blink_Tick();                           /* 200ms 闪烁推进 */
        }
    }
}
