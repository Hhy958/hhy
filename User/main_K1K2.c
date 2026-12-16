/******************************************************************************
 * 文件名 : main_K1K2.c（上位机串口指令控制闪灯 / 蜂鸣器，轮询主循环版）
 * 芯片   : STM32F103VET6（野火指南者）
 *
 * 功能   :
 *    串口指令（USART1，PA9=TX / PA10=RX，115200 8N1）
 *      1 / r / red     —— 红灯 以 200ms 间隔一亮一灭（再发一次同一颜色关闭）
 *      2 / g / green   —— 绿灯 以 200ms 间隔一亮一灭（再发一次同一颜色关闭）
 *      3 / b / blue    —— 蓝灯 以 200ms 间隔一亮一灭（再发一次同一颜色关闭）
 *      4 / beep        —— 蜂鸣器 开 / 关
 *      5 / dht / th    —— 立即查询一次温湿度并打印
 *      0 / off / all   —— 全部关闭
 *      ? / help        —— 打印指令表
 *    帧结束：连续 30ms 没有新字节就认为一条指令结束（不区分大小写，忽略首尾空格）
 *    回显关闭，只回执行结果；无法识别的指令回 "ERR:UNKNOWN"，
 *    超过 15 个字符的超长帧整帧丢弃并回 "ERR:TOO_LONG"
 *
 *    DHT11 温湿度（单总线，DATA=PE6）：
 *      上电等 2s 后，每 2s 自动读一次并打印到串口（DHT11 两次读取至少间隔 2s）：
 *        DHT11: TEMP=25.0C HUMI=60.0%RH
 *      读失败时打印 DHT11: ERR NO_RESPONSE / TIMEOUT / CHECKSUM / BUS_LOW
 *      （BUS_LOW = 总线空闲时就是低电平，多为传感器插反/短路；NO_RESPONSE = 没插传感器或没应答）
 *      发指令 5 / dht / th 可手动查询（距上次读取不足 2s 时直接回上次缓存结果）
 *
 *    按键保留：K1 (PA0) = 红灯闪烁开关，K2 (PC13) = 蜂鸣器开关
 *
 *    定时统一用 SysTick：1ms 中断一次，s_now 只在中断中累加，
 *    上电 500ms、闪烁 200ms 都按中断次数计算，不用软件 delay。
 *
 * 模块划分 :
 *    uart_cmd.c —— 环形缓冲 / 行组装 / 指令别名查表（公共组件，可单独测试）
 *    dht11.c    —— DHT11 单总线驱动（PE6 + TIM4 微秒时基）
 *    本文件     —— 硬件初始化、LED 闪烁状态机、蜂鸣器、按键扫描、指令执行、温湿度显示
 *
 * 硬件连接（依据《野火_指南者原理图_2020-05-06》）：
 *    LED   : PB5=TIM3_CH2(部分重映射)=R、PB0=TIM3_CH3=G、PB1=TIM3_CH4=B
 *            共阳极接 3.3V，引脚拉低点亮，灭灯写 CCR=256（大于 ARR）
 *    BEEP  : PA8，高电平鸣响
 *    KEY   : PA0 / PC13，4.7K 下拉，按下接 3V3（读到 1）
 *    DHT11 : U16 接口，VDD=3V3、DATA=PE6（4.7K 上拉）、GND=GND
 *
 * 版本记录 :
 *    V1.0  2026-12-15  上位机数字指令控制：1红 / 2绿 / 3蓝 200ms 闪烁，4 蜂鸣器
 *    V1.1  2026-12-16  重构：接入 uart_cmd 公共模块；按键扫描合并为一份通用逻辑；
 *                       指令处理拆成"查表 + 执行"；补全函数注释；
 *                       边界处理：超长帧整帧丢弃、未知指令、串口溢出(ORE)错误
 *    V1.2  2026-12-16  新增 DHT11 温湿度采集：PE6 单总线 + TIM4 微秒时基，
 *                       每 2s 自动打印 TEMP / HUMI，指令 5/dht/th 可手动查询
 *    V1.3  2026-12-16  DHT11 驱动增强：读取阶段改用上拉输入（兼容外部上拉未焊），
 *                       新增 BUS_LOW 提示区分"总线被拉低"与"传感器无应答"
 ******************************************************************************/

#include "stm32f10x.h"
#include "uart_cmd.h"
#include "dht11.h"

/* ======================= 引脚与参数定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY_NUM             2U              /* 按键个数 */

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define LED_PORT            GPIOB
#define LED_R_PIN           GPIO_Pin_5
#define LED_G_PIN           GPIO_Pin_0
#define LED_B_PIN           GPIO_Pin_1

#define KEY_SCAN_MS         10U             /* 10ms 扫一次按键 */
#define KEY_DEBOUNCE        3U              /* 连续 3 次（30ms）采样一致才确认 */
#define BLINK_MS            200U            /* 每 200ms 翻转一次 = 亮、灭各 200ms */
#define BOOT_WAIT_MS        500U            /* 上电精确等待 500ms */
#define RX_IDLE_MS          30U             /* 串口空闲 30ms 认为一帧结束 */

/* ======================= 1ms 系统时基（SysTick 中断） ======================= */
/* 72MHz / 72000 = 1000Hz：每 72000 个内核时钟中断一次，即 1ms。
 * s_now 只在 SysTick 中断里累加，主循环只读。 */
static volatile uint32_t s_now = 0;

/* 初始化 SysTick：HCLK 不分频 + 1ms 重装 + 中断使能 + 启动 */
static void SysTick_Init_1ms(void)
{
    SysTick->LOAD = SystemCoreClock / 1000U - 1U;   /* 重装值 71999 */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
}

/* SysTick 中断服务函数：1ms 进一次，只做计时 */
void SysTick_Handler(void)
{
    s_now++;
}

/* 忙等 ms 个 SysTick 节拍；只能在 SysTick 已启动后的初始化阶段使用 */
static void Wait_Ms(uint32_t ms)
{
    uint32_t start = s_now;

    while ((uint32_t)(s_now - start) < ms)
    {
    }
}

/* ======================= GPIO 初始化 ======================= */
/* 一次配好：按键输入、蜂鸣器输出、LED 的 TIM3 复用引脚与重映射、相关时钟 */
static void GPIO_All_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC |
                           RCC_APB2Periph_AFIO, ENABLE);

    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE); /* 释放 PB5 */
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);     /* TIM3_CH2 挪到 PB5 */

    /* K1=PA0、K2=PC13：4.7K 下拉输入，按下接 3V3 */
    gpio.GPIO_Pin   = KEY1_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_PORT, &gpio);
    gpio.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* BEEP=PA8 推挽输出，上电先拉低静音 */
    gpio.GPIO_Pin  = BEEP_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(BEEP_PORT, &gpio);
    BEEP_OFF();

    /* LED=PB5/PB0/PB1 复用推挽，交给 TIM3 PWM 驱动 */
    gpio.GPIO_Pin  = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(LED_PORT, &gpio);
}

/* ======================= LED PWM 驱动（TIM3 CH2/3/4） ======================= */
#define PWM_TOP             255U            /* PWM 满量程 0~255 */

/* 初始化 TIM3：72MHz/72 = 1MHz 计数，ARR=255 -> PWM 约 3.9kHz，初始 CCR=256 灯全灭 */
static void LED_PWM_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    tb.TIM_Prescaler     = 71;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = PWM_TOP;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = PWM_TOP + 1U;              /* CCR=256 -> 恒高 -> 灯灭 */
    TIM_OC2Init(TIM3, &oc);                         /* PB5 -> R */
    TIM_OC3Init(TIM3, &oc);                         /* PB0 -> G */
    TIM_OC4Init(TIM3, &oc);                         /* PB1 -> B */

    TIM_Cmd(TIM3, ENABLE);
}

/* 写三路 PWM 比较值。共阳极：CCR 越大灯越暗；输入 0 = 灭，255 = 全亮 */
static void LED_Set(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP + 1U - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP + 1U - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP + 1U - b);
}

/* 三路全灭 */
static void LED_AllOff(void)
{
    LED_Set(0, 0, 0);
}

/* ======================= 闪烁状态机（1红 2绿 3蓝） ======================= */
#define COLOR_OFF           0U
#define COLOR_R             1U
#define COLOR_G             2U
#define COLOR_B             3U

static uint8_t  s_color      = COLOR_OFF;   /* 当前选中的颜色，COLOR_OFF = 没在闪 */
static uint8_t  s_blink_on   = 0;           /* 当前半周期是亮(1)还是灭(0) */
static uint32_t s_blink_last = 0;           /* 上一次翻转的 SysTick 时刻 */

/* 按"颜色编号 + 亮灭"输出到 LED；on=0 时全灭 */
static void LED_Show(uint8_t color, uint8_t on)
{
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;

    if (on != 0)
    {
        r = (uint8_t)((color == COLOR_R) ? 255U : 0U);
        g = (uint8_t)((color == COLOR_G) ? 255U : 0U);
        b = (uint8_t)((color == COLOR_B) ? 255U : 0U);
    }
    LED_Set(r, g, b);
}

/* 同一颜色再发一次 = 关闭；发别的颜色 = 立即切换过去 */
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
        LED_Show(s_color, s_blink_on);
    }
}

/* 主循环每个 1ms 节拍调用一次：到 200ms 就翻转亮灭 */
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
    s_blink_last += BLINK_MS;                   /* 沿固定时间轴推进，不累积误差 */
    s_blink_on    = (uint8_t)(!s_blink_on);
    LED_Show(s_color, s_blink_on);
}

/* ======================= 蜂鸣器 ======================= */
static uint8_t s_beep_run = 0;                  /* 1 = 正在响 */

/* 统一写蜂鸣器并同步状态变量（按键、串口指令、全部关闭都走这里） */
static void BEEP_Set(uint8_t on)
{
    s_beep_run = (uint8_t)((on != 0) ? 1U : 0U);
    if (s_beep_run != 0)
    {
        BEEP_ON();
    }
    else
    {
        BEEP_OFF();
    }
}

/* 开 / 关切换 */
static void BEEP_Toggle(void)
{
    BEEP_Set((uint8_t)(!s_beep_run));
}

/* ======================= 按键扫描 ======================= */
/* 每 10ms 采样一次：连续 KEY_DEBOUNCE 次读到同一电平才认为电平真的变了，
 * 只在"松开(0) -> 按下(1)"这一下执行动作，按住不放不会连发。
 * 板上按键 4.7K 下拉 + 按下接 3V3：松开读 0，按下读 1。 */
typedef struct
{
    GPIO_TypeDef *port;                 /* 按键端口 */
    uint16_t      pin;                  /* 按键引脚 */
    uint8_t       prev;                 /* 上一次采样值 */
    uint8_t       stable;               /* 已确认的稳定电平 */
    uint8_t       cnt;                  /* 连续相同采样次数 */
    void        (*on_press)(void);      /* 确认按下时执行的动作 */
} Key_t;

/* K1：红灯闪烁开关 */
static void Key1_OnPress(void)
{
    Blink_Toggle(COLOR_R);
}

/* K2：蜂鸣器开关 */
static void Key2_OnPress(void)
{
    BEEP_Toggle();
}

static Key_t s_keys[KEY_NUM] =
{
    { KEY1_PORT, KEY1_PIN, 0, 0, 0, Key1_OnPress },
    { KEY2_PORT, KEY2_PIN, 0, 0, 0, Key2_OnPress }
};

/* 上电时用当前电平做初始值，避免上电瞬间误触发一次 */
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
        if ((level == 1) && (k->on_press != 0))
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
static uint32_t  s_rx_last   = 0;       /* 最近一次收到字节的时刻 */
static uint8_t   s_frame_any = 0;       /* 1 = 当前帧已收到字节，等空闲结束 */

/* 初始化 USART1：115200 8N1，只开接收中断（RXNE） */
static void UART_Init_115200(void)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;                   /* TX：复用推挽 */
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;                   /* RX：浮空输入 */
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

/* USART1 中断：只负责把收到的字节塞进环形缓冲，解析交给主循环。
 * 这里不做回发，避免和主循环发送抢 DR 寄存器。 */
void USART1_IRQHandler(void)
{
    /* 溢出错误(ORE)：上一字节还没被取走又来了新字节。
     * 读 SR 后再读 DR 即可清除 ORE，丢弃这个字节并返回。 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);
        return;
    }

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART1);    /* 读 DR 自动清 RXNE */

        (void)RingBuf_Put(&s_rx, ch);   /* 缓冲满时内部丢弃新字节并计数 */
    }
}

/* 阻塞发送一个字节：等发送数据寄存器空（TXE）再写入 DR */
static void UART_PutC(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == 0)
    {
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

/* 发送以 '\0' 结尾的字符串 */
static void UART_Puts(const char *s)
{
    while (*s != '\0')
    {
        UART_PutC(*s);
        s++;
    }
}

/* 发送无符号十进制整数（逐位取出，再逆序发送） */
static void UART_PutU(uint32_t v)
{
    char    buf[12];
    uint8_t i = 0;

    if (v == 0U)
    {
        UART_PutC('0');
        return;
    }
    while ((v > 0U) && (i < 10U))
    {
        buf[i] = (char)('0' + (v % 10U));
        i++;
        v /= 10U;
    }
    while (i > 0U)
    {
        i--;
        UART_PutC(buf[i]);
    }
}

/* ======================= DHT11 温湿度显示（DATA=PE6） ======================= */
#define DHT11_PERIOD_MS     2000U       /* 采样周期：DHT11 两次读取至少间隔 2s */
#define DHT11_FIRST_MS      2000U       /* 上电后至少等 2s 再读第一次 */

static Dht11_Data_t s_th;                   /* 最近一次成功读到的数据 */
static uint8_t  s_th_result = 0xFFU;        /* 最近一次读取结果：0xFF = 还没读过 */
static uint32_t s_th_next   = DHT11_FIRST_MS; /* 下一次允许读取的 s_now 时刻 */

/* 把最近一次读取结果打印到串口（一行一条，串口助手直接可读） */
static void DHT11_PrintResult(void)
{
    switch (s_th_result)
    {
    case DHT11_OK:
        UART_Puts("DHT11: TEMP=");
        if (s_th.temp_neg != 0U)
        {
            UART_PutC('-');
        }
        UART_PutU((uint32_t)s_th.temp_int);
        UART_PutC('.');
        UART_PutU((uint32_t)s_th.temp_dec);
        UART_Puts("C HUMI=");
        UART_PutU((uint32_t)s_th.humi_int);
        UART_PutC('.');
        UART_PutU((uint32_t)s_th.humi_dec);
        UART_Puts("%RH\r\n");
        break;

    case DHT11_ERR_NO_RESP:
        UART_Puts("DHT11: ERR NO_RESPONSE\r\n");
        break;

    case DHT11_ERR_TIMEOUT:
        UART_Puts("DHT11: ERR TIMEOUT\r\n");
        break;

    case DHT11_ERR_CHECKSUM:
        UART_Puts("DHT11: ERR CHECKSUM\r\n");
        break;

    case DHT11_ERR_BUS_LOW:
        UART_Puts("DHT11: ERR BUS_LOW\r\n");
        break;

    default:
        UART_Puts("DHT11: NOT READ YET\r\n");
        break;
    }
}

/* 读一次并立刻打印结果（定时轮询和手动指令共用） */
static void DHT11_Sample(void)
{
    s_th_result = Dht11_Read(&s_th);
    DHT11_PrintResult();
}

/* 主循环随时调用：距上次读取满 DHT11_PERIOD_MS 就自动读一次并打印；
 * 读一次阻塞约 25ms（20ms 起始信号 + 约 5ms 数据），SysTick 中断不受影响 */
static void DHT11_Poll(void)
{
    if ((int32_t)(s_now - s_th_next) < 0)
    {
        return;
    }
    s_th_next = s_now + DHT11_PERIOD_MS;
    DHT11_Sample();
}

/* 串口指令 5 / dht / th：手动查询温湿度。
 * 距上次读取不足 2s 时直接打印上次缓存的结果，避免读得太密导致传感器不应答。 */
static void CMD_ExecDht(void)
{
    if ((int32_t)(s_now - s_th_next) >= 0)
    {
        s_th_next = s_now + DHT11_PERIOD_MS;
        DHT11_Sample();
    }
    else
    {
        DHT11_PrintResult();
    }
}

/* ======================= 串口指令处理 ======================= */
/* 指令编号：作为 switch 的标签，具体字符串匹配交给别名表 */
typedef enum
{
    CMD_UNKNOWN = 0,
    CMD_RED,
    CMD_GREEN,
    CMD_BLUE,
    CMD_BEEP,
    CMD_DHT,
    CMD_ALL_OFF,
    CMD_HELP
} CmdId_t;

/* 指令别名表：同一功能的所有写法集中在这里，新增别名只改这张表 */
static const CmdAlias_t CMD_ALIAS[] =
{
    { "1",     (uint8_t)CMD_RED     },
    { "r",     (uint8_t)CMD_RED     },
    { "red",   (uint8_t)CMD_RED     },
    { "2",     (uint8_t)CMD_GREEN   },
    { "g",     (uint8_t)CMD_GREEN   },
    { "green", (uint8_t)CMD_GREEN   },
    { "3",     (uint8_t)CMD_BLUE    },
    { "b",     (uint8_t)CMD_BLUE    },
    { "blue",  (uint8_t)CMD_BLUE    },
    { "4",     (uint8_t)CMD_BEEP    },
    { "beep",  (uint8_t)CMD_BEEP    },
    { "5",     (uint8_t)CMD_DHT     },
    { "dht",   (uint8_t)CMD_DHT     },
    { "th",    (uint8_t)CMD_DHT     },
    { "0",     (uint8_t)CMD_ALL_OFF },
    { "off",   (uint8_t)CMD_ALL_OFF },
    { "all",   (uint8_t)CMD_ALL_OFF },
    { "?",     (uint8_t)CMD_HELP    },
    { "help",  (uint8_t)CMD_HELP    }
};
#define CMD_ALIAS_NUM   ((uint8_t)(sizeof(CMD_ALIAS) / sizeof(CMD_ALIAS[0])))

/* 切换某个颜色并回报状态：红/绿/蓝三个分支共用 */
static void CMD_ExecBlink(uint8_t color, const char *on_msg, const char *off_msg)
{
    Blink_Toggle(color);
    UART_Puts((s_color == color) ? on_msg : off_msg);
}

/* 全部关闭：灯和蜂鸣器一起关 */
static void CMD_ExecAllOff(void)
{
    s_color = COLOR_OFF;
    LED_AllOff();
    BEEP_Set(0);
    UART_Puts("ALL:OFF\r\n");
}

/* 执行一条已规范化的指令（小写、无首尾空白、非空） */
static void CMD_Exec(const char *cmd)
{
    uint8_t id = Cmd_Lookup(CMD_ALIAS, CMD_ALIAS_NUM, cmd, (uint8_t)CMD_UNKNOWN);

    switch (id)
    {
    case CMD_RED:
        CMD_ExecBlink(COLOR_R, "RED:ON\r\n", "RED:OFF\r\n");
        break;
    case CMD_GREEN:
        CMD_ExecBlink(COLOR_G, "GREEN:ON\r\n", "GREEN:OFF\r\n");
        break;
    case CMD_BLUE:
        CMD_ExecBlink(COLOR_B, "BLUE:ON\r\n", "BLUE:OFF\r\n");
        break;
    case CMD_BEEP:
        BEEP_Toggle();
        UART_Puts((s_beep_run != 0) ? "BEEP:ON\r\n" : "BEEP:OFF\r\n");
        break;
    case CMD_DHT:
        CMD_ExecDht();
        break;
    case CMD_ALL_OFF:
        CMD_ExecAllOff();
        break;
    case CMD_HELP:
        UART_Puts("1=RED 2=GREEN 3=BLUE 4=BEEP 5=DHT 0=OFF\r\n");
        break;
    default:
        UART_Puts("ERR:UNKNOWN\r\n");
        break;
    }
}

/* 主循环反复调用：从环形缓冲取字节拼成一行；
 * 连续 RX_IDLE_MS 没有新字节就结束当前帧并执行指令。 */
static void CMD_Poll(void)
{
    uint8_t c;
    uint8_t result;

    while (RingBuf_Get(&s_rx, &c) != 0)
    {
        s_rx_last   = s_now;
        s_frame_any = 1;

        if ((c == '\r') || (c == '\n'))
        {
            continue;                       /* 回车 / 换行只当分隔符 */
        }
        LineAsm_Put(&s_line, (char)c);
    }

    if ((s_frame_any != 0) && ((uint32_t)(s_now - s_rx_last) >= RX_IDLE_MS))
    {
        s_frame_any = 0;
        result = LineAsm_End(&s_line);
        if (result == LINE_OK)
        {
            CMD_Exec(s_line.buf);
        }
        else if (result == LINE_OVERFLOW)
        {
            UART_Puts("ERR:TOO_LONG\r\n");
        }
    }
}

/* ======================= 主函数 ======================= */
int main(void)
{
    uint32_t last_ms;

    GPIO_All_Init();
    LED_PWM_Init();
    Dht11_Init();
    SysTick_Init_1ms();
    LED_AllOff();
    BEEP_OFF();
    Key_State_Init();
    RingBuf_Init(&s_rx);
    LineAsm_Init(&s_line);
    UART_Init_115200();

    /* 上电等 500ms 再发 Ready：等满 500 个 SysTick 中断，不用软件 delay */
    Wait_Ms(BOOT_WAIT_MS);
    UART_Puts("Ready.\r\n");

    last_ms = s_now;

    while (1)
    {
        uint32_t now = s_now;

        CMD_Poll();                         /* 串口指令随时处理 */
        DHT11_Poll();                       /* 每 2s 自动读一次温湿度并打印 */

        if (now != last_ms)                 /* 每个 1ms 节拍处理一次 */
        {
            last_ms = now;

            if ((now % KEY_SCAN_MS) == 0U)  /* 每 10ms 扫一次按键 */
            {
                Key_Scan();
            }

            Blink_Tick();                   /* 200ms 闪烁推进 */
        }
    }
}
