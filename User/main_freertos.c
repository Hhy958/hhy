/******************************************************************************
 * 文件名 : main_freertos.c
 * 模块   : 五个任务全部交给 FreeRTOS V9.0.0 管理（STM32F103VET6 野火指南者）
 *
 * 任务划分 :
 *   Task_Key    (优先级 2)  K1(PA0)=红灯闪烁开关、K2(PC13)=蜂鸣器开关
 *                           每 10ms 扫描一次，连续 30ms 一致才确认；按下后通过队列
 *                           通知 Task_Led / Task_Buzzer
 *   Task_Led    (优先级 2)  红/绿/蓝 LED 状态机（TIM3 PWM 共阳极），200ms 翻转一次；
 *                           通过队列接收切换命令，可同时响应按键与串口
 *   Task_Buzzer (优先级 2)  蜂鸣器 PA8 开关；通过队列接收切换/关闭命令
 *   Task_Serial (优先级 3)  USART1 115200 8N1：接收中断把字节放进环形缓冲，
 *                           本任务每 5ms 取出并组装一行（30ms 空闲成帧），解析指令后
 *                           用队列分发给 LED / 蜂鸣器 / DHT11 任务
 *   Task_Dht11  (优先级 4，最高) 每 2s 读一次 DHT11（PE6 单总线 + TIM4 微秒时基），
 *                           读位宽是 us 级时序、不能被其他任务抢占，读完即阻塞让出 CPU；
 *                           经串口打印 TEMP / HUMI；串口指令 5/dht/th 可立即查询
 *
 * 时间管理 :
 *   所有延时 / 超时均使用 FreeRTOS 节拍（SysTick 1ms）：
 *   vTaskDelay、xTaskGetTickCount、队列阻塞超时；不再使用空循环 delay。
 *
 * 串口指令（与原裸机版一致） :
 *   1/r/red  红 200ms 闪烁开关       2/g/green  绿 200ms 闪烁开关
 *   3/b/blue 蓝 200ms 闪烁开关       4/beep     蜂鸣器开关
 *   5/dht/th 立即查询温湿度          0/off/all  全部关闭
 *   ?/help   打印指令表
 *
 * 硬件引脚（依据《野火_指南者原理图_2020-05-06》） :
 *   LED   : PB5=TIM3_CH2(部分重映射)红、PB0=TIM3_CH3 绿、PB1=TIM3_CH4 蓝（共阳极，低有效）
 *   BEEP  : PA8 高电平响
 *   KEY   : K1=PA0、K2=PC13，4.7K 下拉，按下读 1
 *   DHT11 : U16 接口 VDD=3V3、DATA=PE6（4.7K 上拉）、GND
 *   USART1: PA9=TX、PA10=RX，经 CH340 连 PC
 *
 * 版本记录 :
 *   V1.0  2026-12-17  把原裸机版 5 个功能移植为 5 个 FreeRTOS 任务，
 *                     使用队列 + 互斥锁进行任务间通信与串口发送保护
 ******************************************************************************/
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "uart_cmd.h"
#include "dht11.h"

/* ======================= 引脚与参数定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY_NUM             2U

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8
#define BEEP_ON()           GPIO_SetBits(BEEP_PORT, BEEP_PIN)
#define BEEP_OFF()          GPIO_ResetBits(BEEP_PORT, BEEP_PIN)

#define LED_PORT            GPIOB
#define LED_R_PIN           GPIO_Pin_5
#define LED_G_PIN           GPIO_Pin_0
#define LED_B_PIN           GPIO_Pin_1

#define KEY_SCAN_MS         10U         /* 按键任务每 10ms 扫一次 */
#define KEY_DEBOUNCE        3U          /* 连续 3 次采样一致（30ms）才确认 */
#define BLINK_MS            200U        /* LED 每 200ms 翻转一次 */
#define RX_IDLE_MS          30U         /* 串口空闲 30ms 认为一帧结束 */

#define DHT11_PERIOD_MS     2000U       /* DHT11 两次读取至少间隔 2s */
#define DHT11_FIRST_MS      2000U       /* 上电后等 2s 再读第一次 */

/* 任务优先级（0=空闲任务，最大 configMAX_PRIORITIES-1 = 4）
 * DHT11 单总线读位宽是 us 级时序，读的 ~5ms 内不能被别的任务抢占，
 * 所以 Task_Dht11 给最高优先级 4；它读完就阻塞等 2s，其余任务照常运行。 */
#define PRIO_SERIAL         3U
#define PRIO_KEY            2U
#define PRIO_LED            2U
#define PRIO_BEEP           2U
#define PRIO_DHT            4U

/* 任务栈大小（单位：字 = 4 字节） */
#define STACK_SERIAL        256U
#define STACK_KEY           128U
#define STACK_LED           128U
#define STACK_BEEP          128U
#define STACK_DHT           192U

/* LED 颜色编号 */
#define COLOR_OFF           0U
#define COLOR_R             1U
#define COLOR_G             2U
#define COLOR_B             3U

/* 蜂鸣器动作 */
#define BEEP_ACT_OFF        0U
#define BEEP_ACT_TOGGLE     1U

/* ======================= 任务间通信对象 ======================= */
typedef struct
{
    uint8_t color;                      /* COLOR_OFF / COLOR_R / COLOR_G / COLOR_B */
    uint8_t ack;                        /* 1 = 执行后串口回状态，0 = 不打印（按键触发） */
} LedMsg_t;

typedef struct
{
    uint8_t action;                     /* BEEP_ACT_OFF / BEEP_ACT_TOGGLE */
    uint8_t ack;                        /* 1 = 执行后串口回状态，0 = 不打印（按键触发） */
} BeepMsg_t;

static QueueHandle_t     s_led_q;       /* 发给 Task_Led 的命令队列 */
static QueueHandle_t     s_beep_q;      /* 发给 Task_Buzzer 的命令队列 */
static QueueHandle_t     s_dht_q;       /* 发给 Task_Dht11 的手动查询请求队列 */
static SemaphoreHandle_t s_uart_mutex;  /* 串口发送互斥锁（多个任务都要打印） */

static RingBuf_t         s_rx;          /* 串口接收环形缓冲：USART1 中断写，串口任务读 */
static LineAsm_t         s_line;        /* 行组装：把字节拼成一条指令 */

/* ======================= 延时辅助 ======================= */
/* 把毫秒换算成 FreeRTOS 节拍（configTICK_RATE_HZ = 1000，1 节拍 = 1ms）。
 * 这里包装一层是为了兼容不同节拍频率，也避免直接依赖 pdMS_TO_TICKS 的宏细节。 */
static TickType_t Ms_To_Ticks(uint32_t ms)
{
    return (TickType_t)(ms / portTICK_PERIOD_MS);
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
    GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);     /* TIM3_CH2 -> PB5 */

    /* K1=PA0、K2=PC13：4.7K 下拉输入，按下接 3V3 读到 1 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_IPD;
    gpio.GPIO_Pin   = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &gpio);
    gpio.GPIO_Pin   = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &gpio);

    /* BEEP=PA8 推挽输出，上电先静音 */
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
#define PWM_TOP 255U

static void LED_PWM_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    tb.TIM_Prescaler     = 71;          /* 72MHz/72 = 1MHz */
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    tb.TIM_Period        = PWM_TOP;     /* PWM 约 3.9kHz */
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);

    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = PWM_TOP + 1U;  /* CCR=256 -> 恒高 -> 共阳极灯灭 */
    TIM_OC2Init(TIM3, &oc);             /* PB5 -> 红 */
    TIM_OC3Init(TIM3, &oc);             /* PB0 -> 绿 */
    TIM_OC4Init(TIM3, &oc);             /* PB1 -> 蓝 */

    TIM_Cmd(TIM3, ENABLE);
}

/* 写三路 PWM 比较值：共阳极，CCR 越大越暗；0=灭，255=全亮 */
static void LED_Set(uint8_t r, uint8_t g, uint8_t b)
{
    TIM3->CCR2 = (uint16_t)(PWM_TOP + 1U - r);
    TIM3->CCR3 = (uint16_t)(PWM_TOP + 1U - g);
    TIM3->CCR4 = (uint16_t)(PWM_TOP + 1U - b);
}

static void LED_AllOff(void)
{
    LED_Set(0U, 0U, 0U);
}

/* on=0 全灭；on=1 只点亮指定颜色 */
static void LED_Show(uint8_t color, uint8_t on)
{
    uint8_t r = 0U;
    uint8_t g = 0U;
    uint8_t b = 0U;

    if (on != 0U)
    {
        r = (uint8_t)((color == COLOR_R) ? 255U : 0U);
        g = (uint8_t)((color == COLOR_G) ? 255U : 0U);
        b = (uint8_t)((color == COLOR_B) ? 255U : 0U);
    }
    LED_Set(r, g, b);
}

/* ======================= 串口驱动（USART1: PA9=TX / PA10=RX，115200 8N1） ======================= */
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

    /* 中断优先级分组已设为 NVIC_PriorityGroup_4：抢占优先级 6（数值 >=5，
     * 属于 FreeRTOS 可管理范围；本中断只写环形缓冲，不调用 FreeRTOS API） */
    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority        = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

/* USART1 接收中断：只把字节放进环形缓冲，解析交给 Task_Serial。
 * 单生产者（中断）单消费者（任务），head/tail 由各自一方修改，无需关中断。 */
void USART1_IRQHandler(void)
{
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART1);            /* 先读 SR 再读 DR 清 ORE */
        return;
    }

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)USART_ReceiveData(USART1);
        (void)RingBuf_Put(&s_rx, ch);
    }
}

/* 阻塞发送一个字节：等 TXE 再写 DR（调用者已持有串口互斥锁） */
static void UART_PutCRaw(char c)
{
    while ((USART1->SR & USART_FLAG_TXE) == 0)
    {
    }
    USART1->DR = (uint16_t)(uint8_t)c;
}

static void UART_PutsRaw(const char *s)
{
    while (*s != '\0')
    {
        UART_PutCRaw(*s);
        s++;
    }
}

/* 发送无符号十进制整数（调用者已持有串口互斥锁） */
static void UART_PutURaw(uint32_t v)
{
    char    buf[12];
    uint8_t i = 0U;

    if (v == 0U)
    {
        UART_PutCRaw('0');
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
        UART_PutCRaw(buf[i]);
    }
}

/* 获取 / 释放串口发送互斥锁（等待最长 200ms，避免任务一直卡死） */
static uint8_t Uart_Lock(void)
{
    return (uint8_t)((xSemaphoreTake(s_uart_mutex, Ms_To_Ticks(200U)) == pdTRUE) ? 1U : 0U);
}

static void Uart_Unlock(void)
{
    (void)xSemaphoreGive(s_uart_mutex);
}

/* 发送一个完整字符串（自身加锁，供单段文本使用） */
static void UART_SendStr(const char *s)
{
    if (Uart_Lock() != 0U)
    {
        UART_PutsRaw(s);
        Uart_Unlock();
    }
}

/* ======================= Task_Led：LED 闪烁状态机 ======================= */
static void LED_PrintState(uint8_t color, uint8_t on)
{
    const char *name = "?";

    if (color == COLOR_R)
    {
        name = "RED";
    }
    else if (color == COLOR_G)
    {
        name = "GREEN";
    }
    else if (color == COLOR_B)
    {
        name = "BLUE";
    }

    if (Uart_Lock() != 0U)
    {
        UART_PutsRaw(name);
        UART_PutsRaw((on != 0U) ? ":ON\r\n" : ":OFF\r\n");
        Uart_Unlock();
    }
}

/* 同一颜色再发一次 = 关闭；发别的颜色 = 立即切换过去；
 * 发 COLOR_OFF = 立即全灭。闪烁由 200ms 节拍翻转实现。 */
static void Task_Led(void *pvParameters)
{
    LedMsg_t msg;
    uint8_t  color = COLOR_OFF;
    uint8_t  blink_on = 0U;
    TickType_t last = xTaskGetTickCount();
    TickType_t period = Ms_To_Ticks(BLINK_MS);

    (void)pvParameters;

    for (;;)
    {
        /* 最多等 2ms 接收命令，顺便获得较细的闪烁翻转时间分辨率 */
        if (xQueueReceive(s_led_q, &msg, Ms_To_Ticks(2U)) == pdTRUE)
        {
            if (msg.color == COLOR_OFF)
            {
                color = COLOR_OFF;
                LED_AllOff();
            }
            else if (color == msg.color)
            {
                color = COLOR_OFF;
                LED_AllOff();
                if (msg.ack != 0U)
                {
                    LED_PrintState(msg.color, 0U);
                }
            }
            else
            {
                color      = msg.color;
                blink_on   = 1U;
                last       = xTaskGetTickCount();
                LED_Show(color, blink_on);
                if (msg.ack != 0U)
                {
                    LED_PrintState(color, 1U);
                }
            }
        }

        if ((color != COLOR_OFF) &&
            ((TickType_t)(xTaskGetTickCount() - last) >= period))
        {
            last += period;
            blink_on = (uint8_t)(!blink_on);
            LED_Show(color, blink_on);
        }
    }
}

/* ======================= Task_Buzzer：蜂鸣器开关 ======================= */
static void BEEP_PrintState(uint8_t on)
{
    if (Uart_Lock() != 0U)
    {
        UART_PutsRaw((on != 0U) ? "BEEP:ON\r\n" : "BEEP:OFF\r\n");
        Uart_Unlock();
    }
}

static void Task_Buzzer(void *pvParameters)
{
    BeepMsg_t msg;
    uint8_t   on = 0U;

    (void)pvParameters;

    BEEP_OFF();

    for (;;)
    {
        if (xQueueReceive(s_beep_q, &msg, portMAX_DELAY) == pdTRUE)
        {
            if (msg.action == BEEP_ACT_OFF)
            {
                on = 0U;
            }
            else
            {
                on = (uint8_t)(!on);
            }

            if (on != 0U)
            {
                BEEP_ON();
            }
            else
            {
                BEEP_OFF();
            }

            if (msg.ack != 0U)
            {
                BEEP_PrintState(on);
            }
        }
    }
}

/* ======================= Task_Key：K1/K2 按键扫描 ======================= */
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
    uint8_t       prev;                 /* 上一次采样值 */
    uint8_t       stable;               /* 已确认的稳定电平 */
    uint8_t       cnt;                  /* 连续相同采样次数 */
    uint8_t       action;               /* 按下后的动作编号 */
} Key_t;

#define KEY_ACT_LED_RED     1U          /* K1：红灯闪烁开关 */
#define KEY_ACT_BEEP        2U          /* K2：蜂鸣器开关 */

static Key_t s_keys[KEY_NUM] =
{
    { KEY1_PORT, KEY1_PIN, 0U, 0U, 0U, KEY_ACT_LED_RED },
    { KEY2_PORT, KEY2_PIN, 0U, 0U, 0U, KEY_ACT_BEEP }
};

/* 上电用当前电平做初始值，避免上电瞬间误触发一次 */
static void Key_State_Init(void)
{
    uint8_t i;

    for (i = 0U; i < KEY_NUM; i++)
    {
        s_keys[i].stable = (uint8_t)GPIO_ReadInputDataBit(s_keys[i].port, s_keys[i].pin);
        s_keys[i].prev   = s_keys[i].stable;
        s_keys[i].cnt    = 0U;
    }
}

/* 按键确认按下：通过队列通知对应任务（不在这里直接操作硬件） */
static void Key_OnPress(uint8_t action)
{
    if (action == KEY_ACT_LED_RED)
    {
        LedMsg_t msg;
        msg.color = COLOR_R;
        msg.ack   = 0U;
        (void)xQueueSend(s_led_q, &msg, Ms_To_Ticks(10U));
    }
    else if (action == KEY_ACT_BEEP)
    {
        BeepMsg_t msg;
        msg.action = BEEP_ACT_TOGGLE;
        msg.ack    = 0U;
        (void)xQueueSend(s_beep_q, &msg, Ms_To_Ticks(10U));
    }
}

/* 每 10ms 扫描两个按键：连续 3 次（30ms）采样一致才确认电平变化，
 * 只在松开(0)->按下(1)这一下执行动作，按住不放不会连发。 */
static void Task_Key(void *pvParameters)
{
    uint8_t i;
    uint8_t level;
    TickType_t last_wakeup = xTaskGetTickCount();

    (void)pvParameters;

    Key_State_Init();

    for (;;)
    {
        vTaskDelayUntil(&last_wakeup, Ms_To_Ticks(KEY_SCAN_MS));

        for (i = 0U; i < KEY_NUM; i++)
        {
            level = (uint8_t)GPIO_ReadInputDataBit(s_keys[i].port, s_keys[i].pin);

            if (level != s_keys[i].prev)
            {
                s_keys[i].prev = level;
                s_keys[i].cnt  = 0U;
            }
            else if (s_keys[i].cnt < KEY_DEBOUNCE)
            {
                s_keys[i].cnt++;
            }

            if ((s_keys[i].cnt >= KEY_DEBOUNCE) && (s_keys[i].stable != level))
            {
                s_keys[i].stable = level;
                if (level == 1U)
                {
                    Key_OnPress(s_keys[i].action);
                }
            }
        }
    }
}

/* ======================= DHT11 打印（供 Task_Dht11 调用） ======================= */
static void DHT11_PrintResult(uint8_t result, const Dht11_Data_t *d)
{
    if (Uart_Lock() == 0U)
    {
        return;
    }

    switch (result)
    {
    case DHT11_OK:
        UART_PutsRaw("DHT11: TEMP=");
        if (d->temp_neg != 0U)
        {
            UART_PutCRaw('-');
        }
        UART_PutURaw((uint32_t)d->temp_int);
        UART_PutCRaw('.');
        UART_PutURaw((uint32_t)d->temp_dec);
        UART_PutsRaw("C HUMI=");
        UART_PutURaw((uint32_t)d->humi_int);
        UART_PutCRaw('.');
        UART_PutURaw((uint32_t)d->humi_dec);
        UART_PutsRaw("%RH\r\n");
        break;

    case DHT11_ERR_NO_RESP:
        UART_PutsRaw("DHT11: ERR NO_RESPONSE\r\n");
        break;

    case DHT11_ERR_TIMEOUT:
        UART_PutsRaw("DHT11: ERR TIMEOUT\r\n");
        break;

    case DHT11_ERR_CHECKSUM:
        UART_PutsRaw("DHT11: ERR CHECKSUM\r\n");
        break;

    case DHT11_ERR_BUS_LOW:
        UART_PutsRaw("DHT11: ERR BUS_LOW\r\n");
        break;

    default:
        UART_PutsRaw("DHT11: NOT READ YET\r\n");
        break;
    }

    Uart_Unlock();
}

/* ======================= Task_Dht11：周期采集 + 手动查询 ======================= */
static uint8_t      s_dht_result = 0xFFU;   /* 0xFF = 还没读过 */
static Dht11_Data_t s_dht_data;

static void DHT11_SampleAndPrint(void)
{
    s_dht_result = Dht11_Read(&s_dht_data);
    DHT11_PrintResult(s_dht_result, &s_dht_data);
}

/* 每 2s 自动读一次并打印；同时等待手动查询请求（队列）：
 *   - 距上次读取满 2s：立即重新读一次并打印
 *   - 不足 2s：直接打印缓存的上次结果（DHT11 两次读取至少要间隔 2s） */
static void Task_Dht11(void *pvParameters)
{
    TickType_t next;
    TickType_t now;
    TickType_t period = Ms_To_Ticks(DHT11_PERIOD_MS);
    int32_t    remain;
    uint8_t    req;

    (void)pvParameters;

    next = xTaskGetTickCount() + Ms_To_Ticks(DHT11_FIRST_MS);

    for (;;)
    {
        now = xTaskGetTickCount();
        if ((int32_t)(now - next) >= 0)
        {
            next = now + period;
            DHT11_SampleAndPrint();
            continue;
        }

        remain = (int32_t)(next - now);
        if (xQueueReceive(s_dht_q, &req, (TickType_t)remain) == pdTRUE)
        {
            now = xTaskGetTickCount();
            if ((int32_t)(now - next) >= 0)
            {
                next = now + period;
                DHT11_SampleAndPrint();
            }
            else
            {
                /* 距上次读取不足 2s：打印缓存结果，避免读太密传感器不应答 */
                DHT11_PrintResult(s_dht_result, &s_dht_data);
            }
        }
    }
}

/* ======================= Task_Serial：指令接收 / 解析 / 分发 ======================= */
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
#define CMD_ALIAS_NUM ((uint8_t)(sizeof(CMD_ALIAS) / sizeof(CMD_ALIAS[0])))

static void CMD_SendLed(uint8_t color, uint8_t ack)
{
    LedMsg_t msg;
    msg.color = color;
    msg.ack   = ack;
    (void)xQueueSend(s_led_q, &msg, Ms_To_Ticks(20U));
}

static void CMD_SendBeep(uint8_t action, uint8_t ack)
{
    BeepMsg_t msg;
    msg.action = action;
    msg.ack    = ack;
    (void)xQueueSend(s_beep_q, &msg, Ms_To_Ticks(20U));
}

/* 执行一条已规范化的指令（小写、无首尾空白、非空）：
 * LED / 蜂鸣器 / DHT11 的实际动作由各自任务完成，本任务只负责分发。 */
static void CMD_Exec(const char *cmd)
{
    uint8_t id = Cmd_Lookup(CMD_ALIAS, CMD_ALIAS_NUM, cmd, (uint8_t)CMD_UNKNOWN);
    uint8_t tok;

    switch (id)
    {
    case CMD_RED:
        CMD_SendLed(COLOR_R, 1U);
        break;
    case CMD_GREEN:
        CMD_SendLed(COLOR_G, 1U);
        break;
    case CMD_BLUE:
        CMD_SendLed(COLOR_B, 1U);
        break;
    case CMD_BEEP:
        CMD_SendBeep(BEEP_ACT_TOGGLE, 1U);
        break;
    case CMD_DHT:
        tok = 1U;
        (void)xQueueSend(s_dht_q, &tok, Ms_To_Ticks(20U));
        break;
    case CMD_ALL_OFF:
        CMD_SendLed(COLOR_OFF, 0U);
        CMD_SendBeep(BEEP_ACT_OFF, 0U);
        UART_SendStr("ALL:OFF\r\n");
        break;
    case CMD_HELP:
        UART_SendStr("1=RED 2=GREEN 3=BLUE 4=BEEP 5=DHT 0=OFF\r\n");
        break;
    default:
        UART_SendStr("ERR:UNKNOWN\r\n");
        break;
    }
}

/* 每 5ms 从环形缓冲取字节拼行；连续 30ms 没有新字节就确认一帧结束并执行 */
static void Task_Serial(void *pvParameters)
{
    uint8_t  c;
    uint8_t  result;
    uint8_t  frame_any = 0U;
    TickType_t rx_last = 0;

    (void)pvParameters;

    UART_SendStr("Ready. FreeRTOS\r\n");

    for (;;)
    {
        while (RingBuf_Get(&s_rx, &c) != 0U)
        {
            rx_last   = xTaskGetTickCount();
            frame_any = 1U;

            if ((c == '\r') || (c == '\n'))
            {
                continue;                   /* 回车 / 换行只当分隔符 */
            }
            LineAsm_Put(&s_line, (char)c);
        }

        if ((frame_any != 0U) &&
            ((TickType_t)(xTaskGetTickCount() - rx_last) >= Ms_To_Ticks(RX_IDLE_MS)))
        {
            frame_any = 0U;
            result = LineAsm_End(&s_line);
            if (result == LINE_OK)
            {
                CMD_Exec(s_line.buf);
            }
            else if (result == LINE_OVERFLOW)
            {
                UART_SendStr("ERR:TOO_LONG\r\n");
            }
        }

        vTaskDelay(Ms_To_Ticks(5U));
    }
}

/* ======================= 主函数 ======================= */
int main(void)
{
    /* FreeRTOS 要求所有中断用抢占优先级分组（4 位全作抢占优先级） */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    GPIO_All_Init();
    LED_PWM_Init();
    Dht11_Init();

    RingBuf_Init(&s_rx);
    LineAsm_Init(&s_line);

    s_led_q      = xQueueCreate(4, sizeof(LedMsg_t));
    s_beep_q     = xQueueCreate(4, sizeof(BeepMsg_t));
    s_dht_q      = xQueueCreate(2, sizeof(uint8_t));
    s_uart_mutex = xSemaphoreCreateMutex();

    if ((s_led_q == NULL) || (s_beep_q == NULL) ||
        (s_dht_q == NULL) || (s_uart_mutex == NULL))
    {
        for (;;)                        /* 内存不足：停在原地便于排查 */
        {
        }
    }

    UART_Init_115200();

    (void)xTaskCreate(Task_Serial, "SERIAL", STACK_SERIAL, NULL, PRIO_SERIAL, NULL);
    (void)xTaskCreate(Task_Key,    "KEY",    STACK_KEY,    NULL, PRIO_KEY,    NULL);
    (void)xTaskCreate(Task_Led,    "LED",    STACK_LED,    NULL, PRIO_LED,    NULL);
    (void)xTaskCreate(Task_Buzzer, "BEEP",   STACK_BEEP,   NULL, PRIO_BEEP,   NULL);
    (void)xTaskCreate(Task_Dht11,  "DHT11",  STACK_DHT,    NULL, PRIO_DHT,    NULL);

    vTaskStartScheduler();              /* 启动调度器，正常情况下不会返回 */

    for (;;)
    {
    }
}
