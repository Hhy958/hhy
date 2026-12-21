/******************************************************************************
 * 文件名 : main_freertos.c
 * 模块   : 五个任务全部交给 FreeRTOS V9.0.0 管理（STM32F103VET6 野火指南者）
 *
 * 任务划分 :
 *   Task_Key    (优先级 2)  K1(PA0)=切换屏幕 P1/P2、K2(PC13)=蜂鸣器开关
 *                           每 10ms 扫描一次，连续 30ms 一致才确认；按下后通过队列/标志
 *                           通知 Task_Led / Task_Buzzer / Task_Gui
 *   Task_Led    (优先级 2)  红/绿/蓝 LED 状态机（TIM3 PWM 共阳极），200ms 翻转一次；
 *                           通过队列接收切换命令，可同时响应按键与串口
 *   Task_Buzzer (优先级 2)  蜂鸣器 PA8 开关（TIM1_CH1 输出 2.7kHz PWM，兼容有源/无源）；
 *                           通过队列接收切换/关闭命令
 *   Task_Serial (优先级 3)  USART1 115200 8N1：接收中断把字节放进环形缓冲，
 *                           本任务每 5ms 取出并组装一行（30ms 空闲成帧），解析指令后
 *                           用队列分发给 LED / 蜂鸣器 / DHT11 任务；每秒上报运行状态
 *   Task_Dht11  (优先级 4，最高) 每 2s 读一次 DHT11（PE6 单总线 + TIM4 微秒时基），
 *                           读位宽是 us 级时序、不能被其他任务抢占，读完即阻塞让出 CPU；
 *                           经串口打印 TEMP / HUMI，并把温湿度快照给 GUI 任务显示
 *   Task_Gui    (优先级 1)  STemWin 5.44 + ILI9341(FSMC)；蓝底界面 P1 显示温度/湿度/
 *                          计步数/运行秒数，P2 显示本人姓名/学号/专业信息
 *   Task_Touch  (优先级 2)  每 10ms 调用 GUI_TOUCH_Exec() 扫描 XPT2046 触摸屏；
 *                           Task_Gui 检测屏幕按钮按下后切换 P1/P2 页面
 *   Task_Step   (优先级 2)  每 10ms 读一次 MPU6050 三轴加速度（软件 I2C：PB6/PB7），
 *                           通过合加速度峰值 + 回低阈值 + 280ms 锁定实现晃动计步，
 *                           步数实时显示到 P1 屏幕并可通过串口查询/清零
 *
 * 时间管理 :
 *   所有延时 / 超时均使用 FreeRTOS 节拍（SysTick 1ms）：
 *   vTaskDelay、xTaskGetTickCount、队列阻塞超时；不再使用空循环 delay。
 *
 * 串口指令（在原裸机版基础上增加翻页） :
 *   1/r/red  红 200ms 闪烁开关       2/g/green  绿 200ms 闪烁开关
 *   3/b/blue 蓝 200ms 闪烁开关       4/beep     蜂鸣器开关
 *   5/dht/th 立即查询温湿度          0/off/all  全部关闭
 *   p/page/next 切换屏幕 P1/P2       ?/help     打印指令表
 *   6/step/steps 查询当前计步数      c/clear    计步数清零
 *   串口每秒上报 STAT:RUN=xxs,PAGE=P1,LED=OFF,BEEP=OFF,MPU=OK,STEP=0
 *
 * 硬件引脚（依据《野火_指南者原理图_2020-05-06》） :
 *   LED   : PB5=TIM3_CH2(部分重映射)红、PB0=TIM3_CH3 绿、PB1=TIM3_CH4 蓝（共阳极，低有效）
 *   BEEP  : PA8 高电平响
 *   KEY   : K1=PA0、K2=PC13，4.7K 下拉，按下读 1
 *   DHT11 : U16 接口 VDD=3V3、DATA=PE6（4.7K 上拉）、GND
 *   USART1: PA9=TX、PA10=RX，经 CH340 连 PC
 *   LCD   : FSMC 16bit 并口（PD/PE 口），背光 PD12，复位 PE1，3.2 寸 240x320
 *   TOUCH : XPT2046 软件 SPI（CS=PD13、CLK=PE0、MOSI=PE2、MISO=PE3、PENIRQ=PE4）
 *   MPU6050: 软件 I2C，SCL=PB6、SDA=PB7，7 位地址 0x68（AD0=0）
 *
 * 版本记录 :
 *   V1.0  2026-12-17  把原裸机版 5 个功能移植为 5 个 FreeRTOS 任务，
 *                     使用队列 + 互斥锁进行任务间通信与串口发送保护
 *   V2.0  2026-12-21  增加 STemWin + ILI9341 显示任务（P1 温湿度/运行时间，
 *                     P2 本人信息），K1 改为翻页；串口增加翻页指令与状态上报
 *   V2.1  2026-12-21  蜂鸣器改用 TIM1_CH1 PWM 驱动避免无源/阈值问题；加入 XPT2046
 *                     触摸，P1/P2 底部增加屏幕按钮，点一下即可切页
 *   V2.2  2026-12-21  接入 MPU6050 软件 I2C（PB6=SCL、PB7=SDA）实现晃动计步，
 *                     P1 同屏显示温湿度 + 计步数，串口增加 STEP 查询/清零与状态字段
 ******************************************************************************/
#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "uart_cmd.h"
#include "dht11.h"
#include "mpu6050.h"
#include "GUI.h"
#include "bsp_ili9341_lcd.h"
#include "bsp_xpt2046_lcd.h"

/* ======================= 引脚与参数定义 ======================= */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_Pin_0
#define KEY2_PORT           GPIOC
#define KEY2_PIN            GPIO_Pin_13
#define KEY_NUM             2U

#define BEEP_PORT           GPIOA
#define BEEP_PIN            GPIO_Pin_8
#define BEEP_PWM_TOP        369U        /* 1MHz / 370 = 2.7kHz，覆盖无源蜂鸣器谐振点 */
#define BEEP_PWM_ON_CCR     333U        /* 90% 占空比：有源蜂鸣器等效接近直流 3V */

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

#define STEP_SAMPLE_MS      10U         /* MPU6050 每 10ms 读一次（100Hz） */
#define STEP_RETRY_MS       2000U       /* 传感器未就绪时每 2s 重试初始化 */
#define STEP_LOCKOUT_MS     280U        /* 两步之间至少间隔 280ms，防一次晃动多次计数 */
#define STEP_TRIG_RAW       18432       /* 合加速度 > 1.125g 认为晃了一下 */
#define STEP_REARM_RAW      14336       /* 回落到 0.875g 以下才允许下一步 */
#define STEP_TRIG_SQ        ((int64_t)STEP_TRIG_RAW * (int64_t)STEP_TRIG_RAW)
#define STEP_REARM_SQ       ((int64_t)STEP_REARM_RAW * (int64_t)STEP_REARM_RAW)

/* 屏幕页面编号 */
#define PAGE_MONITOR        1U          /* P1：温湿度 + 运行时间 */
#define PAGE_INFO           2U          /* P2：本人姓名 / 学号 / 专业 */

/* P2 显示内容：可改成自己的学号与专业 */
#define STUDENT_NAME        "HE HONGYU"
#define STUDENT_ID          "249051191034"
#define STUDENT_MAJOR       "APPLIED PHYSICS"

/* 任务优先级（0=空闲任务，最大 configMAX_PRIORITIES-1 = 4）
 * DHT11 单总线读位宽是 us 级时序，读的 ~5ms 内不能被别的任务抢占，
 * 所以 Task_Dht11 给最高优先级 4；它读完就阻塞等 2s，其余任务照常运行。 */
#define PRIO_SERIAL         3U
#define PRIO_KEY            2U
#define PRIO_LED            2U
#define PRIO_BEEP           2U
#define PRIO_TOUCH          2U
#define PRIO_GUI            1U
#define PRIO_DHT            4U
#define PRIO_STEP           2U

/* 任务栈大小（单位：字 = 4 字节） */
#define STACK_SERIAL        256U
#define STACK_KEY           128U
#define STACK_LED           128U
#define STACK_BEEP          128U
#define STACK_TOUCH         192U
#define STACK_GUI           1536U
#define STACK_DHT           192U
#define STACK_STEP          256U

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

/* 供 GUI / 状态上报读取的共享状态（单字节读写天然原子） */
static volatile uint8_t  s_led_state = COLOR_OFF;
static volatile uint8_t  s_beep_on   = 0U;
static volatile uint8_t  s_page      = PAGE_MONITOR;
static volatile uint32_t s_step_count = 0U;   /* 走动/晃动累计步数 */
static volatile uint8_t  s_mpu_ok     = 0U;   /* 1=MPU6050 已初始化且读取正常 */

/* ======================= 延时辅助 ======================= */
/* 把毫秒换算成 FreeRTOS 节拍（configTICK_RATE_HZ = 1000，1 节拍 = 1ms）。
 * 这里包装一层是为了兼容不同节拍频率，也避免直接依赖 pdMS_TO_TICKS 的宏细节。 */
static TickType_t Ms_To_Ticks(uint32_t ms)
{
    return (TickType_t)(ms / portTICK_PERIOD_MS);
}

/* ======================= 蜂鸣器驱动（TIM1_CH1 / PA8 PWM） ======================= */
/* 2.7kHz、90% 占空比：有源蜂鸣器接近直流 3V 会响，无源蜂鸣器也能被 2.7kHz 方波驱动 */
static void BEEP_SetOn(uint8_t on)
{
    TIM1->CCR1 = (on != 0U) ? BEEP_PWM_ON_CCR : 0U;
}

static void BEEP_PWM_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    gpio.GPIO_Pin   = BEEP_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_PORT, &gpio);

    tb.TIM_Prescaler         = 71;              /* 72MHz / 72 = 1MHz */
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = BEEP_PWM_TOP;    /* 1MHz / 370 = 2.7kHz */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_Pulse       = 0U;
    TIM_OC1Init(TIM1, &oc);                     /* CH1 -> PA8 */

    TIM_CtrlPWMOutputs(TIM1, ENABLE);           /* 高级定时器必须开 MOE */
    TIM_Cmd(TIM1, ENABLE);
    BEEP_SetOn(0U);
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

    /* BEEP=PA8 由 BEEP_PWM_Init() 配成 TIM1_CH1 复用推挽 */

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
                s_led_state = COLOR_OFF;
                LED_AllOff();
            }
            else if (color == msg.color)
            {
                color = COLOR_OFF;
                s_led_state = COLOR_OFF;
                LED_AllOff();
                if (msg.ack != 0U)
                {
                    LED_PrintState(msg.color, 0U);
                }
            }
            else
            {
                color      = msg.color;
                s_led_state = msg.color;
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

    BEEP_SetOn(0U);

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

            BEEP_SetOn(on);
            s_beep_on = on;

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

#define KEY_ACT_PAGE        1U          /* K1：切换屏幕 P1/P2 */
#define KEY_ACT_BEEP        2U          /* K2：蜂鸣器开关 */

static Key_t s_keys[KEY_NUM] =
{
    { KEY1_PORT, KEY1_PIN, 0U, 0U, 0U, KEY_ACT_PAGE },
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
    if (action == KEY_ACT_PAGE)
    {
        /* K1 改为翻页：只在 P1 / P2 之间切换，具体重绘由 Task_Gui 完成 */
        s_page = (uint8_t)((s_page == PAGE_MONITOR) ? PAGE_INFO : PAGE_MONITOR);
    }
    else if (action == KEY_ACT_BEEP)
    {
        BeepMsg_t msg;
        msg.action = BEEP_ACT_TOGGLE;
        msg.ack    = 1U;                /* 按键也回一行 BEEP:ON/OFF，方便串口确认 */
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

/* 给 Task_Gui 用的显示快照（在 DHT 任务里关调度临界区一次性更新） */
static volatile uint8_t s_show_valid = 0U;
static volatile uint8_t s_show_t_neg = 0U;
static volatile uint8_t s_show_t_int = 0U;
static volatile uint8_t s_show_t_dec = 0U;
static volatile uint8_t s_show_h_int = 0U;
static volatile uint8_t s_show_h_dec = 0U;

static void DHT11_UpdateSnapshot(uint8_t result)
{
    taskENTER_CRITICAL();
    if (result == DHT11_OK)
    {
        s_show_valid = 1U;
        s_show_t_neg = s_dht_data.temp_neg;
        s_show_t_int = s_dht_data.temp_int;
        s_show_t_dec = s_dht_data.temp_dec;
        s_show_h_int = s_dht_data.humi_int;
        s_show_h_dec = s_dht_data.humi_dec;
    }
    else
    {
        s_show_valid = 0U;
    }
    taskEXIT_CRITICAL();
}

static void DHT11_SampleAndPrint(void)
{
    s_dht_result = Dht11_Read(&s_dht_data);
    DHT11_UpdateSnapshot(s_dht_result);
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

/* ======================= Task_Step：MPU6050 晃动计步 ======================= */
static void STEP_PrintCount(void)
{
    if (Uart_Lock() != 0U)
    {
        UART_PutsRaw("STEP:");
        UART_PutURaw(s_step_count);
        UART_PutsRaw("\r\n");
        Uart_Unlock();
    }
}

/* 每 10ms 采一次三轴加速度，用合加速度模长做峰值检测（与模块安装方向无关）：
 *   1) 合加速度超过 1.125g，且距上一步 >= 280ms  -> 步数 +1，锁住等待回摆
 *   2) 合加速度回落到 0.875g 以下                 -> 重新允许下一步
 * 静止时合加速度约 1g，处在回差窗口内，不会误计数；晃一下产生 >1.125g 峰值再回摆
 * 低于 0.875g，正好走一步计一步。 */
static void Task_Step(void *pvParameters)
{
    int16_t  ax, ay, az;
    int64_t  mag2;
    uint8_t  armed = 1U;
    uint8_t  wait_printed = 0U;
    uint8_t  err_printed = 0U;
    TickType_t last_wakeup = xTaskGetTickCount();
    TickType_t last_retry  = last_wakeup;
    TickType_t last_step   = last_wakeup;
    TickType_t now;

    (void)pvParameters;

    for (;;)
    {
        vTaskDelayUntil(&last_wakeup, Ms_To_Ticks(STEP_SAMPLE_MS));
        now = xTaskGetTickCount();

        if (s_mpu_ok == 0U)
        {
            /* 传感器掉线或上电未就绪：每 2s 重试一次，不影响其他任务 */
            if ((TickType_t)(now - last_retry) < Ms_To_Ticks(STEP_RETRY_MS))
            {
                continue;
            }
            last_retry = now;

            if (MPU6050_Init() == MPU6050_OK)
            {
                s_mpu_ok = 1U;
                armed = 1U;
                wait_printed = 0U;
                err_printed = 0U;
                last_step = now;
                UART_SendStr("MPU6050: READY\r\n");
            }
            else if (wait_printed == 0U)
            {
                UART_SendStr("MPU6050: WAIT (check PB6/PB7)\r\n");
                wait_printed = 1U;
            }
            continue;
        }

        if (MPU6050_ReadAccel(&ax, &ay, &az) != MPU6050_OK)
        {
            s_mpu_ok = 0U;
            last_retry = now;
            if (err_printed == 0U)
            {
                UART_SendStr("MPU6050: READ ERROR\r\n");
                err_printed = 1U;
            }
            continue;
        }
        err_printed = 0U;

        mag2 = (int64_t)ax * (int64_t)ax +
               (int64_t)ay * (int64_t)ay +
               (int64_t)az * (int64_t)az;

        if (armed != 0U)
        {
            if ((mag2 >= STEP_TRIG_SQ) &&
                ((TickType_t)(now - last_step) >= Ms_To_Ticks(STEP_LOCKOUT_MS)))
            {
                armed = 0U;
                last_step = now;
                s_step_count++;
                STEP_PrintCount();
            }
        }
        else if (mag2 <= STEP_REARM_SQ)
        {
            armed = 1U;
        }
    }
}

/* ======================= Task_Gui：STemWin 蓝底双页面 ======================= */
#define UI_W                240
#define UI_H                320

#define COL_BG              0xFF0B2E73UL  /* P1/P2 蓝色背景 */
#define COL_HDR             0xFF061A45UL  /* 顶栏 / 底栏深蓝 */
#define COL_CARD            0xFF123F8CUL  /* 卡片蓝 */
#define COL_CARD_DARK       0xFF0A2A66UL  /* 状态条 */
#define COL_ACCENT          0xFF54D7FFUL  /* 青色强调 */
#define COL_YELLOW          0xFFFFD34DUL
#define COL_GREEN           0xFF59E38AUL
#define COL_RED             0xFFFF6B6BUL
#define COL_SUBTLE          0xFFB8C7E8UL

/* 屏幕触摸按钮区域（P1/P2 底部共用），点击热区比可见按钮略大一圈 */
#define UI_BTN_X0           20
#define UI_BTN_X1           219
#define UI_BTN_Y0           258
#define UI_BTN_Y1           300
#define UI_BTN_PAD          8

/* “贺宏宇”三个字的 64x22 点阵（由微软雅黑粗体生成，1bpp） */
#define NAME_BMP_W          64U
#define NAME_BMP_H          22U
static const uint32_t s_name_bmp[NAME_BMP_H][2] =
    {
    { 0x80000018U, 0x00000003U },
    { 0x8007FBFFU, 0x00F00003U },
    { 0xFF87FBFFU, 0x00F003FFU },
    { 0xFF863B9CU, 0xFFFFF3FFU },
    { 0xFF863B9CU, 0xFFFFF3FFU },
    { 0x03863B8EU, 0xFFFFF380U },
    { 0xE3863B8FU, 0xE0007380U },
    { 0xF007F9F7U, 0xE0007000U },
    { 0xFFE7F9F2U, 0x3FFFC7FFU },
    { 0xFFE00000U, 0x3FFFC7FFU },
    { 0xFFE3FFFCU, 0x3FFFC7FFU },
    { 0x3C03FFFCU, 0x00E00000U },
    { 0x9E03801CU, 0x00E00007U },
    { 0x8E038E1CU, 0xFFFFF013U },
    { 0xCF03871CU, 0xFFFFF03DU },
    { 0xE7838F1CU, 0xFFFFF079U },
    { 0xE3C03F80U, 0x00E00070U },
    { 0x71E0FFC0U, 0x00E000E0U },
    { 0xF8C7F1F0U, 0x00E001FFU },
    { 0xFC4FC0FFU, 0x00FF03FFU },
    { 0xFC0F003FU, 0x00FF03BFU },
    { 0x0804000EU, 0x007E0080U },
};

static char *UI_AppendStr(char *p, const char *s)
{
    while (*s != '\0')
    {
        *p++ = *s++;
    }
    return p;
}

static char *UI_AppendU32(char *p, uint32_t v)
{
    char    tmp[10];
    uint8_t n = 0U;

    if (v == 0U)
    {
        *p++ = '0';
        return p;
    }
    while (v > 0U)
    {
        tmp[n++] = (char)('0' + (v % 10U));
        v /= 10U;
    }
    while (n > 0U)
    {
        *p++ = tmp[--n];
    }
    return p;
}

/* 温度文本，例如 "29.8 C" / "--.- C" */
static void UI_FormatTemp(char *buf, uint8_t valid, uint8_t neg, uint8_t ti, uint8_t td)
{
    char *p = buf;

    if (valid == 0U)
    {
        (void)UI_AppendStr(p, "--.- C");
        return;
    }
    if (neg != 0U)
    {
        *p++ = '-';
    }
    p = UI_AppendU32(p, (uint32_t)ti);
    *p++ = '.';
    *p++ = (char)('0' + (td % 10U));
    *p++ = ' ';
    *p++ = 'C';
    *p = '\0';
}

/* 湿度文本，例如 "18.0 %RH" / "--.- %RH" */
static void UI_FormatHumi(char *buf, uint8_t valid, uint8_t hi, uint8_t hd)
{
    char *p = buf;

    if (valid == 0U)
    {
        (void)UI_AppendStr(p, "--.- %RH");
        return;
    }
    p = UI_AppendU32(p, (uint32_t)hi);
    *p++ = '.';
    *p++ = (char)('0' + (hd % 10U));
    (void)UI_AppendStr(p, " %RH");
}

static void UI_DrawBitmapName(int x0, int y0, U32 color)
{
    uint8_t row;
    uint8_t x;
    uint8_t run_start;

    GUI_SetColor(color);
    for (row = 0U; row < NAME_BMP_H; row++)
    {
        x = 0U;
        while (x < NAME_BMP_W)
        {
            if (((s_name_bmp[row][x >> 5] >> (x & 31U)) & 1U) != 0U)
            {
                run_start = x;
                while ((x < NAME_BMP_W) &&
                       (((s_name_bmp[row][x >> 5] >> (x & 31U)) & 1U) != 0U))
                {
                    x++;
                }
                GUI_FillRect(x0 + (int)run_start, y0 + (int)row,
                             x0 + (int)x - 1, y0 + (int)row);
            }
            else
            {
                x++;
            }
        }
    }
}

/* 绘制底部触摸按钮（P1/P2 通用） */
static void UI_DrawPageButton(const char *text)
{
    GUI_SetColor(COL_ACCENT);
    GUI_FillRoundedRect(UI_BTN_X0, UI_BTN_Y0, UI_BTN_X1, UI_BTN_Y1, 8);
    GUI_SetColor(COL_CARD_DARK);
    GUI_SetFont(&GUI_Font16_1);
    GUI_DispStringHCenterAt(text, UI_W / 2, 271);
}

/* P1 静态框架：蓝底 + 顶栏 + 温度/湿度/计步三张卡片 + 底部触摸按钮 */
static void UI_DrawPage1Static(void)
{
    GUI_SetBkColor(COL_BG);
    GUI_Clear();

    GUI_SetColor(COL_HDR);
    GUI_FillRect(0, 0, UI_W - 1, 34);
    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(&GUI_Font16_1);
    GUI_DispStringAt("DHT11 + MPU6050", 8, 8);
    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("P1", 212, 10);

    /* 状态条：运行时动态画 RUN 秒数和 MPU6050 状态 */
    GUI_SetColor(COL_CARD_DARK);
    GUI_FillRoundedRect(8, 38, 231, 56, 4);

    /* 温度卡片 60..122 */
    GUI_SetColor(COL_CARD);
    GUI_FillRoundedRect(8, 60, 231, 122, 6);
    GUI_SetColor(COL_ACCENT);
    GUI_FillRect(8, 66, 12, 116);
    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("TEMPERATURE", 22, 63);

    /* 湿度卡片 126..188 */
    GUI_SetColor(COL_CARD);
    GUI_FillRoundedRect(8, 126, 231, 188, 6);
    GUI_SetColor(COL_ACCENT);
    GUI_FillRect(8, 132, 12, 182);
    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("HUMIDITY", 22, 129);

    /* 计步卡片 192..252 */
    GUI_SetColor(COL_CARD);
    GUI_FillRoundedRect(8, 192, 231, 252, 6);
    GUI_SetColor(COL_ACCENT);
    GUI_FillRect(8, 198, 12, 246);
    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("STEPS (MPU6050)", 22, 198);

    /* 屏幕按钮 + 底部提示 */
    UI_DrawPageButton("SWITCH TO P2 >");
    GUI_SetColor(COL_HDR);
    GUI_FillRect(0, 306, UI_W - 1, UI_H - 1);
    GUI_SetColor(COL_SUBTLE);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringHCenterAt("K1: PAGE   K2: BEEP", UI_W / 2, 306);
}

static void UI_UpdatePage1Dynamic(uint8_t valid, uint8_t neg, uint8_t ti, uint8_t td,
                                  uint8_t hi, uint8_t hd, uint32_t run_s,
                                  uint32_t steps, uint8_t mpu_ok)
{
    char buf[24];
    char *p;
    int  x;

    /* 状态条：左侧运行秒数，右侧 MPU6050 在线状态 */
    GUI_SetColor(COL_CARD_DARK);
    GUI_FillRect(12, 39, 227, 55);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_SetColor(COL_SUBTLE);
    GUI_DispStringAt("RUN", 14, 41);
    p = buf;
    p = UI_AppendU32(p, run_s);
    (void)UI_AppendStr(p, " s");
    GUI_SetColor(GUI_WHITE);
    GUI_DispStringAt(buf, 44, 41);
    GUI_SetColor((mpu_ok != 0U) ? COL_GREEN : COL_YELLOW);
    GUI_DispStringAt((mpu_ok != 0U) ? "MPU:OK" : "MPU:--", 172, 41);

    /* 温度 */
    GUI_SetColor(COL_CARD);
    GUI_FillRect(20, 78, 226, 120);
    UI_FormatTemp(buf, valid, neg, ti, td);
    GUI_SetColor(valid ? COL_YELLOW : COL_SUBTLE);
    GUI_SetFont(&GUI_Font32B_1);
    GUI_DispStringHCenterAt(buf, UI_W / 2 + 4, 80);

    /* 湿度 */
    GUI_SetColor(COL_CARD);
    GUI_FillRect(20, 144, 226, 186);
    UI_FormatHumi(buf, valid, hi, hd);
    GUI_SetColor(valid ? COL_ACCENT : COL_SUBTLE);
    GUI_SetFont(&GUI_Font32B_1);
    GUI_DispStringHCenterAt(buf, UI_W / 2 + 4, 148);

    /* 计步数（右对齐，大号数字，晃一下 +1） */
    GUI_SetColor(COL_CARD);
    GUI_FillRect(100, 212, 226, 250);
    p = buf;
    p = UI_AppendU32(p, steps);
    *p = '\0';
    GUI_SetColor((mpu_ok != 0U) ? COL_GREEN : COL_SUBTLE);
    GUI_SetFont(&GUI_Font32B_1);
    x = 224 - GUI_GetStringDistX(buf);
    GUI_DispStringAt(buf, x, 214);
}

/* P2 静态页面：个人姓名 / 学号 / 专业 + 底部触摸按钮 */
static void UI_DrawPage2Static(void)
{
    GUI_SetBkColor(COL_BG);
    GUI_Clear();

    GUI_SetColor(COL_HDR);
    GUI_FillRect(0, 0, UI_W - 1, 34);
    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(&GUI_Font16_1);
    GUI_DispStringAt("STUDENT INFO", 8, 8);
    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("P2", 212, 10);

    GUI_SetColor(COL_CARD);
    GUI_FillRoundedRect(8, 40, 231, 246, 8);
    GUI_SetColor(COL_ACCENT);
    GUI_FillRect(30, 48, 209, 50);

    /* 中文姓名点阵 */
    UI_DrawBitmapName((UI_W - (int)NAME_BMP_W) / 2, 54, GUI_WHITE);

    GUI_SetColor(COL_ACCENT);
    GUI_FillRect(58, 84, 181, 86);

    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(&GUI_Font24B_1);
    GUI_DispStringHCenterAt(STUDENT_NAME, UI_W / 2, 94);

    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("STUDENT ID", 28, 134);
    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(&GUI_Font16_1);
    GUI_DispStringAt(STUDENT_ID, 28, 150);

    GUI_SetColor(COL_ACCENT);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringAt("MAJOR", 28, 178);
    GUI_SetColor(GUI_WHITE);
    GUI_SetFont(&GUI_Font16_1);
    GUI_DispStringAt(STUDENT_MAJOR, 28, 194);

    GUI_SetColor(COL_YELLOW);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringHCenterAt("MY OWN WORK", UI_W / 2, 224);

    UI_DrawPageButton("< BACK TO P1");
    GUI_SetColor(COL_HDR);
    GUI_FillRect(0, 306, UI_W - 1, UI_H - 1);
    GUI_SetColor(COL_SUBTLE);
    GUI_SetFont(&GUI_Font13B_1);
    GUI_DispStringHCenterAt("K1: PAGE   K2: BEEP", UI_W / 2, 306);
}

/* 每 10ms 调一次 GUI_TOUCH_Exec，让 STemWin 更新触摸状态 */
static void Task_Touch(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        GUI_TOUCH_Exec();
        vTaskDelay(Ms_To_Ticks(10U));
    }
}

static uint8_t UI_TouchInButton(int x, int y)
{
    return ((x >= (UI_BTN_X0 - UI_BTN_PAD)) && (x <= (UI_BTN_X1 + UI_BTN_PAD)) &&
            (y >= (UI_BTN_Y0 - UI_BTN_PAD)) && (y <= (UI_BTN_Y1 + UI_BTN_PAD))) ? 1U : 0U;
}

static void Task_Gui(void *pvParameters)
{
    uint8_t  drawn_page = 0U;
    uint8_t  page;
    uint8_t  valid;
    uint8_t  neg, ti, td, hi, hd;
    uint8_t  last_valid = 0xFFU;
    uint8_t  last_neg = 0U, last_ti = 0U, last_td = 0U, last_hi = 0U, last_hd = 0U;
    uint8_t  last_touch_down = 0U;
    uint32_t run_s;
    uint32_t last_run = 0xFFFFFFFFUL;
    uint32_t steps, last_steps = 0xFFFFFFFFUL;
    uint8_t  mpu_ok, last_mpu_ok = 0xFFU;
    GUI_PID_STATE st;

    (void)pvParameters;

    GUI_Init();
    (void)xTaskCreate(Task_Touch, "TOUCH", STACK_TOUCH, NULL, PRIO_TOUCH, NULL);
    UART_SendStr("LCD: READY\r\n");

    for (;;)
    {
        /* 屏幕按钮：只在“按下且落在按钮内”的上升沿切页一次，按住不连发 */
        st.x = 0;
        st.y = 0;
        st.Pressed = 0U;
        st.Layer = 0U;
        (void)GUI_TOUCH_GetState(&st);
        if ((st.Pressed != 0U) && (last_touch_down == 0U) &&
            (UI_TouchInButton(st.x, st.y) != 0U))
        {
            s_page = (uint8_t)((s_page == PAGE_MONITOR) ? PAGE_INFO : PAGE_MONITOR);
        }
        last_touch_down = (st.Pressed != 0U) ? 1U : 0U;

        page = s_page;
        if (page != drawn_page)
        {
            if (page == PAGE_MONITOR)
            {
                UI_DrawPage1Static();
            }
            else
            {
                UI_DrawPage2Static();
            }
            drawn_page = page;
            last_valid = 0xFFU;             /* 强制刷新 P1 动态数据 */
            UART_SendStr((page == PAGE_MONITOR) ? "PAGE=1\r\n" : "PAGE=2\r\n");
        }

        if (drawn_page == PAGE_MONITOR)
        {
            taskENTER_CRITICAL();
            valid  = s_show_valid;
            neg    = s_show_t_neg;
            ti     = s_show_t_int;
            td     = s_show_t_dec;
            hi     = s_show_h_int;
            hd     = s_show_h_dec;
            steps  = s_step_count;
            mpu_ok = s_mpu_ok;
            taskEXIT_CRITICAL();

            run_s = (uint32_t)(xTaskGetTickCount() / Ms_To_Ticks(1000U));
            if ((valid != last_valid) || (neg != last_neg) ||
                (ti != last_ti) || (td != last_td) ||
                (hi != last_hi) || (hd != last_hd) ||
                (run_s != last_run) || (steps != last_steps) ||
                (mpu_ok != last_mpu_ok))
            {
                UI_UpdatePage1Dynamic(valid, neg, ti, td, hi, hd, run_s,
                                      steps, mpu_ok);
                last_valid  = valid;
                last_neg    = neg;
                last_ti     = ti;
                last_td     = td;
                last_hi     = hi;
                last_hd     = hd;
                last_run    = run_s;
                last_steps  = steps;
                last_mpu_ok = mpu_ok;
            }
        }

        vTaskDelay(Ms_To_Ticks(20U));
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
    CMD_PAGE,
    CMD_STEP,
    CMD_STEP_CLR,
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
    { "p",     (uint8_t)CMD_PAGE     },
    { "page",  (uint8_t)CMD_PAGE     },
    { "next",  (uint8_t)CMD_PAGE     },
    { "6",     (uint8_t)CMD_STEP     },
    { "step",  (uint8_t)CMD_STEP     },
    { "steps", (uint8_t)CMD_STEP     },
    { "c",     (uint8_t)CMD_STEP_CLR },
    { "clr",   (uint8_t)CMD_STEP_CLR },
    { "clear", (uint8_t)CMD_STEP_CLR },
    { "?",     (uint8_t)CMD_HELP     },
    { "help",  (uint8_t)CMD_HELP     }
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
    case CMD_PAGE:
        s_page = (uint8_t)((s_page == PAGE_MONITOR) ? PAGE_INFO : PAGE_MONITOR);
        break;
    case CMD_STEP:
        STEP_PrintCount();
        break;
    case CMD_STEP_CLR:
        s_step_count = 0U;
        STEP_PrintCount();
        break;
    case CMD_HELP:
        UART_SendStr("1=RED 2=GREEN 3=BLUE 4=BEEP 5=DHT 6=STEP P=PAGE C=CLEAR\r\n");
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
    TickType_t stat_last;

    (void)pvParameters;

    UART_SendStr("Ready. FreeRTOS\r\n");
    stat_last = xTaskGetTickCount();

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

        /* 每秒给上位机发一条状态：运行秒数 / 页面 / LED / 蜂鸣器 */
        if ((TickType_t)(xTaskGetTickCount() - stat_last) >= Ms_To_Ticks(1000U))
        {
            stat_last = xTaskGetTickCount();
            if (Uart_Lock() != 0U)
            {
                UART_PutsRaw("STAT:RUN=");
                UART_PutURaw((uint32_t)(stat_last / Ms_To_Ticks(1000U)));
                UART_PutsRaw("s,PAGE=P");
                UART_PutURaw((uint32_t)s_page);
                UART_PutsRaw(",LED=");
                if (s_led_state == COLOR_R)
                {
                    UART_PutsRaw("RED");
                }
                else if (s_led_state == COLOR_G)
                {
                    UART_PutsRaw("GREEN");
                }
                else if (s_led_state == COLOR_B)
                {
                    UART_PutsRaw("BLUE");
                }
                else
                {
                    UART_PutsRaw("OFF");
                }
                UART_PutsRaw(",BEEP=");
                UART_PutsRaw((s_beep_on != 0U) ? "ON" : "OFF");
                UART_PutsRaw(",MPU=");
                UART_PutsRaw((s_mpu_ok != 0U) ? "OK" : "ERR");
                UART_PutsRaw(",STEP=");
                UART_PutURaw(s_step_count);
                UART_PutsRaw("\r\n");
                Uart_Unlock();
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

    /* STemWin 校验需要 CRC 时钟（野火官方移植模板要求） */
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);

    GPIO_All_Init();
    BEEP_PWM_Init();
    LED_PWM_Init();
    Dht11_Init();
    ILI9341_Init();                     /* 点亮 LCD 并读 ID，GUI_Init 后显示页面 */
    XPT2046_Init();                     /* XPT2046 触摸屏 GPIO 初始化 */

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
    (void)xTaskCreate(Task_Step,   "STEP",   STACK_STEP,   NULL, PRIO_STEP,   NULL);
    (void)xTaskCreate(Task_Gui,    "GUI",    STACK_GUI,    NULL, PRIO_GUI,    NULL);

    vTaskStartScheduler();              /* 启动调度器，正常情况下不会返回 */

    for (;;)
    {
    }
}
