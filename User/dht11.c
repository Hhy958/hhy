/******************************************************************************
 * 文件名 : dht11.c
 * 模块   : DHT11 温湿度传感器驱动（单总线）
 * 硬件   : 依据《野火_指南者原理图_2020-05-06》U16「DHT11/DS18B20接口」
 *            VDD  -> 3V3
 *            DATA -> PE6（板上已接 4.7K 上拉到 3V3）
 *            GND  -> GND
 * 时序   : 依据奥松《DHT11 说明书》5.2~5.4 节
 *            主机起始信号：拉低 SDA 18~30ms（这里取 20ms）后释放总线
 *            传感器应答  ：拉低 83us（80~92） + 拉高 87us（80~92）
 *            40 位数据   ：每位 = 50us 低电平 + 高电平
 *                          高电平 23~27us 表示 0，68~74us 表示 1（高位先传）
 *            数据格式    ：湿度整数、湿度小数、温度整数、温度小数(+符号位)、校验和
 *            两次读取间隔：≥ 2s；上电后等待 ≥ 2s 再读第一次
 *
 * 实现说明 :
 *    - 微秒级延时与脉宽测量用 TIM4 自由计数（72MHz/72 = 1MHz，1 计数 = 1us），
 *      不占用已做 PWM 的 TIM3，也不需要关闭 SysTick 中断。
 *    - PE6 总线引脚在两种模式间切换：
 *        拉低起始信号时 -> 推挽输出(GPIO_Mode_Out_PP) 输出 0
 *        释放总线/读取时 -> 内部上拉输入(GPIO_Mode_IPU)，与板上 4.7K 上拉并联，
 *                          即使板上外部上拉未焊也能把总线拉高；IDR 读实际电平。
 *    - 读失败时区分两种"没应答"：
 *        DHT11_ERR_BUS_LOW  空闲时总线就是低电平（插反/短路/总线被拉死）
 *        DHT11_ERR_NO_RESP  空闲为高，但发完起始信号后传感器没拉低应答（没插传感器）
 ******************************************************************************/
#include "stm32f10x.h"
#include "dht11.h"

#define DHT11_PORT          GPIOE
#define DHT11_PIN           GPIO_Pin_6

#define DHT11_START_LOW_US  20000U      /* 起始信号拉低时间：20ms（要求 18~30ms） */
#define DHT11_BIT_TH_US     48U         /* 高电平判别门限：<48us 为 0，>48us 为 1 */
#define DHT11_TMO_RESP_US   100U        /* 等应答低电平超时：典型 10~35us */
#define DHT11_TMO_EDGE_US   150U        /* 等应答电平翻转/释放总线超时（典型 83/87us） */
#define DHT11_TMO_BIT_US    120U        /* 等数据位低/高电平结束超时（最长 74us） */

/* ======================= 微秒时基（TIM4 1MHz 自由计数） ======================= */
/* 初始化 TIM4：72MHz/72 = 1MHz，1 个计数 = 1us；ARR=65535 自由计数（约 65.5ms 回绕） */
static void DHT11_Timer_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM4->CR1  = 0;
    TIM4->PSC  = 71U;
    TIM4->ARR  = 0xFFFFU;
    TIM4->CNT  = 0;
    TIM4->EGR  = TIM_EGR_UG;            /* 产生更新事件，让 PSC 立即生效 */
    TIM4->CR1  = TIM_CR1_CEN;           /* 启动计数 */
}

/* 微秒级忙等（基于 TIM4 计数，最大 65535us；利用 uint16 差值自动处理回绕） */
static void DHT11_DelayUs(uint16_t us)
{
    uint16_t start = (uint16_t)TIM4->CNT;

    while ((uint16_t)((uint16_t)TIM4->CNT - start) < us)
    {
    }
}

/* 等待总线电平变为 level：
 *   在 timeout_us 内等到返回 1，超时返回 0 */
static uint8_t DHT11_WaitLevel(uint8_t level, uint16_t timeout_us)
{
    uint16_t start = (uint16_t)TIM4->CNT;

    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) != level)
    {
        if ((uint16_t)((uint16_t)TIM4->CNT - start) >= timeout_us)
        {
            return 0;
        }
    }
    return 1;
}

/* ======================= PE6 单总线引脚控制 ======================= */
/* 释放总线：切为内部上拉输入（F1 的 IPU 需 ODR 相应位为 1），
 * 板上 4.7K 上拉与内部约 40K 上拉并联把总线拉高，同时用 IDR 读电平 */
static void DHT11_Pin_Release(void)
{
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Pin   = DHT11_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gpio);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);    /* ODR=1：使能内部上拉 */
}

/* 主机拉低总线：先写 ODR=0，再切为推挽输出，避免切换瞬间出现高电平毛刺 */
static void DHT11_Pin_Low(void)
{
    GPIO_InitTypeDef gpio;

    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    gpio.GPIO_Pin   = DHT11_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DHT11_PORT, &gpio);
}

/* ======================= 初始化 ======================= */
/* 配置 PE6：空闲为内部上拉输入（释放总线 = 高电平）；启动 TIM4 1us 时基 */
void Dht11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOE, ENABLE);

    DHT11_Pin_Release();                    /* 空闲：释放总线，由 4.7K/内部上拉拉高 */

    DHT11_Timer_Init();
}

/* ======================= 读一次温湿度 ======================= */
/* 流程：
 *   1. 主机拉低 20ms -> 释放总线
 *   2. 等传感器应答：低 83us + 高 87us
 *   3. 连续读 40 位（5 个字节，高位先传），测量每位高电平宽度区分 0/1
 *   4. 等传感器释放总线（最后低 50us 后回高）
 *   5. 校验：前 4 字节之和的低 8 位 == 第 5 字节
 *   6. 拆出湿度 / 温度（含符号位）
 * 返回 DHT11_OK 或错误码；整个函数阻塞约 25ms。 */
uint8_t Dht11_Read(Dht11_Data_t *out)
{
    uint8_t  raw[5];
    uint8_t  i;
    uint16_t t0;
    uint16_t high_us;

    if (out == 0)
    {
        return DHT11_ERR_PARAM;
    }

    /* 起始信号前先确认总线能回到高电平：
     * 若释放后仍为低，说明总线被拉死（传感器插反/对地短路/没上拉） */
    DHT11_Pin_Release();
    if (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) == 0)
    {
        return DHT11_ERR_BUS_LOW;
    }

    /* 1. 主机起始信号：拉低 20ms，然后释放总线（切回上拉输入） */
    DHT11_Pin_Low();
    DHT11_DelayUs(DHT11_START_LOW_US);
    DHT11_Pin_Release();

    /* 2. 等应答：DHT11 先拉低约 83us，再拉高约 87us，之后拉低开始第 1 位 */
    if (DHT11_WaitLevel(0, DHT11_TMO_RESP_US) == 0)
    {
        return DHT11_ERR_NO_RESP;                   /* 一直没低：没插传感器/传感器没工作 */
    }
    if (DHT11_WaitLevel(1, DHT11_TMO_EDGE_US) == 0)
    {
        return DHT11_ERR_TIMEOUT;                   /* 应答低电平一直没结束 */
    }
    if (DHT11_WaitLevel(0, DHT11_TMO_EDGE_US) == 0)
    {
        return DHT11_ERR_TIMEOUT;                   /* 应答高电平一直没结束 */
    }

    /* 3. 连续读 40 位：每位先低 50us，随后高电平 26us 左右(0) 或 70us 左右(1) */
    for (i = 0; i < 5U; i++)
    {
        raw[i] = 0;
    }
    for (i = 0; i < 40U; i++)
    {
        if (DHT11_WaitLevel(1, DHT11_TMO_BIT_US) == 0)      /* 等 50us 低电平结束 */
        {
            return DHT11_ERR_TIMEOUT;
        }
        t0 = (uint16_t)TIM4->CNT;                           /* 高电平开始时刻 */
        if (DHT11_WaitLevel(0, DHT11_TMO_BIT_US) == 0)      /* 等该位高电平结束 */
        {
            return DHT11_ERR_TIMEOUT;
        }
        high_us = (uint16_t)((uint16_t)TIM4->CNT - t0);

        if (high_us > DHT11_BIT_TH_US)                      /* 高电平长 = 1（高位先传） */
        {
            raw[i >> 3] |= (uint8_t)(0x80U >> (i & 7U));
        }
    }

    /* 4. 等传感器释放总线（最后拉低约 50us 后回到高电平） */
    (void)DHT11_WaitLevel(1, DHT11_TMO_EDGE_US);

    /* 5. 校验和：前 4 字节相加的低 8 位等于第 5 字节 */
    if ((uint8_t)(raw[0] + raw[1] + raw[2] + raw[3]) != raw[4])
    {
        return DHT11_ERR_CHECKSUM;
    }

    /* 6. 解析数据（依据说明书表 6） */
    out->humi_int = raw[0];                                 /* 湿度高 8 位：整数部分 */
    out->humi_dec = raw[1];                                 /* 湿度低 8 位：小数部分 */
    out->temp_int = raw[2];                                 /* 温度高 8 位：整数部分 */
    out->temp_neg = (uint8_t)((raw[3] & 0x80U) ? 1U : 0U);  /* 温度低 8 位 Bit7：负温度标志 */
    out->temp_dec = (uint8_t)(raw[3] & 0x7FU);              /* 温度低 8 位 Bit6~0：小数部分 */
    return DHT11_OK;
}
