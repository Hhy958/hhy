/******************************************************************************
 * 文件名 : mpu6050.c
 * 模块   : MPU6050 软件 I2C 驱动，输出三轴加速度原始值
 *
 * 说明   :
 *   PB6/PB7 配置为开漏输出，模块自带上拉电阻；软件 I2C 约 200kHz。
 *   量程配置为 ±2g（16384 LSB/g），采样率 100Hz，DLPF 44Hz。
 ******************************************************************************/
#include "mpu6050.h"

/* MPU6050 寄存器地址 */
#define REG_SMPLRT_DIV          0x19U
#define REG_CONFIG              0x1AU
#define REG_GYRO_CONFIG         0x1BU
#define REG_ACCEL_CONFIG        0x1CU
#define REG_ACCEL_XOUT_H        0x3BU
#define REG_PWR_MGMT_1          0x6BU
#define REG_WHO_AM_I            0x75U

/* PB6=SCL、PB7=SDA 直接操作 BSRR/BRR/IDR，时序比库函数调用更稳定 */
#define SCL_HIGH()              (GPIOB->BSRR = GPIO_Pin_6)
#define SCL_LOW()               (GPIOB->BRR  = GPIO_Pin_6)
#define SDA_HIGH()              (GPIOB->BSRR = GPIO_Pin_7)
#define SDA_LOW()               (GPIOB->BRR  = GPIO_Pin_7)
#define SDA_READ()              (((GPIOB->IDR & GPIO_Pin_7) != 0U) ? 1U : 0U)

/* 约半个 I2C 时钟周期的微秒级延时（72MHz 下约 1~2us） */
static void I2C_Delay(void)
{
    volatile uint8_t i;

    for (i = 0U; i < 32U; i++)
    {
        __NOP();
    }
}

static void MPU6050_DelayMs(uint32_t ms)
{
    volatile uint32_t i;

    while (ms > 0U)
    {
        for (i = 0U; i < 16000U; i++)
        {
            __NOP();
        }
        ms--;
    }
}

static void I2C_Start(void)
{
    SDA_HIGH();
    SCL_HIGH();
    I2C_Delay();
    SDA_LOW();
    I2C_Delay();
    SCL_LOW();
    I2C_Delay();
}

static void I2C_Stop(void)
{
    SCL_LOW();
    SDA_LOW();
    I2C_Delay();
    SCL_HIGH();
    I2C_Delay();
    SDA_HIGH();
    I2C_Delay();
}

/* 返回 0 表示从机应答 ACK，返回 1 表示无应答 NACK */
static uint8_t I2C_WriteByte(uint8_t byte)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++)
    {
        if ((byte & 0x80U) != 0U)
        {
            SDA_HIGH();
        }
        else
        {
            SDA_LOW();
        }
        I2C_Delay();
        SCL_HIGH();
        I2C_Delay();
        SCL_LOW();
        I2C_Delay();
        byte <<= 1;
    }

    /* 第 9 个时钟：释放 SDA，读取从机 ACK */
    SDA_HIGH();
    I2C_Delay();
    SCL_HIGH();
    I2C_Delay();
    ack = (SDA_READ() == 0U) ? 0U : 1U;
    SCL_LOW();
    I2C_Delay();

    return ack;
}

/* send_ack=1 表示读完这一字节后给从机 ACK，0 表示 NACK（最后一字节） */
static uint8_t I2C_ReadByte(uint8_t send_ack)
{
    uint8_t i;
    uint8_t byte = 0U;

    SDA_HIGH();
    for (i = 0U; i < 8U; i++)
    {
        byte <<= 1;
        SCL_HIGH();
        I2C_Delay();
        if (SDA_READ() != 0U)
        {
            byte |= 1U;
        }
        SCL_LOW();
        I2C_Delay();
    }

    if (send_ack != 0U)
    {
        SDA_LOW();
    }
    else
    {
        SDA_HIGH();
    }
    I2C_Delay();
    SCL_HIGH();
    I2C_Delay();
    SCL_LOW();
    I2C_Delay();
    SDA_HIGH();

    return byte;
}

static void I2C_InitPins(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin   = MPU6050_SCL_PIN | MPU6050_SDA_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    SCL_HIGH();
    SDA_HIGH();
    I2C_Delay();
}

static uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t value)
{
    uint8_t ret = MPU6050_OK;

    I2C_Start();
    if (I2C_WriteByte((uint8_t)(MPU6050_I2C_ADDR << 1)) != 0U)
    {
        ret = MPU6050_ERR_NACK;
    }
    else if (I2C_WriteByte(reg) != 0U)
    {
        ret = MPU6050_ERR_NACK;
    }
    else if (I2C_WriteByte(value) != 0U)
    {
        ret = MPU6050_ERR_NACK;
    }
    I2C_Stop();

    return ret;
}

static uint8_t MPU6050_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    uint8_t ret = MPU6050_OK;

    I2C_Start();
    if (I2C_WriteByte((uint8_t)(MPU6050_I2C_ADDR << 1)) != 0U)
    {
        ret = MPU6050_ERR_NACK;
    }
    else if (I2C_WriteByte(reg) != 0U)
    {
        ret = MPU6050_ERR_NACK;
    }
    else
    {
        I2C_Start();                            /* 重复起始，切换为读方向 */
        if (I2C_WriteByte((uint8_t)((MPU6050_I2C_ADDR << 1) | 0x01U)) != 0U)
        {
            ret = MPU6050_ERR_NACK;
        }
        else
        {
            for (i = 0U; i < len; i++)
            {
                buf[i] = I2C_ReadByte((uint8_t)((i + 1U < len) ? 1U : 0U));
            }
        }
    }
    I2C_Stop();

    return ret;
}

uint8_t MPU6050_ReadId(void)
{
    uint8_t id = 0xFFU;

    if (MPU6050_ReadRegs(REG_WHO_AM_I, &id, 1U) != MPU6050_OK)
    {
        return 0xFFU;
    }
    return id;
}

uint8_t MPU6050_Init(void)
{
    uint8_t id;

    I2C_InitPins();
    MPU6050_DelayMs(10U);

    id = MPU6050_ReadId();
    /* 常见兼容芯片：MPU6050=0x68、MPU6500=0x70、MPU9250=0x71 */
    if ((id != 0x68U) && (id != 0x70U) && (id != 0x71U))
    {
        return MPU6050_ERR_ID;
    }

    /* 唤醒并选择 X 轴陀螺 PLL 作为时钟源 */
    if (MPU6050_WriteReg(REG_PWR_MGMT_1, 0x01U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }
    MPU6050_DelayMs(50U);

    /* 100Hz 采样率、DLPF 44Hz、陀螺 ±250dps、加速度 ±2g */
    if (MPU6050_WriteReg(REG_SMPLRT_DIV, 0x09U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }
    if (MPU6050_WriteReg(REG_CONFIG, 0x03U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }
    if (MPU6050_WriteReg(REG_GYRO_CONFIG, 0x00U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }
    if (MPU6050_WriteReg(REG_ACCEL_CONFIG, 0x00U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }

    return MPU6050_OK;
}

uint8_t MPU6050_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    if ((ax == 0) || (ay == 0) || (az == 0))
    {
        return MPU6050_ERR_NACK;
    }

    if (MPU6050_ReadRegs(REG_ACCEL_XOUT_H, buf, 6U) != MPU6050_OK)
    {
        return MPU6050_ERR_NACK;
    }

    *ax = (int16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | (uint16_t)buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5]);

    return MPU6050_OK;
}
