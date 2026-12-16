/******************************************************************************
 * 文件名 : dht11.h
 * 模块   : DHT11 温湿度传感器驱动接口（单总线）
 * 硬件   : 野火指南者「DHT11/DS18B20接口」U16，DATA 接 PE6（板上已有 4.7K 上拉）
 * 更新   : 2026-12-16  V1.1  读取阶段改用内部上拉输入，新增 BUS_LOW 错误码区分"总线被拉低"
 ******************************************************************************/
#ifndef DHT11_H
#define DHT11_H

#include <stdint.h>

/* Dht11_Read 返回值 */
#define DHT11_OK             0U     /* 读取成功且校验通过 */
#define DHT11_ERR_NO_RESP    1U     /* 传感器无应答（未插传感器/没插到 U16 接口/传感器损坏） */
#define DHT11_ERR_TIMEOUT    2U     /* 等待电平超时（时序被打断或传感器异常） */
#define DHT11_ERR_CHECKSUM   3U     /* 40 位数据校验失败 */
#define DHT11_ERR_PARAM      4U     /* 传入空指针 */
#define DHT11_ERR_BUS_LOW    5U     /* 空闲时总线为低（传感器插反/对地短路/总线被拉死） */

/* DHT11 一次读出的 5 个字节解析结果（依据奥松 DHT11 说明书 5.2 节） */
typedef struct
{
    uint8_t humi_int;       /* 湿度整数部分，单位 %RH */
    uint8_t humi_dec;       /* 湿度小数部分（DHT11 一般为 0） */
    uint8_t temp_int;       /* 温度整数部分，单位 ℃ */
    uint8_t temp_dec;       /* 温度小数部分（低字节 Bit6~0） */
    uint8_t temp_neg;       /* 1 = 负温度（低字节 Bit7 符号位） */
} Dht11_Data_t;

/* 初始化 PE6（开漏输出 + 释放总线）和 TIM4 1us 时基；上电后需等 ≥2s 再调用读 */
void    Dht11_Init(void);

/* 读一次温湿度（阻塞约 25ms：20ms 起始信号 + 约 5ms 数据位）
 * 返回 DHT11_OK 表示 out 有效，否则返回 DHT11_ERR_xxx */
uint8_t Dht11_Read(Dht11_Data_t *out);

#endif /* DHT11_H */
