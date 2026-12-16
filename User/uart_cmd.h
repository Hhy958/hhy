/******************************************************************************
 * 文件名 : uart_cmd.h
 * 模块   : 串口命令处理公共组件（与硬件无关，可在电脑上单独做单元测试）
 *
 * 内容   :
 *    1. RingBuf    —— 单生产者/单消费者的环形字节缓冲：
 *                     串口中断里 RingBuf_Put 写入，主循环里 RingBuf_Get 取出。
 *                     （原来放在 main_K1K2.c 里的收字节逻辑抽到这里）
 *    2. LineAsm    —— 把零散字节组装成一行指令：自动转小写、去首尾空白，
 *                     超长整行丢弃（不会把长帧后半截当成新指令执行）。
 *    3. Cmd_Lookup —— 在"别名表"里查指令编号，替代一长串 if/else 比较。
 *
 * 说明   : 本模块不访问任何寄存器，测试见 Tests/test_uart_cmd.c。
 *          所有函数非线程安全；约定 RingBuf_Put 只在中断里调用、
 *          RingBuf_Get 只在主循环里调用（单写单读，无需关中断）。
 ******************************************************************************/
#ifndef UART_CMD_H
#define UART_CMD_H

#include <stdint.h>

/* ======================= 1. 环形缓冲区 ======================= */
#define RINGBUF_SIZE        64U         /* 必须是 2 的幂且 <= 256（下标为 uint8_t） */

typedef struct
{
    volatile uint8_t  buf[RINGBUF_SIZE];
    volatile uint8_t  head;             /* 写指针（中断里修改） */
    volatile uint8_t  tail;             /* 读指针（主循环修改） */
    volatile uint16_t dropped;          /* 缓冲满时丢掉的字节数（统计用） */
} RingBuf_t;

void    RingBuf_Init(RingBuf_t *rb);
uint8_t RingBuf_Put(RingBuf_t *rb, uint8_t byte);   /* 1 = 写入成功；0 = 已满，丢新字节 */
uint8_t RingBuf_Get(RingBuf_t *rb, uint8_t *byte);  /* 1 = 取到数据；0 = 空 */
uint8_t RingBuf_Pending(const RingBuf_t *rb);       /* 缓冲中待取字节数 */

/* ======================= 2. 行组装 ======================= */
#define LINE_MAX            16U         /* 一行最多 LINE_MAX-1 个字符 + 结束符 '\0' */

/* LineAsm_End 的返回值 */
#define LINE_EMPTY          0U          /* 空行（或只有空白），不执行 */
#define LINE_OK             1U          /* 得到一条有效指令，结果在 la->buf */
#define LINE_OVERFLOW       2U          /* 本帧超长，已整帧丢弃 */

typedef struct
{
    char    buf[LINE_MAX];              /* 组装结果（小写、已去首尾空白、'\0' 结尾） */
    uint8_t len;                        /* 当前已收字符数 */
    uint8_t discard;                    /* 1 = 本帧超长，丢弃后续字符直到帧结束 */
} LineAsm_t;

void    LineAsm_Init(LineAsm_t *la);
void    LineAsm_Put(LineAsm_t *la, char ch);        /* 追加一个字符，自动转小写 */
uint8_t LineAsm_End(LineAsm_t *la);                 /* 结束一帧，返回 LINE_xxx */

/* ======================= 3. 指令别名表匹配 ======================= */
typedef struct
{
    const char *name;                   /* 小写指令名（别名），如 "red" */
    uint8_t     id;                     /* 对应的命令编号（由调用方定义） */
} CmdAlias_t;

/* 在 table[0..count-1] 中查找 line；命中返回对应 id，否则返回 not_found */
uint8_t Cmd_Lookup(const CmdAlias_t *table, uint8_t count, const char *line, uint8_t not_found);

#endif /* UART_CMD_H */
