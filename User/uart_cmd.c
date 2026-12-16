/******************************************************************************
 * 文件名 : uart_cmd.c
 * 模块   : 串口命令处理公共组件（纯逻辑，不访问任何硬件寄存器）
 * 版本   : 2026-12-16  V1.0 首次拆分：环形缓冲 / 行组装 / 指令查表
 ******************************************************************************/
#include "uart_cmd.h"

/* 编译期检查：环形缓冲大小必须是 2 的幂且不超过 256，
 * 否则 uint8_t 下标回绕与掩码计算不成立 */
#if (RINGBUF_SIZE == 0) || (RINGBUF_SIZE > 256) || ((RINGBUF_SIZE & (RINGBUF_SIZE - 1)) != 0)
#error "RINGBUF_SIZE must be a power of 2 and <= 256"
#endif

#define RINGBUF_MASK        ((uint8_t)(RINGBUF_SIZE - 1U))

/* ======================= 环形缓冲区 ======================= */
/* 空出一个位置区分"空 / 满"：实际容量 = RINGBUF_SIZE - 1。
 * 缓冲满时丢"新"字节，保留已经收到的旧数据，并累加 dropped 计数。
 * 并发约定：Put 只在一个中断里调用，Get 只在主循环里调用，
 *           head/tail 各自只有一个写者，所以无需关中断保护。 */
void RingBuf_Init(RingBuf_t *rb)
{
    rb->head    = 0;
    rb->tail    = 0;
    rb->dropped = 0;
}

uint8_t RingBuf_Put(RingBuf_t *rb, uint8_t byte)
{
    uint8_t next;

    next = (uint8_t)((rb->head + 1U) & RINGBUF_MASK);
    if (next == rb->tail)                       /* 满：丢新字节 */
    {
        if (rb->dropped < 0xFFFFU)
        {
            rb->dropped++;
        }
        return 0;
    }
    rb->buf[rb->head] = byte;
    rb->head = next;
    return 1;
}

uint8_t RingBuf_Get(RingBuf_t *rb, uint8_t *byte)
{
    if ((byte == 0) || (rb->tail == rb->head))  /* 空 */
    {
        return 0;
    }
    *byte = rb->buf[rb->tail];
    rb->tail = (uint8_t)((rb->tail + 1U) & RINGBUF_MASK);
    return 1;
}

uint8_t RingBuf_Pending(const RingBuf_t *rb)
{
    return (uint8_t)((rb->head - rb->tail) & RINGBUF_MASK);
}

/* ======================= 行组装 ======================= */
/* 只转换 ASCII 大写字母，其它字符原样保留 */
static char Line_ToLower(char c)
{
    if ((c >= 'A') && (c <= 'Z'))
    {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

/* 空白字符：空格 / 制表符 */
static uint8_t Line_IsBlank(char c)
{
    return (uint8_t)((c == ' ') || (c == '\t'));
}

void LineAsm_Init(LineAsm_t *la)
{
    la->buf[0]  = '\0';
    la->len     = 0;
    la->discard = 0;
}

/* 追加一个字符。
 * 超过 LINE_MAX-1 个字符时整行作废并进入 discard 态，直到调用 LineAsm_End
 * 才重新开始下一行 —— 避免长帧的后半截被当成一条新指令执行。 */
void LineAsm_Put(LineAsm_t *la, char ch)
{
    if (la->discard != 0)
    {
        return;
    }
    if (la->len >= (uint8_t)(LINE_MAX - 1U))
    {
        la->discard = 1;
        la->len     = 0;
        la->buf[0]  = '\0';
        return;
    }
    la->buf[la->len] = Line_ToLower(ch);
    la->len++;
    la->buf[la->len] = '\0';
}

/* 结束当前帧：
 *   超长被丢弃的帧            -> LINE_OVERFLOW
 *   去掉首尾空白后为空        -> LINE_EMPTY
 *   有内容                    -> LINE_OK，结果在 la->buf（小写、'\0' 结尾）
 * 无论哪种情况，调用后行缓冲都回到干净状态，可以接收下一帧。 */
uint8_t LineAsm_End(LineAsm_t *la)
{
    uint8_t start = 0;
    uint8_t end;
    uint8_t i;
    uint8_t out_len;

    if (la->discard != 0)
    {
        la->discard = 0;
        la->len     = 0;
        la->buf[0]  = '\0';
        return LINE_OVERFLOW;
    }

    end = la->len;
    while ((start < end) && (Line_IsBlank(la->buf[start]) != 0))
    {
        start++;
    }
    while ((end > start) && (Line_IsBlank(la->buf[end - 1U]) != 0))
    {
        end--;
    }

    out_len = (uint8_t)(end - start);
    if (start > 0)
    {
        for (i = 0; i < out_len; i++)
        {
            la->buf[i] = la->buf[start + i];
        }
    }
    la->buf[out_len] = '\0';
    la->len     = 0;
    la->discard = 0;
    return (uint8_t)((out_len > 0U) ? LINE_OK : LINE_EMPTY);
}

/* ======================= 指令别名匹配 ======================= */
/* 逐字符比较两个以 '\0' 结尾的字符串，完全相同返回 1 */
static uint8_t Cmd_StrEq(const char *a, const char *b)
{
    while ((*a != '\0') && (*b != '\0'))
    {
        if (*a != *b)
        {
            return 0;
        }
        a++;
        b++;
    }
    return (uint8_t)((*a == '\0') && (*b == '\0'));
}

uint8_t Cmd_Lookup(const CmdAlias_t *table, uint8_t count, const char *line, uint8_t not_found)
{
    uint8_t i;

    if ((table == 0) || (line == 0))
    {
        return not_found;
    }
    for (i = 0; i < count; i++)
    {
        if ((table[i].name != 0) && (Cmd_StrEq(table[i].name, line) != 0))
        {
            return table[i].id;
        }
    }
    return not_found;
}
