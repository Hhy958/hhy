/******************************************************************************
 * 文件名 : test_uart_cmd.c
 * 说明   : uart_cmd 模块的主机侧单元测试（在电脑上运行，不依赖 STM32 硬件）
 *
 * 编译运行（任选一种 C 编译器）：
 *   gcc  -std=c99 -Wall -Wextra -Werror test_uart_cmd.c ../User/uart_cmd.c -o test_uart_cmd
 *   zig  cc -std=c99 -Wall -Wextra -Werror test_uart_cmd.c ../User/uart_cmd.c -o test_uart_cmd.exe
 * 全部通过时返回 0，否则返回 1。
 ******************************************************************************/
#include <stdio.h>
#include <string.h>
#include "../User/uart_cmd.h"

static int s_pass = 0;
static int s_fail = 0;

/* 简单断言：失败时打印文件行号和表达式，继续跑完所有用例 */
#define CHECK(cond)                                                     \
    do {                                                                \
        if (cond) { s_pass++; }                                         \
        else { s_fail++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } \
    } while (0)

/* 测试用指令别名表 */
static const CmdAlias_t TEST_TABLE[] =
{
    { "1",      1U },
    { "red",    1U },
    { "2",      2U },
    { "green",  2U },
    { "?",      5U },
    { "echo on", 7U }
};
#define TEST_TABLE_NUM  ((uint8_t)(sizeof(TEST_TABLE) / sizeof(TEST_TABLE[0])))

/* ======================= 环形缓冲 ======================= */
static void Test_RingBuf_Basic(void)
{
    RingBuf_t rb;
    uint8_t v = 0;

    RingBuf_Init(&rb);
    CHECK(RingBuf_Pending(&rb) == 0);
    CHECK(RingBuf_Get(&rb, &v) == 0);           /* 空时取不到 */
    CHECK(RingBuf_Put(&rb, 'A') == 1);
    CHECK(RingBuf_Pending(&rb) == 1);
    CHECK(RingBuf_Get(&rb, &v) == 1);
    CHECK(v == 'A');
    CHECK(RingBuf_Get(&rb, &v) == 0);           /* 取完又变空 */
    CHECK(RingBuf_Get(&rb, 0) == 0);            /* 空指针保护 */
}

static void Test_RingBuf_Full(void)
{
    RingBuf_t rb;
    uint8_t v = 0;
    uint16_t i;

    RingBuf_Init(&rb);
    /* 可用容量 = RINGBUF_SIZE - 1 = 63 */
    for (i = 0; i < (RINGBUF_SIZE - 1U); i++)
    {
        CHECK(RingBuf_Put(&rb, (uint8_t)i) == 1);
    }
    CHECK(RingBuf_Pending(&rb) == (RINGBUF_SIZE - 1U));
    CHECK(RingBuf_Put(&rb, 0xEE) == 0);         /* 满了：丢新字节 */
    CHECK(RingBuf_Put(&rb, 0xEF) == 0);
    CHECK(rb.dropped == 2U);                    /* 丢弃计数 */
    CHECK(RingBuf_Pending(&rb) == (RINGBUF_SIZE - 1U));

    /* 旧数据保持完整且顺序不变 */
    for (i = 0; i < (RINGBUF_SIZE - 1U); i++)
    {
        CHECK(RingBuf_Get(&rb, &v) == 1);
        CHECK(v == (uint8_t)i);
    }
    CHECK(RingBuf_Get(&rb, &v) == 0);
}

static void Test_RingBuf_Wrap(void)
{
    RingBuf_t rb;
    uint8_t v = 0;
    uint8_t i;

    RingBuf_Init(&rb);

    /* 先写 40 个，再读 30 个 -> 读指针前移，触发回绕 */
    for (i = 0; i < 40U; i++)
    {
        CHECK(RingBuf_Put(&rb, i) == 1);
    }
    for (i = 0; i < 30U; i++)
    {
        CHECK(RingBuf_Get(&rb, &v) == 1);
        CHECK(v == i);
    }
    CHECK(RingBuf_Pending(&rb) == 10U);

    /* 再写 40 个（跨过缓冲区末尾回绕） */
    for (i = 0; i < 40U; i++)
    {
        CHECK(RingBuf_Put(&rb, (uint8_t)(100U + i)) == 1);
    }
    CHECK(RingBuf_Pending(&rb) == 50U);

    /* 先读出剩下的 30..39，再读新写的 100..139 */
    for (i = 30U; i < 40U; i++)
    {
        CHECK(RingBuf_Get(&rb, &v) == 1);
        CHECK(v == i);
    }
    for (i = 0; i < 40U; i++)
    {
        CHECK(RingBuf_Get(&rb, &v) == 1);
        CHECK(v == (uint8_t)(100U + i));
    }
    CHECK(RingBuf_Get(&rb, &v) == 0);
}

/* ======================= 行组装 ======================= */
static void Test_Line_Basic(void)
{
    LineAsm_t la;

    LineAsm_Init(&la);
    CHECK(LineAsm_End(&la) == LINE_EMPTY);      /* 空行不执行 */

    LineAsm_Put(&la, '1');
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "1") == 0);

    /* 大写转小写 */
    LineAsm_Put(&la, 'R');
    LineAsm_Put(&la, 'e');
    LineAsm_Put(&la, 'D');
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "red") == 0);

    /* 去首尾空格和制表符，内部空格保留 */
    LineAsm_Put(&la, ' ');
    LineAsm_Put(&la, '\t');
    LineAsm_Put(&la, 'E');
    LineAsm_Put(&la, 'c');
    LineAsm_Put(&la, 'h');
    LineAsm_Put(&la, 'o');
    LineAsm_Put(&la, ' ');
    LineAsm_Put(&la, 'O');
    LineAsm_Put(&la, 'n');
    LineAsm_Put(&la, ' ');
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "echo on") == 0);

    /* 只有空白 -> 视为空行 */
    LineAsm_Put(&la, ' ');
    LineAsm_Put(&la, '\t');
    LineAsm_Put(&la, ' ');
    CHECK(LineAsm_End(&la) == LINE_EMPTY);

    /* 结束一次后缓冲已清空，可以收下一行 */
    CHECK(LineAsm_End(&la) == LINE_EMPTY);
    LineAsm_Put(&la, 'x');
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "x") == 0);
}

static void Test_Line_MaxLen(void)
{
    LineAsm_t la;
    uint8_t i;

    LineAsm_Init(&la);

    /* 正好 LINE_MAX-1 = 15 个字符：合法 */
    for (i = 0; i < (LINE_MAX - 1U); i++)
    {
        LineAsm_Put(&la, 'a');
    }
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strlen(la.buf) == (LINE_MAX - 1U));
}

static void Test_Line_Overflow(void)
{
    LineAsm_t la;
    uint8_t i;

    LineAsm_Init(&la);

    /* 16 个字符超长：整帧丢弃，后半截不能当成新指令 */
    for (i = 0; i < (LINE_MAX - 1U); i++)
    {
        LineAsm_Put(&la, 'b');
    }
    LineAsm_Put(&la, 'b');                      /* 第 16 个 -> 进入丢弃态 */
    LineAsm_Put(&la, '1');                      /* 超长帧的尾巴：必须被丢掉 */
    LineAsm_Put(&la, '2');
    CHECK(LineAsm_End(&la) == LINE_OVERFLOW);
    CHECK(strcmp(la.buf, "") == 0);
    CHECK(la.len == 0);
    CHECK(la.discard == 0);

    /* 下一帧恢复正常 */
    LineAsm_Put(&la, '1');
    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "1") == 0);
}

/* ======================= 指令查表 ======================= */
static void Test_CmdLookup(void)
{
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "1", 0U) == 1U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "red", 0U) == 1U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "green", 0U) == 2U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "?", 0U) == 5U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "echo on", 0U) == 7U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "echo", 0U) == 0U);    /* 不能前缀误匹配 */
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "re", 0U) == 0U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "", 0U) == 0U);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, "xyz", 9U) == 9U);     /* 未命中返回调用方给的默认值 */
    CHECK(Cmd_Lookup(0, 0U, "red", 9U) == 9U);                          /* 空表保护 */
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, 0, 9U) == 9U);         /* 空串保护 */
}

/* ======================= 端到端：收字节 -> 拼行 -> 查指令 ======================= */
static void Test_Frame_EndToEnd(void)
{
    RingBuf_t rb;
    LineAsm_t la;
    uint8_t v = 0;
    const char *frame = "  ReD \r\n";
    const char *p;

    RingBuf_Init(&rb);
    LineAsm_Init(&la);

    /* 模拟串口中断逐字节写入（这里直接调用 Put） */
    for (p = frame; *p != '\0'; p++)
    {
        CHECK(RingBuf_Put(&rb, (uint8_t)*p) == 1);
    }

    /* 模拟主循环取字节拼行：回车/换行当分隔符 */
    while (RingBuf_Get(&rb, &v) != 0)
    {
        if ((v == '\r') || (v == '\n'))
        {
            continue;
        }
        LineAsm_Put(&la, (char)v);
    }

    CHECK(LineAsm_End(&la) == LINE_OK);
    CHECK(strcmp(la.buf, "red") == 0);
    CHECK(Cmd_Lookup(TEST_TABLE, TEST_TABLE_NUM, la.buf, 0U) == 1U);
}

int main(void)
{
    Test_RingBuf_Basic();
    Test_RingBuf_Full();
    Test_RingBuf_Wrap();
    Test_Line_Basic();
    Test_Line_MaxLen();
    Test_Line_Overflow();
    Test_CmdLookup();
    Test_Frame_EndToEnd();

    printf("uart_cmd unit tests: %d passed, %d failed\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}