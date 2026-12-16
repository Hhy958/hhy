# 单元测试（主机侧）

`test_uart_cmd.c` 测试 `User/uart_cmd.c` 里的三个纯逻辑组件：

- `RingBuf`：环形缓冲（FIFO 顺序、满时丢新字节、回绕、丢弃计数）
- `LineAsm`：行组装（大小写转换、去首尾空白、15 字符上限、超长整帧丢弃）
- `Cmd_Lookup`：指令别名查表（命中 / 未命中 / 空表 / 空前缀不误匹配）

这些代码不访问 STM32 寄存器，可以直接在电脑上编译运行：

```sh
# 有 gcc / clang 时
gcc -std=c99 -Wall -Wextra -Werror test_uart_cmd.c ../User/uart_cmd.c -o test_uart_cmd
./test_uart_cmd

# 有 zig 时（Windows 下可用）
zig cc -std=c99 -Wall -Wextra -Werror test_uart_cmd.c ../User/uart_cmd.c -o test_uart_cmd.exe
./test_uart_cmd.exe
```

全部通过时输出 `uart_cmd unit tests: xx passed, 0 failed` 并返回 0。