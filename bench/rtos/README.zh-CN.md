# POSIX 周期消息检查

[English](README.md)

[`periodic_probe.c`](periodic_probe.c) 使用合成数据验证两个线程之间的 POSIX 消息收发。发送线程通过单调时钟设置 5 毫秒周期，接收线程通过 POSIX 消息队列的实时时钟计算超时。

在支持 POSIX 消息队列的 Linux 上，从仓库根目录使用 C11 编译器运行。

```bash
build_dir="$(mktemp -d)"
cc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror -pthread \
  bench/rtos/periodic_probe.c -lrt -o "$build_dir/periodic_probe"
"$build_dir/periodic_probe"
```

| 工况 | 预期结果 |
| --- | --- |
| 正常 | 按序接收 16 条消息 |
| 重复帧 | 仍接收 16 条有效消息，识别一次重复 |
| 末帧丢失 | 接收 15 条消息后，等待末帧超时 |

全部用例符合预期时，程序输出 `OTLAB RESULT PASS` 并返回 0。每次运行使用独立的消息队列，运行结束后释放队列。此程序无需连接任何飞控硬件。目标板的截止期、采样时间戳和故障注入测试按[实物台架计划](../../assurance/Bench.zh-CN.md)执行。
