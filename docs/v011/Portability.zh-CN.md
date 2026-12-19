# v0.11 时序与数值对照

[English](Portability.md) · [工程评审](Review.zh-CN.md) · [构建与试验](Reproduce.zh-CN.md) · [接口说明](../../runtime/avionics/README.zh-CN.md) · [数据清单](portability/SHA256SUMS)

## 实测耗时与模拟时钟

两次 Windows x86-64 Release 研究均使用 Zig 0.13.0。E 是[本版封存记录](data/elapsed.csv)，F 是[全新构建的复测](portability/repeat.csv)。每次使用两套主机接口，每套 10 个可算完的倾转任务，各重复 3 次，每次 27,600 帧。除计时表及相应校验值外，二次提取的研究文件严格逐字节相同。两批数据均保留，F 的采集与其他计算工作有时间重叠。没有控制后台调度或追踪线程切出原因，不能把差异归于某个供应商或单个进程。

| 记录 | 合计帧数 | 观测最大 | 达到或超过 3.5 ms |
|---|---:|---:|---:|
| E | 1,656,000 | 0.5466 ms | 0 |
| F | 1,656,000 | 48.2413 ms | 722 |

[观察器](../../runtime/avionics/host/stats11.cpp)从帧内第一次 `GET_TIME` 计到 `PERIODIC_WAIT` 或 `STOP_SELF` 入口，用系统单调时钟，包含测试插桩。`peak_frame` 从 0 编号。F 最长一次在 `vxworks653 / tilt_jam / 1` 的第 5,652 帧，约为 5 ms 周期的 9.65 倍。**主机连续运行，模拟释放时刻由脚本提供。** 脚本可以按期提交，同时桌面操作系统上的回调已经超过窗口。这里没有测量实际分区释放抖动、抢占阻塞上界或目标 WCET。

[延迟试验](../../tools/stalls11.py)把两次共 120 个观测峰值和 73 个边界值作为假设的额外暂停，在两帧悬停试验的第二帧分别从释放、读取、计算、提交前或提交中开始施加。每个值用于两套接口、4 个计时模型、5 个位置，合计 [7,720 组](portability/delays.csv)。它只借用了延迟幅值。没有复原真实事件顺序，也没有把一次回调总时长认定为某个操作的实测延迟。

下表仅统计 F 的 60 个峰值，每行 600 组。两个由脚本生成的时钟可分别看到或错过额外暂停。独立试验观察器只对已提交帧判定是否越限。

| 时基 | 按时且未报警 | 未提交 | 提交后报告 | 漏报 |
|---|---:|---:|---:|---:|
| 仅本地钟，能计时 | 64 | 430 | 0 | 106 |
| 两钟均计时 | 64 | 432 | 104 | 0 |
| 本地钟停滞，第二钟计时 | 16 | 480 | 104 | 0 |
| 两钟同时停滞 | 64 | 0 | 0 | 536 |

双钟检查保留了部分保守拒绝，并没有防止所有越限提交。`reported_after` 类包括受预留量触发的报告。两个时钟若同源，同步暂停时依然可能一致。微秒刻度接口只用本地钟时，额外启动延迟 150,001 ns 使启动时刻变成 250,001 ns，向下取整后读成 250,000 ns。同样，额外读取延迟 1,720,001 ns 掩盖 2,000,001 ns 的真实样本年龄。启用分离时钟和保守裕量后，这两例均在提交前拒绝。

```sh
b=../triplex-build
"$b/window_integrity178" --delay 0 0 150001
"$b/window_integrity178" --delay 1 0 150001
"$b/window_vxworks653" --delay 1 4 48241300
python3 -B tools/stalls11.py "$b" --jobs 4 --out ../placements.csv
```

`--delay` 后依次为上表模式 0 至 3、检查点 0 至 4 和附加纳秒数。返回字段按 `fixture,status,cause,point,committed,discarded,diagnostics,after_commit,breach,hm,checked` 排列。`breach` 的 1、2、4、8 位值对应启动、样本年龄、完成计算和最终提交，未提交帧不记越限。具体试验还需要在真实平台记录中断时间、共同授时依赖和下游的独立许可检查。

## 汇总相同仍可能选中不同通道

以下比较 Windows Zig 0.13.0 和 Ubuntu 24.04 上 GCC 13.3 的 x86-64 Release 主机程序。两者均禁用快速数学与乘加融合。先比较[仓库研究数据](data/SHA256SUMS)与同一生成器提取的 Linux 记录。1,939 条倾转摘要的类别、终止原因和已提交帧数相同。[18 个场景的 35 个连续值](portability/summary_diff.csv)有末位差异。接着比较原始状态流。

1. **同一构建内**　[主机核对](data/paired.csv)与 [GCC 核对](portability/paired_gcc.csv)均显示，每个分区场景的两套接口与直接运行的相同长度前缀完全一致。19 个分区场景引用 12 次直接运行，部分前缀重复。每套 332,429 帧。单帧是 [8 个大端无符号 32 位整数和 45 个大端 binary64](../../runtime/avionics/paired11.py)，总计 392 字节。
2. **两个构建间的同一子集**　[逐字段表](portability/paired_fields.csv)中，8 个离散量全部一致，7,080,556 个浮点单元不同，位置分量最大差 2.61×10⁻¹⁰ m。不能把这 19 个用例推广到全量矩阵。
3. **全量逐帧**　[系统数学库](portability/system.csv)下，比较 49,224,461 个已提交帧。1,132,417,419 个浮点单元不同，包含零的符号检查。除 `selected` 外的 7 个离散量均相同。25 帧选中了不同通道。绝对差按单个分量求最大值。

| 场景及命令参数 | 不同选通帧数 | 首帧 | 最大推力请求差 |
|---|---:|---:|---:|
| `loss2-35` · `loss2 --onset 35` | 8 | 27,455 | 12.49052 N |
| `lag-55` · `loss2 --onset 38 --thrust-tau 0.25` | 17 | 27,212 | 14.40113 N |

[25 条事件](portability/selection.csv)均在 2 号站失效、`votes=7` 且保持前飞时出现。两条轨迹都以 `FORWARD` 结束。[选通算法](../../runtime/src/mission11.cpp)在三对相容时比较距离和，严格按更小的分数改选。接近并列时微小的数值变化可以改变整组指令的来源。默认路径和反例均保留。该差异尚未得到可接受性评价。

## 可选的有界回放

启用 `OPENTRIPLEX_REPLAY_MATH` 仅为研究数值复现。默认关闭。保持原控制增益、分配目标和投票规则。[有界实现](../../runtime/src/replay_math11.h)要求直接 binary64 求值，采用缩放范数、三角约化、多项式和半角化简。`sin/cos` 输入限 ±8 rad，`tan` 限 ±1 rad，`asin` 限 ±1，`atan2/hypot` 接受有限输入。超出限定的三角输入返回 NaN。仍依赖主机的开方、舍入、编译器和浮点环境。该实现只用于主机回放，外部平台编译拒绝其开关。

[本次回放](portability/replay.csv)的两套构建在全部 1,939 个场景中，49,224,461 个已提交帧逐字节相同。只对比两个开启回放的构建，未要求与系统数学库路径逐字节相同。结果不能证明正确舍入、任意平台可复现或物理精度。

[高精度复核](../../tools/math_oracle11.py)采用 80 位十进制参考和 25,315 组输入，对六个函数计算 `abs(error) / max(1, abs(reference))`，最大 3.8834×10⁻¹⁶。[分配器复核](../../tools/allocation_oracle11.py)中，10,000 个 BVLS 问题的最大归一化解差在系统路径和回放路径分别为 5.25×10⁻¹⁰、4.37×10⁻¹⁰。另 2,500 个区间问题的最大端点差均为 6.91×10⁻¹¹ N。以上为抽样对照。

## 重新比较

两套可执行程序须能在同一测试环境启动。下面为 Linux 上的 GCC 和 Clang 示例。重现原跨系统对照时，分别按[构建指南](Reproduce.zh-CN.md)生成 Windows 和 Linux 程序，用支持 Windows 程序互操作的 WSL 执行比较脚本，`a` 指向 Windows 目录，首个可执行文件名带 `.exe`，`b` 指向 Linux 目录。不同工具链、数学库和运行环境可能产生不同差异。

```sh
for cc in gcc clang; do
  d="../replay-$cc"
  cxx=g++
  if [ "$cc" = clang ]; then cxx=clang++; fi
  cmake -S . -B "$d" -G Ninja -DCMAKE_CXX_COMPILER="$cxx" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
  cmake --build "$d" --parallel 4
done
a=../replay-gcc
b=../replay-clang
python3 -B tools/events11.py "$a/triplex_tilt" "$b/triplex_tilt" --out ../events.csv
python3 -B tools/portability11.py "$a/triplex_tilt" "$b/triplex_tilt" --jobs 4 --strict --out ../fixed.csv
python3 -B tools/portability11.py "$a/triplex_tilt" "$b/triplex_tilt" --jobs 4 --strict --full --out ../all.csv
```

改为 `OFF` 并另用新目录及输出文件复核系统路径。`events11.py` 只跑两条反例。`portability11.py` 默认 88 组，`--full` 扩展到 1,939 组。先写 CSV，帧数、终止、类别或离散值不同返回 3。加 `--strict` 时，仅浮点数不同返回 4。表中 `d_*` 统计不同单元数，`first_discrete` 和 `frame_*` 用 −1 表示没有对应事件。全量比较只保留摘要，不写出每帧流。

```sh
python3 -B runtime/avionics/paired11.py "$a" --streams ../streams-a
python3 -B runtime/avionics/paired11.py "$b" --streams ../streams-b
python3 -B runtime/avionics/differential11.py ../streams-a ../streams-b --out ../fields.csv
python3 -B tools/check_portability11.py
```

`paired11.py` 在各自原生系统运行，随后将两个目录交给同一个对照脚本。每批保留约 130 MB 的已核对前缀与摘要。若仅需摘要用 `--out ../pairs.csv` 代替 `--streams`。对独立提取的研究目录，可执行 `python3 -B tools/compare11.py ../derived --out ../summary-diff.csv`。最后一条记录校验命令只核对封存数据、完整性和关键反例。重新运行程序才能得到新的执行证据。
