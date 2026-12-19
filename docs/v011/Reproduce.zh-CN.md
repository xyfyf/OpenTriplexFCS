# OpenTriplexFCS v0.11 复现指南

> 此页记录 v0.11。用当前表决器复算时依照 [v0.12 复现方法](../v012/Results.zh-CN.md)，将下文旧版 `compare11.py` 命令换成 `python3 -B tools/transition12.py ../derived`。原始数据保持不变。

[English](Reproduce.md) · [评审结论](Review.zh-CN.md) · [两套分区接口](../../runtime/avionics/README.zh-CN.md) · [时序与数值对照](Portability.zh-CN.md) · [离线评审](Review.html)

## 选择复现深度

- **只看证据**　下载仓库后直接在浏览器打开 `docs/v011/Review.html`。语言切换在右上角。可离线使用。到「试验索引」搜索 `NO_EXIT` 或 `adc-raw`，选择对应命令。到「RTOS 主机」切换候选、故障、计时记录与延迟位置。
- **运行单例**　使用 64 位主机、CMake 3.20+、Ninja 及 GCC、Clang 或 Zig 0.13.0。不需要供应商开发包。C++20 主程序无外部 Python 依赖。
- **重算矩阵**　另需 Python 3.12。除最后一节的独立数值检查与指令仿真外，研究脚本只用标准库。以下均从仓库根目录执行。构建、原始记录与复核目录放在仓库外。每次采集使用新路径，保留上次数据。

## 编译与快速核对

Linux 示例使用 GCC。将 `gcc` 换为 `clang` 时请另建目录。

```sh
b=../triplex-build
cmake -S . -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++ -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build "$b" --parallel 4
ctest --test-dir "$b" --output-on-failure -j 2
"$b/triplex_tilt" nominal --summary
"$b/triplex_tilt" nominal --stride 10 > "$b/nominal.csv"
"$b/host_vxworks653" tilt_checked_pre
"$b/host_integrity178" tilt_checked_post
python3 -B runtime/avionics/run.py --cc g++ --build "$b"
```

Windows 示例使用 PowerShell 7、Zig 0.13.0 和 Python 启动器。每一步核查 `$LASTEXITCODE`。若已激活虚拟环境，可把 `py -3.12` 改为 `python`。

```powershell
$zig = (Get-Command zig.exe).Source
$b = "../triplex-zig"
cmake -S . -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build $b --parallel 4
ctest --test-dir $b --output-on-failure -j 2
& "$b/triplex_tilt.exe" nominal --summary
& "$b/triplex_tilt.exe" nominal --stride 10 > "$b/nominal.csv"
& "$b/host_vxworks653.exe" tilt_checked_pre
& "$b/host_integrity178.exe" tilt_checked_post
py -3.12 -B runtime/avionics/run.py --zig $zig --build $b
```

默认构建保留断言、禁止快速数学优化和浮点融合。`BUILD_TESTING` 须为 `ON` 才有两套主机程序。CTest 注册的测试，含 8 个延迟注入与 6 个启动回归。`run.py` 另做接口编译拒绝、旧版契约和两套主机用例。省略 `--build` 可核查独立编译路径。未提供受控资料时，指定 `--target vxworks653` 或 `--target integrity178` 将以 2 拒绝，绝不转用主机接口。

## 先跑一次反例

```sh
"$b/triplex_tilt" loss0 --onset 5 --summary
"$b/triplex_tilt" loss0 --mass 2100 --onset 5 --summary
"$b/triplex_tilt" nominal --turn -25 --wind-e 4 --stride 10 > "$b/turn.csv"
"$b/triplex_common" legacy step > "$b/step-before.csv"
"$b/triplex_common" guarded step > "$b/step-after.csv"
"$b/triplex_common" guarded datum > "$b/step-drift.csv"
"$b/triplex_pad" locked coupled > "$b/pad-drift.csv"
```

首条为预期停算，在启用 `set -e` 的脚本内请单独处理其退出码。2,400 kg 时，失去 0 号站后提交 1,003 帧，以 `STOP / NO_EXIT` 结束。2,100 kg 时进入 `RETAIN` 并算到终点。两者都没有证明安全着陆。两套主机的 `tilt_checked_pre` 与 `tilt_checked_post` 各发送 7,609 个诊断，只有前者能在切换前丢弃该帧。

[倾转入口](../../runtime/tilt.cpp)的标准输出默认为 CSV，标准错误为 `TILT` 摘要。`--summary` 只保留摘要。`--states` 为每帧 392 字节的二进制流，仅供脚本捕获，勿直接显示在控制台。`--stride` 控制 CSV 步长，不能对二进制流抽样。不要把标准错误混入数据。

| 退出码 | `triplex_tilt` 的含义 |
|---|---|
| 0 | 已达 27,600 帧，仍可能为 `MISS`、`LATENT`、`FORWARD` 等 |
| 2 | 参数错误，可无参数运行查看选项 |
| 3 | 初始化或仿真停算，检查摘要的 `code` 及 `detail` |
| 4 | 输出流错误，丢弃不完整数据 |
| 5 | 离线功率观察器失败，需要调查 |

## 如何读记录

- [倾转汇总](data/tilt.csv)每行一组试验。`id` 是矩阵标识，`arguments` 才是传给可执行程序的参数。`frames` 是提交数。`alert`、`fault`、`abort` 用从 0 开始的帧号，−1 表示没有记录到。发生故障的尝试帧可能没有对应的 CSV 行。`coast` 是停算后独立开环分支的成功步数。
- 轨迹的 `frame=k` 对应帧结束，`time_s=(k+1)×0.005`。位置取北、东和向上高度。共因试验的 `down_m` 向下为正。`--stride 10` 保留 0、10、20 等帧，算完时还输出末帧。末两行间隔可能不足 50 ms。
- 倾转 CSV 有 70 列。`height_ref_m`、`speed_ref_mps` 和 `tilt_ref_deg` 是参考值。`track_mps` 沿航迹，`cross_m` 是横向误差。`t0…t5` 为 N，`a0…a5` 为度，四舵面 `la/ra/lv/rv` 为弧度。`res_t/l/m/n` 分别为推力残差 N、三轴力矩残差 N·m。`votes`、`failed`、`supply_lost` 为位掩码，低位对应 0 号。`z*` 是预测分区功率，`bus*` 是用实际注入条件另算的代理值，均非电气实测。
- [高度](data/height.csv)、[坪面](data/pad.csv)、[失联](data/outages.csv)和[割集](data/cuts.csv)的终止原因、观察窗和策略相互独立。[分区](data/partitions.csv)的 `status` 采用 [P11Status](../../runtime/avionics/apex11.h)。采样有效、诊断发出、仿真状态切换和执行许可是不同事件。本项目没有实机执行许可。

## 重算与核对

以下使用前面的 `b` 变量。Windows 下替换解释器，独立调用程序时加 `.exe`。各条可分开运行。

```sh
python3 -B tools/tilt11.py "$b/triplex_tilt" --jobs 4
python3 -B tools/common11.py "$b/triplex_common" --full
python3 -B tools/pad11.py "$b/triplex_pad" --full --jobs 4
python3 -B tools/outages11.py "$b/triplex_outages"
python3 -B tools/windows11.py "$b" --jobs 4
python3 -B tools/restarts11.py "$b"
python3 -B tools/launch11.py "$b" --out ../launch.csv
python3 -B tools/stalls11.py "$b" --jobs 4 --out ../delays.csv
python3 -B runtime/avionics/paired11.py "$b" --out ../paired.csv
```

第一条跑 88 组回归并验证 20 种非法调用。全量脚本自动增加 1,851 组探索，执行高度、坪面、失联、时钟、重启、供电、静力、集成记录和逐帧检查，末尾测量主机回调耗时。`--repeat 3` 仅指每个完整的计时任务重复三次。上面的 110 组启动试验与 7,720 组延迟定位试验单独执行。后者始终使用封存的 E/F 峰值。

```sh
python3 -B tools/study11.py "$b" --out ../study --jobs 4 --repeat 3
python3 -B tools/evidence11.py --extract ../study --data ../derived
python3 -B tools/compare11.py ../derived
```

`study` 包含 33 条抽样倾转轨迹、17 条高度轨迹、42 条坪面轨迹及 13 张表。`derived` 保留摘要与 [series.json](data/series.json) 的显示数据，常规倾转显示间隔约 0.5 s，部分事件附近为 50 ms。完整 5 ms 时序请用 `arguments` 单独运行并省略 `--stride`。`compare11.py` 校验两份证据，报告允许比较的连续量差异。同工具链可附加 `--strict` 要求计时表及受其影响的清单之外全部字节相同。连续量差异没有物理验收容差。即使摘要相同，逐帧选通也可能不同，见[跨平台试验](Portability.zh-CN.md)。

仅核验仓库记录时无需编译。下面最后一条通过模板和数据重算页面与首页图并检查字节，不会写文件。维护者有意更新页面时才省略 `--check`。

```sh
python3 -B verify.py
python3 -B assurance/verify.py
python3 -B bench/test_check.py
python3 -B tools/evidence11.py
python3 -B tools/check_portability11.py
python3 -B tools/trace11.py
python3 -B tools/view11.py --check
```

## 可选的独立复核

本次使用 NumPy 2.5.5、SciPy 1.18.1 做分配与静力数值复核，mpmath 1.3.0 做高精度数学对照，Unicorn 2.1.4 和 pyelftools 0.33 做大端指令仿真。均为独立开发依赖。请在隔离环境按本地审查流程安装。前两类脚本可改用 `--zig /path/to/zig`。

```sh
python3 -B tools/check_api.py --cxx g++
python3 -B tools/allocation_oracle11.py --cxx g++ --cases 10000 --intervals 2500
python3 -B tools/allocation_oracle11.py --cxx g++ --cases 10000 --intervals 2500 --replay-math
python3 -B tools/math_oracle11.py --cxx g++ --cases 25000
python3 -B runtime/avionics/cross11.py --zig /path/to/zig
```

每种指令集运行 388 组传输向量及两套接口各 24 个分区入口场景。测试对象是大端 Cortex-R5 和 e500mc 指令、编码解码器、分区适配器与计数器应用。未运行商业内核、实际目标板、整套飞控任务或机载总线。不得从测试耗时推算目标机时序。
