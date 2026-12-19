# 拒绝提交后的六自由度运动

[English](README.md) · [仿真入口](../README.zh-CN.md) · [原始结果](../../docs/v012/Results.zh-CN.md)

**低空失站时，最后一条有效指令只能作为对照。** `loss0` 在第 1003 帧返回 `FLIGHT / NO_EXIT`。保持上一条指令，退出后 0.520 s 首次观察到滚转越界，1.215 s 为末个有效样本。下一步超出积分器可用范围，无法判断后续是否穿越地面。

本工具在离线仿真中复制 [B12](../../hardware/sil/bench12.cpp) 和 [M11](../../runtime/src/mission11.cpp) 保留的机体与作动器状态。原任务保持终止，提交数、票据和历史证据均不变。所有分支只用上一条已提交指令和经过的步数来设定请求。仿真真值用于积分和事后判读，没有向机载控制律提供故障真值或假设全机知晓缺票。

## 复现和 CI

从仓库根目录运行，构建和输出均放在仓库外。Windows 可使用根目录说明中的 Zig 配置，执行时加上 `.exe`。

```sh
cmake -S . -B ../ot-motion -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-motion --target triplex_motion test_motion12
ctest --test-dir ../ot-motion -R motion --output-on-failure
../ot-motion/triplex_motion
../ot-motion/triplex_motion --trace loss0 hold > ../ot-motion/hold.csv
../ot-motion/triplex_motion --ground-down-m 2 --steps 400 --substeps 16
```

默认输出九组汇总 CSV。`--trace` 后依次给场景和分支名，输出初始样本及每次积分尝试。默认时域 400 步，即 2 s。时域必须为正，且不能超过场景从退出帧到第 27600 帧前的剩余长度。`--substeps` 取 1 至 16，默认 2，只改变续算的 RK4 子步数。进程返回 0 表示已报告仿真结果，含 `NUMERIC`。参数错误、无可用前缀或时域、输出失败分别返回 2、3、4。

## 三种处置假设

| 分支 | 六路推力请求 | 六个倾角和四路舵面 |
| --- | --- | --- |
| `hold` | 持续保持最后一次提交值 | 保持提交值 |
| `zero` | 从首个未提交区间起全部请求零推力 | 保持提交值 |
| `delay` | 先保持 20 步，即 100 ms，再全部请求零推力 | 保持提交值 |

六路推力请求统一变化是人为选定的对照。实际推力仍由 [F11 模型](../../runtime/src/tilt_plant11.cpp) 的作动器滞后、故障和供电上限决定。`loss0` 采用[台架场景](../../hardware/sil/cases12.cpp)，从第 1000 帧开始持续注入 0 号站失效。`gap` 在第 200 帧仅接收端 4 缺票，`blackout` 同帧十个接收端全部缺票，均返回 `NO_PAIR / DELIVERY`。两种通信注入只持续一帧。续算期间没有新投票或恢复事务，分支对所有端点统一施加，所以这两个场景后续运动相同。实际端点能否一致动作仍需单独验证。

## 默认条件下的结果

局部坐标为北、东、下，机体系为前、右、下。悬停原点下方 0.75 m 的水平面仅为研究假设，沿用 M11 下向位置检查的数值。退出时 `loss0` 的参考点离该平面 2.4452 m，两个缺票场景为 0.7490 m。下表时间均从拒绝帧的起点算起。

| 场景 | 分支 | 首次观测越界 | 终止或穿越时间 | 穿越时向下速度 |
| --- | --- | --- | --- | --- |
| `loss0` | `hold` | 滚转 0.520 s | `NUMERIC`，第 244 步失败 | 未知 |
| `loss0` | `zero` | 垂速 0.680 s | `GROUND`，约 0.888 s | 7.079 m/s |
| `loss0` | `delay` | 垂速 0.765 s | `GROUND`，约 0.987 s | 7.209 m/s |
| `gap`、`blackout` | `hold` | 未观察到 | `HORIZON`，2.000 s | 未穿越 |
| `gap`、`blackout` | `zero` | 未观察到 | `GROUND`，约 0.433 s | 3.806 m/s |
| `gap`、`blackout` | `delay` | 未观察到 | `GROUND`，约 0.533 s | 3.807 m/s |

平面位置会改变结论。将 `--ground-down-m` 改为 2，`gap zero` 在 0.560 s 首次垂速越界，约 0.682 s 穿越，向下速度约 6.242 m/s。模型没有起落架几何、接地响应、地效、障碍物或故障后能源证明。越界后的运动只用于敏感性研究。穿越、没有越界或算到时域结束都不能证明安全着陆。

## 接口和事件

链接 `ot_motion`，包含 [motion12.h](motion12.h)。`c12_init(&r, &bench.flight.plant, &exit_input.world, plane, steps)` 复制初值。`bench.flight.last_command` 是此前提交的指令，`bench.flight.last` 已记录失败尝试。初始化后只读 `r` 的公开字段。在 `r.status == C12_RUNNING` 时，每次调用 `c12_step(&r, &world, &command, substeps)` 推进 5 ms。每步明确给出当期完整的 `F11World`（含持续或解除的故障）和 `F11Actuators`（六站推力 N、倾角 rad、四路舵偏 rad）。调用方可从各端点组合指令，接口不会补票、锁存故障或自行生成控制量。

- 样本 0 对应未提交区间起点。第一个输入的 `input_frame` 等于 `exit_frame`。初始行的续算输入留空。`cmd_*` 记录该步请求，`actual_*` 记录最后有效的实际值。`step` 只统计成功的区间，绝对时刻为 `(exit_frame + step) × 0.005 s`。
- `limit_mask` 逐样本检查滚转绝对值大于 0.40 rad（1）、俯仰大于 0.40 rad（2）、偏航大于 0.70 rad（4）、模型动压大于 225 Pa 且迎角绝对值大于 0.265 rad（8）、垂速绝对值大于 5 m/s（16）。三个姿态角均按绝对值比较。没有继续航迹和高度目标。`first_limit_mask` 保留最早样本上的全部命中位，为 0 时首次时间留空。越界本身不停止积分。
- `GROUND` 表示下向位置达到或超过指定平面。只有 `ground_crossed=1` 才报告穿越时间、向下速度和水平速率。三项由末个区间的位置和速度线性插值得到，机体状态列保留区间末样本。初始已在平面上或下方时不虚构穿越。穿越与时域结束同时出现时优先报告穿越。同一 5 ms 内的越界与穿越顺序无法确认，采样间的短暂越界可能漏检。
- `NUMERIC` 表示积分或新样本不可用。`numeric_attempt_step` 标识失败尝试，轨迹的末行重复最后有效状态和时间。`HORIZON` 表示成功走完指定步数。`INVALID` 表示参数或输入无效。终止后重复调用不推进。

## 核验范围

[C++ 测试](test_motion12.cpp) 用带二次阻力的自由落体解析解核对位置、速度及穿越插值，用 8700 N·m 恒定偏航力矩和 8700 kg·m² 惯量核对偏航角与角速率，用指数衰减核对推力滞后。另检查混合指令、卡滞、边界相等、无效输入、数值失败和原始 B12 状态保持不变。CMake 找到 Python 3.10 以上版本时，CTest 还会用 [check.py](check.py) 从轨迹重算事件并核对九组汇总。可单独执行 `python -B simulation/continuation/check.py ../ot-motion/triplex_motion`。这些核验只覆盖合成模型和结果记录。
