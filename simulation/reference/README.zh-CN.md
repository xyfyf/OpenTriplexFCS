# 分布式仿真的独立数值复算

[English](README.md) · [仿真入口](../README.zh-CN.md) · [拒绝提交后的开环对照](../continuation/README.zh-CN.md)

[检查器](check.py)核对每个端点实际交付的指令能否产生轨迹中的六自由度运动。使用 Python 3.10 或更高版本及标准库，无需调用 C++ 动力学程序。它复用[场景格式检查](../distributed/profile13.py)，单独计算失站和限推时序、端点指令组合、作动器响应和刚体运动。

## 复现

在仓库根目录执行。下面的前 3 行用于从源码生成一条轨迹。已有场景与对应的 UTF-8 JSONL 时可直接运行后两行。Windows 构建可按根目录说明指定 Zig，运行节点时加 `.exe`，用 PowerShell 7.4 以上版本重定向以保留原始字节。

```sh
cmake -S . -B ../ot-reference -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-reference --target triplex_node
python -B simulation/distributed/execute.py ../ot-reference/triplex_node simulation/distributed/cases/loss-during-climb.json > ../ot-reference/trace.jsonl
python -B simulation/reference/check.py simulation/distributed/cases/loss-during-climb.json ../ot-reference/trace.jsonl
python -B -m unittest discover -s simulation/reference -v
```

退出码 0 表示数值核对通过，标准输出为一行 JSON。退出码 1 表示格式或计算不一致，错误信息会给出可定位的帧和首个不符项。退出码 2 表示调用方式或文件读写出错。检查器只读输入，逐行处理，单行上限 64 KiB。

### 复现延迟更新

沿用上面的构建目录，单独复制一份单站不同来源场景，将指令切换时刻设为 3,400 µs。副本保留原检查点，请使用尚未创建的输出路径。

```sh
python -c "import json, pathlib as p; c=json.loads(p.Path('simulation/distributed/cases/station-split.json').read_bytes()); c.update(id='split-3400', latch_us=3400); json.dump(c, open('../ot-reference/split-3400.json', 'x'))"
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400.json --out ../ot-delayed
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400.json --verify ../ot-delayed
python -B simulation/reference/effects.py ../ot-delayed/split-3400
```

Linux GCC Release 对照中，225 帧全部完成复算。100 帧窗内的位置、角速度与推力分量峰值误差约为 2.41e-11 m、1.25e-11 rad/s 和 1.74e-7 N。步末力矩最小距离的峰值出现在第 200 帧，为 1.711 N·m。忽略延迟后，第 0 帧垂速即不符合记录。改变切换时刻也会影响可用报文和后续闭环指令，与默认运行之间的差异包含这些影响。

### 改变实际推力的响应速度

`thrust_tau_ms` 是可选的 45 至 250 之间的整数，省略时使用 45 ms。六个站在整次运行中共用这一时间常数。机体模型、审计和独立复算使用该参数。控制通道和接收端不会收到这个值，仍可对运动状态和作动器反馈的变化作出响应。

目标推力恒为 `U`、起始推力为 `T`、时长 `dt` 以秒计时，参考解为 `U + (T − U) exp(−dt / τ)`，其中 `τ = thrust_tau_ms / 1000`。失效站从帧首起目标推力为零。若帧内锁存新指令，第二段从锁存时已经达到的实际推力继续计算，前后两段共用相同的时间常数。倾转和舵面动态以及下表数值容差均保持不变。

下例保留单站不同来源场景的原检查点，同时设置 120 ms 的时间常数与 3,400 µs 的锁存时刻。

```sh
python -c "import json, pathlib as p; c=json.loads(p.Path('simulation/distributed/cases/station-split.json').read_bytes()); c.update(id='split-3400-120', latch_us=3400, thrust_tau_ms=120); json.dump(c, open('../ot-reference/split-3400-120.json', 'x'))"
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400-120.json --out ../ot-slow
python -B simulation/distributed/run.py --build ../ot-reference --case ../ot-reference/split-3400-120.json --verify ../ot-slow
python -B simulation/reference/effects.py ../ot-slow/split-3400-120
```

Linux GCC Release 对照中，225 帧均通过复算。100 帧窗内的推力分量峰值误差约为 3.05e-9 N，步末力矩最小距离的峰值为 0.813 N·m，出现在第 215 帧。`effects.py` 在每帧内对拼出的实际请求和全部备选提案使用相同的时间常数。比较不同运行时，结果还包含后续请求和表决变化的影响。

### 临时限制可用推力

`station-cap` 事件按 `stations` 位掩码（1–63）为各站设置物理推力目标上限。`thrust_n` 取 1 至 6999 的整数，单位 N。例如 `{"kind":"station-cap","start":10,"end":20,"stations":9,"thrust_n":2500}` 在第 10 至 19 帧把 0 号和 3 号站的推力目标限制到 2500 N。同一站的 `station-cap` 和 `station-loss` 事件合计最多同时生效一个，区间可以首尾相接。

上限从帧首生效。若延迟锁存，前后两段分别取本段请求和当前上限的较小值。实际推力仍按原时间常数变化，降额刚开始时可能高于新上限。下帧沿用端点锁存的原请求，解除降额时也一样。只有机体接收上限，提案、表决和 `command` 仍记录原始请求。检查器从场景独立重建每帧上限，供单步和连续窗口两种复算使用。

## 如何比较

每帧 5 ms。按 `end` 中 0 至 5 号端点的推力、倾角和 6 至 9 号端点的舵偏重组 16 项请求，要求与 `command` 完全相同。每个站点事件在区间 `[start, end)` 内生效，`station-loss` 将选中站的推力目标置零。初态取合成悬停平衡。所有成功帧都做两组比较，长任务同样逐帧核对。

省略 `latch_us` 时，整帧 5 ms 均使用当前请求。显式指定时只接受 3,200 至 4,999 之间的整数。以帧首为零点、微秒为单位，`[0, latch_us)` 继续使用前一帧的完整请求，`[latch_us, 5000)` 使用当前请求。第 0 帧的旧请求为悬停配平，各站推力为 2,400 × 9.80665 / 6 N，所有角度为零。两段均使用本帧的物理失站掩码和推力上限。切换时实际作动器状态连续，实测值不能代替保存的目标值。机体状态、越界位与假设平面穿越均在完整帧末核对。

- `peaks.single` 从前一个已记录样本重算一步，便于定位最早的局部偏差。
- `peaks.window` 在第 0、100、200 等帧开始时重置状态初值。启用延迟时，第 100 帧开头仍沿用第 99 帧的目标值。窗内最多连续推演 100 步，即 0.5 s，期间输入记录的请求以及场景的失站掩码和推力上限。末尾不足一窗也核对。两组峰值给出最大分量绝对误差、从零开始的帧号和组内分量编号。
- `max_abs_at_window_step` 分别汇集各窗第 1、10、50、100 步的位置、角速度与推力分量最大误差。各步最大值可能来自不同的窗，误差也可能回落。
- 检查帧序、四元数模长、执行器范围和状态对应的越界位。`GROUND` 检查下向位置是否达到悬停原点下方 0.75 m 的假设平面。`HORIZON` 检查是否到达规定帧数。`NUMERIC` 要求保留上次有效样本，且单步复算预测机体超出模型有效域。失败尝试计入 `attempts`，不计入 `compared`。无法独立确认的数值失败会被报告为不一致。

## 数值方法与边界

[Python 实现](dynamics.py)用方向余弦矩阵在北东地系与前右下机体系间转换，按来流和法向分解机翼载荷，用作用臂叉乘推力并计入反扭矩，用角动量叉乘项计算转动耦合。作动器分段解析求解限速区与指数区，失效站的推力目标置零。刚体用三阶段三阶 Kutta 法。[C++ 实现](../../runtime/src/tilt_plant11.cpp)对刚体和作动器一起做四阶 Runge–Kutta 积分。本实验两种方法各对每个非空时段取两个子步，默认每帧两个子步，加入延迟后每帧四个子步。每个子步结束均检查数值有效域。

下表是数值回归的绝对容差。姿态角差按整圈折返，四元数按记录的符号逐分量比较。容差给积分截断、作动器越过限速切换点和浮点舍入留有余量，不能当作飞机允许偏差或有保证的误差上界。

| 量 | 单步 | 100 步窗内每步 |
| --- | ---: | ---: |
| 位置 m | 1e-7 | 1e-5 |
| 速度 m/s | 2e-6 | 1e-4 |
| 四元数 | 1e-7 | 2e-5 |
| 角速度 rad/s | 1e-6 | 1e-4 |
| 比力 m/s² | 1e-4 | 2e-3 |
| 推力 N | 2e-4 | 1e-3 |
| 倾角 rad | 2e-6 | 1e-5 |
| 舵偏 rad | 2e-5 | 1e-4 |
| 动压 Pa | 3e-4 | 5e-2 |
| 滚转、俯仰、偏航 rad | 1e-6 | 2e-4 |

## 混合指令对力矩有多大影响

先按[分布式指南](../distributed/README.zh-CN.md)生成并复核 `../ot-all`，再运行

```sh
python -B simulation/reference/effects.py --review ../ot-all
python -B simulation/reference/effects.py ../ot-all/station-split ../ot-all/isolated-view
```

[对照工具](effects.py)在每一帧从相同的机体和作动器状态出发，分别施加实际拼出的指令和各条已发送的完整提案。保持失站和推力上限条件不变，独立积分 5 ms。分别计算六站原始推力请求、步末三轴总力矩和角速度的欧氏距离。每一项先在提案中取最小值，再在各帧取最大值。三个最近的提案可能来自不同通道。无提案时跳过该帧，整段无对照时峰值为空。积分出域时拒绝报告。

启用延迟时，所有备选分支在切换前都使用实际记录的上一条请求，仅在余下时段换用各自的提案。没有提案的帧仍把拼出的保持指令带入下一帧。推力指标直接比较请求值，力矩和角速度指标计入作动器滞后。下表四项回归使用默认时序。

| 场景 | 步末力矩最小距离的最大值 | 首次达到该值的帧 |
|---|---:|---:|
| `station-split` | 5.165 N·m | 200 |
| `isolated-view` | 0 N·m | 全程相同 |
| `gap-strict` | 120.795 N·m | 797 |
| `gap-revalidate` | 2.225 N·m | 200 |

这是从各自已记录状态出发的单步比较。不同帧不会串成一条替代航线，无法据此确定累计姿态误差、控制余度或安全限值。对照前先运行原批次的 `--verify`。单独运行此工具不会重做整个回执和原轨迹的验证。

## 可以验证什么

在[爬升失站场景](../distributed/cases/loss-during-climb.json)中重算 1,528 帧，末态为 `GROUND`。100 步窗内位置、角速度和推力分量最大误差约为 5.76e-9 m、4.72e-9 rad/s 和 1.24e-4 N。换用[单站不同来源场景](../distributed/cases/station-split.json)可检查第 200 帧混合指令。不同平台的末位可能有差异。

[单测](test_reference.py)包括单站力矩方向、水平来流、含二次阻力的自由落体、恒定偏航力矩、失站推力衰减、限速切换、积分收敛，以及伪造角速度、推力和逐步累积偏差的反例。

两套计算共享默认 2400 kg 质量、零重心偏移、惯量、几何、重力、静风、空气密度、气动力方程和作动器系数。仅覆盖默认直线任务、物理失站和推力降额。传感器与通信故障通过已交付的指令起作用。检查器没有复算投票、估计器或控制律，也不核对场景的预期检查点。若记录的端点输出和整条轨迹一起被一致修改，单独复算运动无法确认指令来源。模型没有地效或接地动力学。计算一致只能支持软件交叉核对，不能证明实物精度、持续可控或安全着陆。
