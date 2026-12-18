# 两批本地软件在环记录的对照

[English](README.md) · [分布式仿真](../distributed/README.zh-CN.md) · [运动复算](../reference/README.zh-CN.md)

[compare.py](compare.py) 逐帧检查两个已有结果目录，例如同一套仿真分别在两种主机上生成的记录。所选场景都要比对**摘要的 104 列**。含 `descent` 的场景还要直接比对诊断、端侧组装后的命令和偏航角。回执未经签名，无法据此证明记录来源、飞机安全性或模型的物理精度。

## 离线复现

在可信仓库根目录使用 Python 3.10 或更高版本。显式传入两个不同的目录，每个目录的直接子项应为对应的场景目录。实验室输出选 `records`， [失站时刻研究](../sensitivity/README.zh-CN.md)选 `runs`。

```sh
python -I -B -S simulation/comparison/compare.py ../lab-a/records ../lab-b/records
python -I -B -S simulation/comparison/compare.py ../study-a/runs ../study-b/runs
python -B -S simulation/comparison/test_compare.py
```

前两条命令只读现有记录，仅使用标准库和可信的项目模块。工具不创建子进程，不执行任何一侧的引擎，也不从记录内容中提取待执行的命令或待读取的路径。[单测](test_compare.py)在临时目录生成合成样本。

退出码 0 时打印一行 JSON，给出场景数、帧数、各终止状态计数、精确比较的列数、两侧引擎摘要是否相同，以及各实数列的绝对差峰值。退出码 1 表示输入无效、发生变更或结果不一致，2 表示调用方式有误。诊断使用固定文案，能定位时给出按目录名排序后从 1 开始的场景序号，以及从 0 开始的帧号。输出不回显输入名、路径、原始字段值、哈希或解析器报错。对照结果请保留在本地。

## 检查范围

1. [记录布局检查](../records.py)拦截链接、Windows 重解析点和非常规记录文件。两侧场景集合必须一致且非空。每个场景提供 `scenario.json`、`receipt.json`、`summary.csv` 和 `trace.jsonl`。对照结束后再次比对文件元数据。对照期间请保持两侧目录静止，元数据快照无法锁定文件系统。
2. 对应场景的文件字节必须相同。每一侧所有回执中的引擎摘要必须一致，两侧引擎可以不同。所有回执均须列出同一组工具摘要、通过的主机进程审计及匹配的运动复算覆盖范围。当前工具集合包含[下降校验器](../distributed/descent_check.py)。旧批次若格式兼容且当前读取器能复现其观测，也可成对比较。
3. 可信的[投票审计器](../distributed/audit.py)按帧序读取每条轨迹，重建观测统计和规范 CSV 的哈希。对照工具核对每侧场景、轨迹、原始摘要表的 SHA-256 及场景预期的终止状态和帧数，随后按序逐行核对两侧 CSV，拒绝缺行、多行和格式错误。内存中只保留按场景记录的元数据、有界审计状态及累计峰值。
4. 全部 94 个离散列须完全一致，包括帧序、掩码、局部票集、选源、保持和重启信息。其余 10 列须为有限实数。绝对差等于下表阈值时允许通过，不使用相对容差，也不预先舍入。

| 摘要列 | 绝对差上限 |
|---|---:|
| `peak_force_residual_n` | 1e-8 N |
| `peak_moment_residual_nm` | 1e-8 N·m |
| `height_m`、`height_error_m`、`peak_down_error_m`、`raw_error_m` | 1e-10 m |
| `down_mps` | 1e-11 m/s |
| `roll_rad`、`pitch_rad`、`tilt_rad` | 1e-12 rad |

这些阈值用于检查主机浮点运算差异。例如，一次覆盖 34 个场景、109,398 帧的双平台对照中，力矩残差和高度的绝对差峰值分别为 1.03e-11 N·m 和 1.21e-12 m。这项观测不能作为硬件容差或通用数值误差上界。

## 下降试验的附加检查

两侧各自的审计通过后，工具对含 `descent` 的场景再次逐行读取两条轨迹，限制单行长度，复核帧序、长度和两侧的 SHA-256。先按同一帧、同一通道或命令下标逐项比较，再统计差值峰值。因此，即使摘要行和峰值完全一致，不同通道间调换数值也可能被检出。

- `descent` 的三个通道逐一核对是否发包，`null` 的位置必须一致。每个已发包样本的候选掩码、连续计数、激活掩码和加速度有效位都须为完全一致的整数。
- 启用 `coast_ms` 时，每帧核对三路 `coast`，包括未发包的时刻。有效位、外推持续帧数和采用位都须为完全一致的整数。估计无效时，仍核对上报的零值。
- 启用 `coast_control` 时，逐路核对正常控制是否采用临时向下位置，并比较每对非空值。`coast` 内的采用位单独表示确认当帧是否用外推高度计算下降参考值。确认帧和激活期间，正常控制的临时位置均须为空。
- [恢复试验](../descent/Recovery.zh-CN.md)的 `rate_backup` 要求逐帧逐路核对全部七个整数状态，另比较两项垂速。`rate_backup_frames` 统计含备份字段的帧，`rate_backup_uses` 统计实发提案中使用备份的通道帧。
- 逐项比较端侧投票、保持和限幅后的 16 项 `command`。这些值表示执行器请求。偏航角直接比较 `plant[38]` 的弧度值，不对差值做角度折返。

| `descent.max_abs` 附加字段 | 绝对差上限，含边界 |
|---|---:|
| `accel_mps2`、`abs_accel_residual_mps2` | 1e-11 m/s² |
| `predicted_roll_rate_change_radps`、`observed_roll_rate_change_radps` | 1e-12 rad/s |
| `reference_mps`、`coast_velocity_mps` | 1e-11 m/s |
| `integrated_mps`、`backup_mps` | 1e-11 m/s |
| `coast_down_m`、`coast_control_down_m` | 1e-10 m |
| `command_thrust_n`（六站推力） | 1e-8 N |
| `command_tilt_rad`（六站倾角）、`command_surface_rad`（四个舵面）、`yaw_rad` | 1e-12 rad |

原 JSON 字段和 CSV 列布局保持不变。仅当所选场景含下降试验时，输出才增加 `descent` 对象。其中 `cases` 和 `frames` 只统计下降试验，`lane_samples` 为三路非空发包样本的总数。`coast_frames` 按帧统计含外推遥测的帧数，每帧只计一次，与估计是否有效无关。`max_abs` 仅列出实际比较过的量，各类命令的峰值覆盖该类的所有执行器。

所选场景中只要有一项启用 `coast_control`，该对象还会给出含此字段的总帧数 `coast_control_frames`，以及各通道实际采用临时位置的总次数 `coast_control_samples`。采用次数为零时，峰值表不列出 `coast_control_down_m`。

## 结论范围

工具比较的是**两批回执自己声明的摘要**，无法鉴别生成工具或二进制文件的真实性。这里只检查运动复算报告的结构与覆盖范围，没有重做独立积分。请使用原始的可信构建和工具运行 `run.py --verify`、通道重放及独立运动复算。即使对照通过，未列入比较的报文和机体状态分量仍可能不同。两侧共同漏掉的场景、相同的模型误差或成套重写的自洽记录也可能漏过检查。
