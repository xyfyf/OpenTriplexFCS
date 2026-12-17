# T6 V0.9 电推进台架记录质量检查

[English](README.md) · [POSIX 周期消息检查](rtos/README.zh-CN.md)

**适合市场和试验团队共同演示。** 机厂提供不同温度、供电状态和绕组组合下的台架记录后，双方先确认数据可用性，再讨论模型能否代表目标机型。工具能定位迟到数据、缺失工况、相同波形重复提交等问题，给出最低推力样本的原始行号，方便双方复核。

**范围仅限离线数据。** 交付样本全为合成，未接入实物、半实物平台或飞机。质量检查合格仅允许进入工程复核。输出不能证明持续推力、安全裕量、故障后可控性、适航性或市场可售性。没有从此工具向控制器自动下发模型或参数的通道。

## 三分钟演示

在本目录用 Python 3.12 运行，无需第三方依赖或联网。每条命令使用新输出目录，避免覆盖证据。以下命令适用于 Windows PowerShell。

```powershell
python -B check.py --plan examples/plan.json --csv examples/valid.csv --source synthetic --out review-valid
python -B check.py --plan examples/plan.json --csv examples/stale.csv --source synthetic --out review-stale
python -B check.py --plan examples/plan.json --csv examples/incomplete.csv --source synthetic --out review-incomplete
python -B test_check.py
```

| 案例 | 已复现的演示结果 | 机厂可采取的行动 |
|---|---|---|
| [完整合成记录](examples/valid.csv) | 4 个工况、8 次记录，共 408 点，退出码 0。[分组统计](evidence/valid/cells.csv)和[逐次统计](evidence/valid/runs.csv)可追溯至原始行 | 核对最低样本及误差预算，安排工程复核 |
| [延迟超限](examples/stale.csv) | 第 67 行到达年龄超限，退出码 2。[拒收日志](evidence/stale/audit.json) | 排查时钟与采集链路，保留原始记录 |
| [覆盖不足](examples/incomplete.csv) | 高温单 B 绕组仅 1 次，例题要求至少 2 次，退出码 2。[拒收日志](evidence/incomplete/audit.json) | 复核缺失记录，必要时补试 |

例题中编号 R02 的第 53 行推力为 10,443 N，扣除计划设定的 50 N 后得到 10,393 N。该数值是验证软件计算与追溯功能的示例。不要用于产品性能表、飞行仿真能力输入或报价保证。

[自测日志](evidence/tests.log)记录 28 项测试。可另运行 `python -B examples.py --out generated` 生成一份全新示例与空模板，自测文件均在临时目录构造，含模拟校准文件绑定测试。

## 接收机厂档案

1. 复制[实测计划空模板](templates/plan.json)与[原始记录空表](templates/measurements.csv)。试验工程师先审核计划，赋予唯一版本号。每个计划只对应一套受控物料、安装、试验台与测量链版本。硬件、软件、桨叶或标定变更时另建计划。
2. 保留原始记录、单位映射和转换脚本。将同一时基的数据转换为下表格式，不能用重复、插值或补零填补缺失样本。按每次记录起点的 UTC 顺序排列，单次记录必须连续。
3. 在计划中填写测量链校准文件的 SHA-256 小写十六进制值、有效期与推力绝对不确定度。可由 `(Get-FileHash -Algorithm SHA256 -LiteralPath calibration.pdf).Hash.ToLowerInvariant()` 计算文件摘要。证据可使用经人工审核的校准档案包。关联摘要不能确认资质、签署人、测量方法或文件内容的真实性。
4. 在获准处理档案的本地环境执行下方命令。实测模式要求计划、原始行及命令一致声明 `measured`。请勿将合成样本改名或重新标记成实测。
5. 归档计划、原始记录、转换依据、校准凭据、试验构型、试验照片和报告。工程复核负责确定原始时间基准、试验边界、物理真实性和适用范围。原始档案与个人或供应商保密信息不随市场演示资料分发。

```powershell
python -B check.py --plan plan.json --csv measurements.csv --source measured --cert calibration.pdf --out review-lot-001
```

### 输入约定

CSV 为 UTF-8，逗号分隔，表头名称、顺序、大小写和单位须与模板一致，一行一个样本。十进制使用小数点，最多 9 位整数及 6 位小数，不接受 NaN、无穷或 CSV 中的指数形式。标识由数字或英文字母开头，余下可含 `_`、`.`、`-`，最多 64 字符。

| 字段 | 定义及约束 |
|---|---|
| source、plan_id、article_id | 来源类型、计划版本和被测件构型编号，与计划逐行核对 |
| run_id、start_utc | 独立记录编号及 UTC 起点，格式为 YYYY-MM-DDTHH:MM:SSZ。起点为整秒，首个样本偏移为零。单次记录内保持不变，记录间不得重叠 |
| cell、winding | 计划工况编号与绕组状态。dual 表示双绕组，single_A / single_B 表示仅 A / 仅 B 可用 |
| sample_us、received_us | 相同起点和同一时钟下的采样偏移与到达偏移，非负整数微秒。分别严格递增。到达时间不得早于采样时间 |
| bus_V、current_A、soc_pct | 同步直流母线电压、电流、荷电百分数。电流采用正向耗电，本版本不处理回馈 |
| ambient_C、winding_C | 环境温度与计划指定绕组测点温度，摄氏度 |
| rpm、thrust_N、reaction_Nm | 转速幅值、正向推力及带符号反扭矩。符号和测量基准须随构型确定 |
| quality | 来源设备质量标志，只有 OK 可收。来源故障、未知值、空白或单位变化均需复核 |

[合成计划](examples/plan.json)给出完整格式。真实工况范围、试验时长、复测数量、仪器精度与时限由试验方依据目的制定。示例的每次 1 秒、每格 2 次、到达年龄不超 2,000 微秒、最大间隔 22,000 微秒都是**软件测试条件**。工具要求每格至少 2 次且最短持续时间不少于最大允许间隔。该约束不构成法规要求。

- `schema` 固定为 T6-BENCH-0.9.0。instrument_id 和 calibration_id 分别为仪器或测量链版本、校准凭据编号。校准生效时刻包含起点，截止时刻不含终点，整次记录到达时间必须位于有效期内。
- `cells` 列出必须覆盖的工况，id 唯一，ranges 为八种物理量的闭区间。区间用于划定数据采集有效域，应包含性能不足的真实读数。不得以期望达标的推力下限作数据剔除门限。
- `min_duration_us` 按末次采样时刻减首次采样时刻计算，`max_gap_us` 检查相邻采样间隔，`max_age_us` 检查每点到达年龄。这里没有检验设备间校时误差或从判故到作动的总延迟。
- 重复判别对整段八种物理量按十进制归一再计算摘要。相同幅值序列即使改名或修改时间戳仍会触发复核。量化导致的相同稳态记录也可能被标记。该检验不能证明各次试验独立。

### 输出与使用限制

成功检查后必须核对 [audit.json](evidence/valid/audit.json) 的结果、工具代码摘要、输入文件摘要和输出摘要。退出码 0 对应 REVIEW_ONLY，2 对应拒收，3 表示目录已存在或文件写入异常。收到拒收、缺少完结日志、摘要不符或出现任何运行异常时，整批不能使用。检查遇到首个缺陷停止，修订记录后以新目录复验。

`screened_N` 取同一工况所有记录中**最小观测推力减去计划给定的绝对不确定度**，负值按零显示，同时保留原始最小值。峰值功率为同一采样时刻电压乘电流的最大值，各极值可能来自不同记录。没有重采样、外推、置信区间或系统级电池负荷求和。统计量不能当作热稳态下界、失效持续能力或动力系统选型依据。

本工具不识别试验是否达到热平衡、动态响应或桨速稳定，不验证桨距、气压、密度高度、入流、母线耦合、老化与冷却共因。进入型号评估前应由试验负责人独立确定测点和误差预算，并在受控构型上补足相应证据。
