# O10 · 原始传感器闭环 / Raw sensor observation chain

**仅限离线软件试验。** 每个通道独占寄存器、随机序列、总线回调、标定、时钟、导航协方差及短时历史。三路共用算法、合成机体和进程。没有真实 I/O、物理隔离、目标板时限保证或飞行批准。

**Offline SIL only.** Each lane owns its register images, random streams, bus callbacks, calibration, clock, navigation covariance and short history. The algorithm, synthetic aircraft and process are shared. There is no physical I/O, physical segregation, target deadline assurance or flight approval.

[API](include/observe10.h) · [C++ implementation](src/observe10.cpp) · [Independent analytical tests](tests/test_observe10.cpp)

## 数据路径 / Data path

从第 0 帧起每 5 ms 调用一次 `o10_step`，先以 0、1、2 分别调用 `o10_reset`。输入为 NED 位置、速度、FRD 到 NED 的单位四元数 wxyz、机体系角速度与比力。悬停比力为 [0, 0, −9.80665] m/s²。滤波器在原点、静止、水平、零航向初始化。第 0 帧按 5 ms 推进一次。只在返回 true 时读取位置、速度、姿态和去偏角速度。false 不写四个输出缓冲区。

Reset three separate instances with lane indices 0, 1 and 2. Call `o10_step` every 5 ms from frame 0. Inputs are NED position and velocity, a unit FRD-to-NED quaternion in wxyz order, body angular velocity and specific force. Hover specific force is [0, 0, −9.80665] m/s². The filter starts level at rest at the origin with zero heading. Frame 0 advances one 5 ms interval. Read position, velocity, attitude and bias-corrected angular rate only on true. A false result leaves all four output buffers untouched.

| 模拟设备 / Device | 送入实际驱动的数据 / Input to existing C driver | 采样 / Sampling |
|---|---|---|
| ICM-42688-P | SPI 大端寄存器、温度、零偏和比例误差，经 `cal_apply` 校准 / Big-endian SPI registers, temperature, bias and scale errors corrected by `cal_apply` | 200 Hz reads, `icm_config_check` every 40 frames |
| BMP280 | 强制转换，合成补偿系数，20 位 ADC / Forced conversion, synthetic trim and 20-bit ADC | 50 Hz, 15 ms delay |
| LIS3MDL | 机体系磁场，小端寄存器 / Magnetic field in body axes, little-endian registers | 40 Hz reads |
| UBX-NAV-PVT | 100 字节数据帧，逐字节校验和解析 / 100-byte frame with bytewise checksum and parsing | 10 Hz |
| MS4525DO | 4 字节差压和温度，只作诊断 / 4-byte differential pressure and temperature, diagnostics only | 50 Hz |

气压在触发时取样。读出后恢复触发前状态，把气压放回原时间戳，再重放最多四条已校准输入。其他帧正常预测。磁场与 GNSS 假设无传输延迟。空速采用无风、固定密度和正向流假设，不输入 nav15。噪声为有界、固定种子的合成扰动。未模拟实际振动、相关误差、传感器内部采样滤波、真实校准不确定性或总线竞争。

The pressure sample belongs to the trigger time. On arrival, restore the pre-trigger state, insert pressure at its original timestamp and replay up to four calibrated inputs. Other frames predict normally. Magnetometer and GNSS transport delays are assumed zero. Airspeed assumes no wind, constant density and forward flow only. It is excluded from nav15. Noise is bounded and seeded. The model omits real vibration, correlated errors, internal sensor sampling filters, actual calibration uncertainty and bus contention.

## 健康监视与故障 / Health and faults

`status`、`samples`、`errors` 记录驱动与校准结果，`nav.accepted` 和 `nav.rejected` 记录滤波器判定。前三项顺序为气压、磁场、GNSS。未知年龄记为 UINT32_MAX。试验降级门限分别为 45、50、150 ms，超时停用门限为 500、500、3500 ms。首次更新前允许相同限时。恢复必须有新鲜的已接受观测。单帧 SPI 错误丢弃该帧，下一帧最多跨 10 ms 传播。连续两次 SPI 错误、顺序错误、非法数据、IMU 削顶或滤波失败锁存不可用。

`status`, `samples` and `errors` cover driver and calibration results. `nav.accepted` and `nav.rejected` track filter decisions. The first three entries are pressure, magnetic field and GNSS. Unknown age is UINT32_MAX. Experimental degradation limits are 45, 50 and 150 ms. Availability expires after 500, 500 and 3500 ms respectively, including the initial acquisition window. Recovery requires fresh accepted data. A single SPI error discards the frame. The next prediction can span up to 10 ms. Two consecutive SPI errors, sequence errors, invalid input, IMU clipping or filter failure latch the lane unavailable.

| fault | 注入时机与作用 / Injection |
|---|---|
| 0 | 正常 / Normal |
| 1 | 本帧 IMU 总线故障 / IMU SPI failure on this tick |
| 2 | GNSS 更新时无新包 / No packet at scheduled GNSS updates |
| 3 | GNSS 包校验错误 / Corrupt the scheduled GNSS packet checksum |
| 4 | 气压触发帧置无效 ADC / Invalid ADC at pressure trigger, detected on read |
| 5 | 磁力计采样溢出 / Magnetometer overrun on sample |
| 6 | 差压读数过期 / Stale differential pressure on read |

## 主机回归 / Host regression

在仓库根目录使用 Zig 0.13.0，输出到临时目录。以下为 PowerShell 命令。Run at the repository root with Zig 0.13.0. PowerShell writes the executable to the temporary directory.

```powershell
$s = (Get-ChildItem -Path engineering/sensors/drivers/*.cpp,engineering/sensors/frontend/*.cpp).FullName
$exe = Join-Path $env:TEMP 'test_observe10.exe'
zig c++ -std=c++20 -O2 -fno-exceptions -fno-rtti -Wno-missing-field-initializers -Wall -Wextra -Werror -Wconversion -ffp-contract=off -Iruntime/include -Iengineering/sensors/include runtime/src/observe10.cpp runtime/tests/test_observe10.cpp $s -o $exe
if ($LASTEXITCODE -eq 0) { & $exe }
```

每个场景 3 路，各 2,400 帧，报告跨通道与时刻的最大误差。各列极值可来自不同通道。Each case runs 3 lanes for 2,400 frames each. Each column reports its own maximum across lanes and time.

| 场景 / Case | 位置 / Position m | 速度 / Speed error m/s | 姿态 / Attitude ° | 角速率 / Rate rad/s | 末 2 秒位置 / Last 2 s position m |
|---|---:|---:|---:|---:|---:|
| 静止 / Stationary | 0.0435888 | 0.0102657 | 0.1087403 | 0.0010939 | 0.0083247 |
| 平移与三轴旋转 / Translation and rotation | 0.0435895 | 0.0102605 | 0.1176914 | 0.0010380 | 0.0083799 |
| 运动且 GNSS 中断 3 秒 / Motion with 3 s GNSS loss | 0.0435895 | 0.0224887 | 0.1187586 | 0.0010380 | 0.0087690 |

另测四种气压相位的 IMU 单帧故障、超时和恢复、校验错误、错误标定、错序、削顶、计时器回绕及数据龄期饱和。Windows x64 上每路持久状态 3,512 字节，未计栈。所有阈值只用于回归。

Additional tests cover an IMU dropout at each of four pressure phases, expiry and recovery, checksum errors, incorrect calibration, sequence errors, clipping, timer wrap and saturating age. Persistent state occupies 3,512 bytes per lane on Windows x64, excluding the stack. All thresholds are regression criteria only.
