# OpenTriplex Lab · Windows x64 离线复算

[English](README.md) · [主仓库](https://github.com/xyfyf/OpenTriplexFCS) · [试验依据](https://github.com/xyfyf/OpenTriplexFCS/blob/main/docs/v011/Review.zh-CN.md)

**只做软件在环。** 运行器会真正启动本地 C++ 程序，用 v0.11 保存的结果核对观察值。`vx` 和 `gh` 分别指向 VxWorks 653 与 INTEGRITY-178 候选的主机替身。程序不调用厂商内核，不访问飞行器设备，不会产生作动器许可。测试一致包括按预期发生的漏检和停算。

## 三分钟演示

如已有受信任的 Windows x64 离线包，完整解压，核实包的来源与校验清单。双击 `OpenTriplex-Lab.exe`，按回车运行 32 次快速演示。按 `L` 切换语言，`Q` 退出。程序仅使用本机 Windows 系统库。单独打开 `Review.html` 可离线查看封存曲线。网页不读取本次程序输出。只有源码时，从下方构建步骤开始。

1. 对照 `vx/tilt_checked_pre` 与 `gh/tilt_checked_post`。均发出 7,609 个诊断，前者只提交 7,608 帧，后者在提交第 7,609 帧后才报告。调换平台看同一用例，结果相同。差异来自注入时点。
2. 看 `vx/delay/blind` 和 `gh/delay/blind`。试验中两只时钟同时停滞，外部观察器在最终提交处记下 `breach=8`，应用 `hm=0`。这是假设的额外延迟，无法用来给两家产品排名。
3. 对照 `loss-hover` 和 `retain0`。同一失站事件在 2,400 kg 时返回 `STOP / NO_EXIT`，在 2,100 kg 时进入局部保持。没有验证着陆。再看 `pad/locked_coupled`，全部基准共同漂移约 1.032 m，`flag=-1` 仍无告警。

## 复算范围

在离线包目录中运行。使用 `--lang en` 选择英文，`--help` 查看选项。`cases.csv` 列出固定编号、程序、参数和预期结果。输入的编号只用于选择编译时固定的试验，修改 CSV 不会改变执行内容。

```powershell
.\OpenTriplex-Lab.exe --suite demo
.\OpenTriplex-Lab.exe --case vx/tilt_checked_pre
.\OpenTriplex-Lab.exe --case gh/tilt_checked_post
.\OpenTriplex-Lab.exe --case vx/delay/blind
.\OpenTriplex-Lab.exe --case loss-hover
.\OpenTriplex-Lab.exe --suite platform --csv > platform.csv
```

| `--suite` | 调用次数 | 观察对象 |
|---|---:|---|
| `demo` | 32 | 下列集合的子集 |
| `rtos`、`start` | 185、110 | 92 + 93 个接口用例，另有每套 55 次启动 |
| `window`、`delay`、`restart` | 1,182、7,720、528 | 时钟窗口、延迟位置、跨进程重启 |
| `platform` | 9,725 | 上面五个分区集合的并集 |
| `tilt`、`explore`、`tilt-full` | 88、1,851、1,939 | 固定回归、探索及两者的并集 |
| `height`、`pad`、`outages` | 125、258、1 | 高度、坪面和一次输出 832 行失联记录的程序 |
| `common` | 384 | 上面三个共因集合的并集 |
| `all` | 12,048 | `platform`、`tilt-full` 和 `common` 各一次，不重复计算 `demo` |

每次调用核对退出码和完整摘要字符串。失联试验核对统一为 LF 的完整 CSV 的 SHA-256。`--case` 单例会显示命令和实际输出。运行器退出码 0 表示选定结果复现，2 表示参数或选择无效，3 表示观测不同，4 表示完整性或执行错误，5 表示 CSV 写失败。子进程的预期退出码可为 3。全量记录中 332 次属于这种情况，含 265 次倾转、8 次高度、59 次坪面试验。单次运行给子进程的 60 秒上限仅用于回收异常测试，不代表实时约束。

## 从公开源码构建

从源码根目录使用 PowerShell 7、Zig 0.13.0、Python 3.12、CMake 3.20+ 和 Ninja。每步确认 `$LASTEXITCODE` 为 0。两处目标目录和 CSV 均选新路径。使用默认系统数学库配置。`index.py` 检查 10 个本机程序的格式，复制到新目录并生成校验值，**只对可信本地构建运行**。`test_lab.py --lab` 会执行程序。无需管理员权限。

```powershell
$zig = (Get-Command zig.exe).Source
$env:SOURCE_DATE_EPOCH = "1797385224"
$source = (Get-Location).Path.Replace("\","/")
$b = "../triplex-win64"
$out = "../triplex-lab"
$flags = '-target x86_64-windows-gnu -mcpu=baseline "-ffile-prefix-map=' + $source + '=."'
cmake -S . -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" "-DCMAKE_CXX_FLAGS=$flags" -DCMAKE_EXE_LINKER_FLAGS=-s -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build $b --parallel 4
ctest --test-dir $b --output-on-failure -j 2
py -3.12 -B tools/winlab11/index.py --build $b --out $out
& $zig c++ -target x86_64-windows-gnu -mcpu=baseline -std=c++20 -O2 -s -Wall -Wextra -Werror -Wconversion -Wno-missing-field-initializers -fno-exceptions -fno-rtti -fno-fast-math -ffp-contract=off "$out/lab-source/lab.cpp" "$out/lab-source/windows.cpp" -lbcrypt -o "$out/OpenTriplex-Lab.exe"
py -3.12 -B tools/winlab11/test_lab.py --lab $out
& "$out/OpenTriplex-Lab.exe" --suite demo --csv > ../demo-results.csv
py -3.12 -B tools/winlab11/receipts.py "$out/cases.csv" ../demo-results.csv --suite demo
```

复核字节一致性时，应在两套全新的构建和输出目录中操作。示例固定链接时间为 v0.11 研究数据提交 `8e62895` 的时间戳，用 `-s` 省去单独调试符号，保留相对源文件名和 CMake 主机试验的断言。请在单独的 PowerShell 会话中设置时间戳，避免影响其他构建。对照启动器和十个子程序的 SHA-256。该检查仅适用于指定构建条件，更换工具链或数学库仍可能改变结果。

`--part 1/3`、`--part 2/3`、`--part 3/3` 可将同一集合按顺序分成互斥的三份。逐份加 `--csv` 并分别保存。使用下列示例核对完整平台集合，缺项、重复、字段变化或结果差异会被拒绝。

```powershell
1..3 | ForEach-Object {
    & "$out/OpenTriplex-Lab.exe" --suite platform --part "$_/3" --csv > "../host-$_.csv"
    if ($LASTEXITCODE -ne 0) { throw "Lab run failed" }
}
py -3.12 -B tools/winlab11/receipts.py "$out/cases.csv" ../host-1.csv ../host-2.csv ../host-3.csv --suite platform
```

Linux 或 Windows 均可执行 `python3 -B tools/winlab11/index.py --check` 与 `python3 -B tools/winlab11/test_lab.py`，只核对试验索引和记录处理。完整的 392 字节逐帧对照另见 `runtime/avionics/paired11.py`。运行器只核对汇总和指定数据，跨工具链的末位差异也会报告。相同摘要不能证明轨迹完全相同。

运行前按生成时的 SHA-256 核对全部十个程序，失败时不执行任何试验。摘要只帮助发现字节变化，无法认证发布者。索引打包不验证供应商支持、源码到二进制的对应关系或签名。分发时应另附对应的完整源码、构建说明和适用许可，遵守 GPL-3.0-or-later。
