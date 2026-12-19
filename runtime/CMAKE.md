# OpenTriplexFCS host build · 主机构建

Use this build for the offline C++20 software-in-the-loop (SIL) simulator and host regression tests. It has no aircraft I/O. No kernel, Python packages, source translation or network downloads are needed for the CMake targets.

本工程构建 C++20 离线软件在环模拟器和主机回归测试，不接入飞机。CMake 目标无需内核、Python 包、源码转译或联网下载。

Run the commands below from the repository root. Use CMake 3.20 or newer and Ninja. Keep a different out-of-tree build directory for each compiler. Both examples enable tests by default.

以下命令在仓库根目录执行。使用 CMake 3.20 或更高版本及 Ninja。每套编译器使用独立的源码树外构建目录。下列示例默认启用测试。

## Independent libraries · 独立飞控库

Use this path to work on [the controller](../engineering/control/FlightController.cpp) or the [sensor-to-command application](../engineering/navigation/FlightComputer.cpp) without building a simulated aircraft. Use `-DOPENTRIPLEX_FLIGHT_ONLY=ON` for both Linux and Windows. [Install and consume the package](../docs/Flight-Control.md).

修改控制器或传感器到指令的处理程序时，Windows 和 Linux 均可用 `-DOPENTRIPLEX_FLIGHT_ONLY=ON` 跳过机体模型。完整的[安装和接入示例](../docs/Flight-Control.zh-CN.md)还包括独立应用的构建方式。

```powershell
$zig = (Get-Command zig.exe).Source
$src = (Get-Location).Path
$build = (New-Item -ItemType Directory -Force -Path "../triplex-flight-zig").FullName
cmake -E chdir $build cmake -S $src -B $build -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_FLIGHT_ONLY=ON
cmake --build $build --parallel 4
ctest --test-dir $build -L controller --output-on-failure
```

## Windows · PowerShell and Zig 0.13.0

Place CMake, Ninja and Zig in PATH. Alternatively, assign the absolute path to `zig.exe` directly to `$zig`. The CMake option selects Zig's `c++`, `ar` and `ranlib` subcommands. CMake may report Clang as the compiler ID because Zig uses a Clang C++ frontend.

将 CMake、Ninja 和 Zig 加入 PATH，也可以直接将 `zig.exe` 绝对路径赋给 `$zig`。CMake 使用 Zig 提供的 `c++`、`ar`、`ranlib`。由于 Zig 使用 Clang 的 C++ 前端，编译器标识可能显示为 Clang。

```powershell
$zig = (Get-Command zig.exe).Source
$src = (Get-Location).Path
$build = (New-Item -ItemType Directory -Path "../opentriplex-zig").FullName
cmake -E chdir $build cmake -S $src -B $build -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release
cmake --build $build --parallel 4
ctest --test-dir $build --output-on-failure
& "$build/triplex_sil.exe" track 1 -0.65 -0.8 0.16 > "$build/track.csv"
```

Use PowerShell 7 for UTF-8 CSV redirection. Windows PowerShell 5.1 can instead pipe the simulator output to `Set-Content -Encoding ASCII`. Inspect `$LASTEXITCODE` after each command and stop on failure.

建议使用 PowerShell 7 重定向为 UTF-8 CSV。Windows PowerShell 5.1 可将程序输出经管道交给 `Set-Content -Encoding ASCII`。每步检查 `$LASTEXITCODE`，失败时停止。

## Linux · GCC or Clang

Use `g++` or `clang++`. The Linux build links the system math library.

可选 `g++` 或 `clang++`。Linux 构建链接系统数学库。

```sh
compiler=gcc
cxx=g++
build="../opentriplex-${compiler}"
cmake -S . -B "$build" -G Ninja -DCMAKE_CXX_COMPILER="$cxx" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
"$build/triplex_sil" track 1 -0.65 -0.8 0.16 > "$build/track.csv"
```

## Algorithms · 算法选择

A new build defaults to `24-PID`. Confirm with `triplex_tilt --profile`. Specify both options in each separate build directory when comparing configurations. All translation units must use the same public target definitions, including C clients. Direct builds without CMake definitions retain the 15-state baseline. [Methods and limits](../docs/Algorithms.md)

新构建默认采用 `24-PID`。用 `triplex_tilt --profile` 核对。比较不同配置时，分别指定两个选项并使用不同构建目录。所有编译单元须共用同一组 CMake 目标定义，含 C 调用端。未指定编译宏的独立编译入口保留 15 维基线。[方法和边界](../docs/Algorithms.zh-CN.md)

| Configuration / 配置 | CMake |
|---|---|
| Full layout / 完整状态 | `-DOPENTRIPLEX_NAV=24 -DOPENTRIPLEX_RATE_PID=ON` |
| No wind / 去掉风状态 | `-DOPENTRIPLEX_NAV=22 -DOPENTRIPLEX_RATE_PID=ON` |
| Rate P comparison / 比例控制对照 | `-DOPENTRIPLEX_NAV=24 -DOPENTRIPLEX_RATE_PID=OFF` |
| Historical v0.12 replay / 历史回放 | `-DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF` |

## Targets and verification · 目标和验证

| Target / 目标 | Behavior / 行为 |
|---|---|
| `opentriplex_flight` | [Standalone library](../docs/Flight-Control.md) · [独立飞控库](../docs/Flight-Control.zh-CN.md) · `-DOPENTRIPLEX_FLIGHT_ONLY=ON` builds the flight software libraries and fixed-input tests. 仅构建飞控软件库及固定输入单测。 |
| `opentriplex_computer` | [Sensor to command](../engineering/control/client/computer.cpp) · [从传感器到输出](../engineering/navigation/FlightComputer.cpp) · `OpenTriplex::Computer` with NAV 22/24 and PID. [Supervised example](../engineering/control/client/executive.cpp) · [发布时限和授权检查](../engineering/navigation/FlightExecutive.cpp) |
| `opentriplex` | Full host target with drivers, navigation, plant and mission loop. With PID it links the standalone library. 完整主机目标包含驱动、导航、机体和任务循环，PID 配置会链接独立飞控库。 |
| `triplex_nav`, `triplex_control` | Navigation and disturbance measurements (CSV) / 导航与扰动响应测量 |
| `triplex_sil` | Host executable from [cli.cpp](cli.cpp). The example commands request absolute north, east and down positions in meters, then heading in radians. [Trace fields](TRACE.md). 示例依次给出北、东、向下绝对位置（米）和航向角（弧度）。 |
| `triplex_schedule` | [Staged cyclic hover example / 双缓冲周期悬停](CYCLIC.md) |
| `triplex_bench`, `triplex_wire` | [Virtual receivers and queue schedules](../docs/v012/Guide.md) · [虚拟接收端与排队试验](../docs/v012/Guide.zh-CN.md) |
| `bench_vxworks653`, `bench_integrity178` | [Partition bench trials](../docs/v012/Results.md) · [台架分区试验](../docs/v012/Results.zh-CN.md) · `BUILD_TESTING=ON` |
| `triplex_tilt` | [Six-tilt experiment / 六倾转试验](../docs/v011/Review.md) · [中文评审](../docs/v011/Review.zh-CN.md) |
| `triplex_common`, `triplex_pad`, `triplex_outages` | [Common-cause trials / 共因试验](../docs/v011/Reproduce.md) · [复现](../docs/v011/Reproduce.zh-CN.md) |
| `host_*`, `layout_*`, `window_*`, `launch_*` | Both [synthetic APEX families](avionics/README.md) require default `BUILD_TESTING=ON`. / [两套合成分区接口](avionics/README.zh-CN.md)使用默认测试构建。 |
| `test_*` | One executable and one CTest entry for each `runtime/tests/test_*.cpp`. Use `ctest --test-dir <build> -N` to list them. 每个匹配文件分别生成可执行程序并注册到 CTest，可用该命令列出测试。 |

Optional `-DOPENTRIPLEX_REPLAY_MATH=ON` selects bounded host replay arithmetic for the tilt study. Keep a separate build and state which profile was used. Default OFF uses host libm. / 可选设置用于倾转计算复现，建议另建目录并记录配置。默认采用主机数学库。

`triplex_sil` sends CSV to standard output and a summary to standard error. A successful `track` run has 3,000 data rows plus a header. A stop can leave a partial CSV. Check the exit code before interpreting a trace. Zero means the simulated horizon was reached, 2 indicates usage error, 3 a simulation stop and 4 an output failure.

模拟器将 CSV 写入标准输出，摘要写入标准错误。正常完成的 `track` 结果含 3,000 行数据及一行表头。停止时文件可能不完整，应先核对退出码。0 表示完成仿真，2 表示参数错误，3 表示仿真停止，4 表示输出失败。

Use C++20 without compiler language extensions. The C++ targets disable exceptions and RTTI. It enables `-Wall -Wextra -Werror -Wconversion -Wno-missing-field-initializers -UNDEBUG -fno-fast-math -ffp-contract=off` for the library and executables. Assertions stay active in Release. Ninja rechecks the source patterns on rebuild. To verify that even uncalled public functions link, separately run [the optional API check](../tools/check_api.py) with Python 3 and `--zig <path>` or `--cxx g++`. Passing these host tests establishes no target timing, hardware independence or airworthiness finding.

工程采用严格 C++20 及上述警告和浮点选项。所有 C++ 目标禁用异常和 RTTI。Release 模式保留断言。Ninja 重建时重新扫描源文件。如需检查未调用的公共函数是否也能链接，可用 Python 3 单独运行[接口检查](../tools/check_api.py)，指定 `--zig <路径>` 或 `--cxx g++`。主机测试通过不能证明实板时序、硬件独立性或适航符合性。
