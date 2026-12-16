# OpenTriplexFCS host build · 主机构建

Use this build for the offline C11 software-in-the-loop (SIL) simulator and host regression tests. It has no aircraft I/O. No kernel, Python packages, source translation or network downloads are needed for the CMake targets.

本工程构建 C11 离线软件在环模拟器和主机回归测试，不接入飞机。CMake 目标无需内核、Python 包、源码转译或联网下载。

Run the commands below from the repository root. Use CMake 3.20 or newer and Ninja. Keep a different out-of-tree build directory for each compiler. Both examples enable tests by default.

以下命令在仓库根目录执行。使用 CMake 3.20 或更高版本及 Ninja。每套编译器使用独立的源码树外构建目录。下列示例默认启用测试。

## Windows · PowerShell and Zig 0.13.0

Place CMake, Ninja and Zig in PATH. Alternatively, assign the absolute path to `zig.exe` directly to `$zig`. The CMake option selects Zig's `cc`, `ar` and `ranlib` subcommands. CMake may report Clang as the compiler ID because Zig uses a Clang C frontend.

将 CMake、Ninja 和 Zig 加入 PATH，也可以直接将 `zig.exe` 绝对路径赋给 `$zig`。CMake 使用 Zig 提供的 `cc`、`ar`、`ranlib`。由于 Zig 使用 Clang 的 C 前端，编译器标识可能显示为 Clang。

```powershell
$zig = (Get-Command zig.exe).Source
$build = "../opentriplex-zig"
cmake -S . -B $build -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release
cmake --build $build --parallel 4
ctest --test-dir $build --output-on-failure
& "$build/triplex_sil.exe" track 1 -0.65 -0.8 0.16 > "$build/track.csv"
```

Use PowerShell 7 for UTF-8 CSV redirection. Windows PowerShell 5.1 can instead pipe the simulator output to `Set-Content -Encoding ASCII`. Inspect `$LASTEXITCODE` after each command and stop on failure.

建议使用 PowerShell 7 重定向为 UTF-8 CSV。Windows PowerShell 5.1 可将程序输出经管道交给 `Set-Content -Encoding ASCII`。每步检查 `$LASTEXITCODE`，失败时停止。

## Linux · GCC or Clang

Select `gcc` or `clang` on the first line. The Linux build links the system math library.

首行可选 `gcc` 或 `clang`。Linux 构建链接系统数学库。

```sh
compiler=gcc
build="../opentriplex-${compiler}"
cmake -S . -B "$build" -G Ninja -DCMAKE_C_COMPILER="$compiler" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel 4
ctest --test-dir "$build" --output-on-failure
"$build/triplex_sil" track 1 -0.65 -0.8 0.16 > "$build/track.csv"
```

## Targets and verification · 目标和验证

| Target / 目标 | Behavior / 行为 |
|---|---|
| `opentriplex` | Static library from all direct C sources in `engineering/flight`, `engineering/sensors/drivers`, `engineering/sensors/frontend` and `runtime/src`. 静态库收录这四个目录下的全部直属 C 源文件。 |
| `triplex_sil` | Host executable from [cli.c](cli.c). The example commands request absolute north, east and down positions in meters, then heading in radians. [Trace fields](TRACE.md). 示例依次给出北、东、向下绝对位置（米）和航向角（弧度）。 |
| `triplex_schedule` | [Staged cyclic hover example / 双缓冲周期悬停](CYCLIC.md) |
| `triplex_bench`, `triplex_wire` | [Virtual receivers and queue schedules](../docs/v012/Guide.md) · [虚拟接收端与排队试验](../docs/v012/Guide.zh-CN.md) |
| `bench_vxworks653`, `bench_integrity178` | [Partition bench trials](../docs/v012/Results.md) · [台架分区试验](../docs/v012/Results.zh-CN.md) · `BUILD_TESTING=ON` |
| `triplex_tilt` | [Six-tilt experiment / 六倾转试验](../docs/v011/Review.md) · [中文评审](../docs/v011/Review.zh-CN.md) |
| `triplex_common`, `triplex_pad`, `triplex_outages` | [Common-cause trials / 共因试验](../docs/v011/Reproduce.md) · [复现](../docs/v011/Reproduce.zh-CN.md) |
| `host_*`, `layout_*`, `window_*`, `launch_*` | Both [synthetic APEX families](avionics/README.md) require default `BUILD_TESTING=ON`. / [两套合成分区接口](avionics/README.zh-CN.md)使用默认测试构建。 |
| `test_*` | One executable and one CTest entry for each `runtime/tests/test_*.c`. Use `ctest --test-dir <build> -N` to list them. 每个匹配文件分别生成可执行程序并注册到 CTest，可用该命令列出测试。 |

Optional `-DOPENTRIPLEX_REPLAY_MATH=ON` selects bounded host replay arithmetic for the tilt study. Keep a separate build and state which profile was used. Default OFF uses host libm. / 可选设置用于倾转计算复现，建议另建目录并记录配置。默认采用主机数学库。

`triplex_sil` sends CSV to standard output and a summary to standard error. A successful `track` run has 3,000 data rows plus a header. A stop can leave a partial CSV. Check the exit code before interpreting a trace. Zero means the simulated horizon was reached, 2 indicates usage error, 3 a simulation stop and 4 an output failure.

模拟器将 CSV 写入标准输出，摘要写入标准错误。正常完成的 `track` 结果含 3,000 行数据及一行表头。停止时文件可能不完整，应先核对退出码。0 表示完成仿真，2 表示参数错误，3 表示仿真停止，4 表示输出失败。

The build requires C11 without compiler language extensions. It enables `-Wall -Wextra -Werror -Wconversion -UNDEBUG -fno-fast-math -ffp-contract=off` for the library and executables. Assertions stay active in Release. Ninja rechecks the source patterns on rebuild. To verify that even uncalled public functions link, separately run [the optional API check](../tools/check_api.py) with Python 3 and `--zig <path>` or `--cc gcc`. Passing these host tests establishes no target timing, hardware independence or airworthiness finding.

库与可执行程序均采用严格 C11、上述警告和浮点选项。Release 模式保留断言。Ninja 重建时重新扫描源文件。如需检查未调用的公共函数是否也能链接，可用 Python 3 单独运行[接口检查](../tools/check_api.py)，指定 `--zig <路径>` 或 `--cc gcc`。主机测试通过不能证明实板时序、硬件独立性或适航符合性。
