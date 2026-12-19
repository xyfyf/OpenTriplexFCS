# Reproducing OpenTriplexFCS v0.11

> This page records v0.11. With the current voter use [the v0.12 study procedure](../v012/Results.md) and `python3 -B tools/transition12.py ../derived` in place of the historical `compare11.py` command. The old data is preserved.

[简体中文](Reproduce.zh-CN.md) · [Engineering review](Review.md) · [Partition interfaces](../../runtime/avionics/README.md) · [Timing and numerical comparisons](Portability.md) · [Offline review](Review.html)

## Choose a starting point

- **Read the evidence.** After downloading the repository, open `docs/v011/Review.html` locally. Select a language at the top right. Search for `NO_EXIT` or `adc-raw` in the case index to find the corresponding command. Under RTOS hosts, change the candidate, fault, timing record and delay placement. The file works offline.
- **Run one case.** Use a 64-bit host with CMake 3.20+, Ninja and GCC, Clang or Zig 0.13.0. The C++20 targets require no vendor package or Python dependency.
- **Rebuild the matrices.** Use Python 3.12. All study scripts use the standard library except the independent numerical checks and instruction emulation in the last section. Run all commands from the repository root. Use separate, new directories outside the checkout for each build and capture. Retain earlier data.

## Build and smoke test

The Linux example uses GCC. Use another build directory when replacing `gcc` with `clang`.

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

The Windows example uses PowerShell 7, Zig 0.13.0 and the Python launcher. Check `$LASTEXITCODE` after each command. In an active virtual environment, `python` can replace `py -3.12`.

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

Assertions remain enabled. Fast math and floating-point contraction are disabled. Keep the default `BUILD_TESTING=ON` for both host interfaces. The CTest entries include eight delay injections and six startup regressions. `run.py` separately checks compile-time rejections, the earlier contract and the two host matrices. Omit `--build` to exercise its direct compilation path. Without controlled inputs, `--target vxworks653` and `--target integrity178` return 2. They never fall back to a host fixture.

## Reproduce an adverse result

```sh
"$b/triplex_tilt" loss0 --onset 5 --summary
"$b/triplex_tilt" loss0 --mass 2100 --onset 5 --summary
"$b/triplex_tilt" nominal --turn -25 --wind-e 4 --stride 10 > "$b/turn.csv"
"$b/triplex_common" legacy step > "$b/step-before.csv"
"$b/triplex_common" guarded step > "$b/step-after.csv"
"$b/triplex_common" guarded datum > "$b/step-drift.csv"
"$b/triplex_pad" locked coupled > "$b/pad-drift.csv"
```

Run the first command separately in a shell with `set -e`. It intentionally stops. The 2,400 kg model loses station 0 and stops after 1,003 accepted frames with `STOP / NO_EXIT`. The 2,100 kg case reaches the horizon in `RETAIN`. Neither demonstrates a safe landing. The earlier `tilt_checked_pre` and `tilt_checked_post` examples both send 7,609 diagnostics. Only the first can discard the candidate before the switch.

The [tilt driver](../../runtime/tilt.cpp) sends CSV to stdout and a `TILT` summary to stderr. `--summary` suppresses the CSV. `--states` streams 392 binary bytes per frame. Capture these bytes in a script and keep them away from a text terminal. `--stride` controls CSV sampling only. Keep stderr separate from the data.

| Exit | Meaning for `triplex_tilt` |
|---|---|
| 0 | Reached 27,600 frames. Results can include `MISS`, `LATENT` and `FORWARD`. |
| 2 | Invalid arguments. Run without arguments to see the options. |
| 3 | Initialization failed or the simulation stopped. Inspect `code` and `detail`. |
| 4 | Output error. Discard the partial record. |
| 5 | The offline power observer failed. Investigate the run. |

## Reading the data

- [Tilt summary](data/tilt.csv) has one row per case. Pass `arguments` to the driver. `id` identifies the matrix entry. `frames` counts commits. `alert`, `fault` and `abort` are zero-based frame numbers, with −1 for no recorded event. A failed attempt can have no matching CSV sample. `coast` counts successful steps on a separate open-loop branch following a stop.
- A trajectory row `frame=k` refers to the end of the frame at `time_s=(k+1)×0.005`. Positions use north, east and height positive up. Common-cause tests report `down_m` positive down. `--stride 10` retains frames 0, 10, 20 and so on, plus a completed run's last frame. The final spacing can be less than 50 ms.
- The tilt CSV has 70 columns. `height_ref_m`, `speed_ref_mps` and `tilt_ref_deg` are references. `track_mps` measures along-track speed, `cross_m` the lateral error. `t0…t5` are in N, `a0…a5` in degrees, and the four surfaces `la/ra/lv/rv` in radians. `res_t/l/m/n` give thrust residual in N and three moment residuals in N·m. `votes`, `failed` and `supply_lost` are bit masks with index 0 in the low bit. `z*` estimates zone power. `bus*` uses the injected conditions in a separate proxy. Neither is an electrical measurement.
- [Height](data/height.csv), [local surface](data/pad.csv), [outage](data/outages.csv) and [cut set](data/cuts.csv) records have their own termination codes, horizons and policies. The [partition table](data/partitions.csv) uses [P11Status](../../runtime/avionics/apex11.h). Sample validity, diagnostic transmission, local state commit and actuation authority are separate events. There is no aircraft actuation authority here.

## Recompute and compare

The commands below reuse `b`. On Windows, replace the interpreter and append `.exe` to explicit executable names. Each check can run separately.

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

The first command runs 88 fixed regressions and checks 20 invalid calls. The full script adds 1,851 exploratory cases and covers height, pad, outages, clocks, restart, power, static bounds, integration records and committed streams. It measures host callback times at the end. `--repeat 3` repeats each complete timed case three times. The 110 startup cases and 7,720 delay placements run separately. The latter always use the archived E/F durations.

```sh
python3 -B tools/study11.py "$b" --out ../study --jobs 4 --repeat 3
python3 -B tools/evidence11.py --extract ../study --data ../derived
python3 -B tools/compare11.py ../derived
```

`study` has 33 sampled tilt traces, 17 height traces, 42 local reference traces and 13 summary tables. `derived` retains summaries and [series.json](data/series.json) for the viewer. Display samples are usually 0.5 s apart for tilt and 50 ms near selected events. For a full 5 ms trajectory rerun the individual `arguments` without `--stride`. `compare11.py` checks both archives and reports differences in selected continuous values. With the same toolchain add `--strict` to require equal bytes except elapsed times and their manifest entry. The comparison assigns no physical tolerance. Equal summaries can hide different selected lanes. See the [portability study](Portability.md).

No compilation is needed to audit the committed records. The last command recomputes the page and repository figures from data and template in memory. Omit `--check` only to intentionally replace generated files.

```sh
python3 -B verify.py
python3 -B assurance/verify.py
python3 -B bench/test_check.py
python3 -B tools/evidence11.py
python3 -B tools/check_portability11.py
python3 -B tools/trace11.py
python3 -B tools/view11.py --check
```

## Optional independent checks

The reference checks used NumPy 2.5.5 and SciPy 1.18.1 for the allocation and static intervals, mpmath 1.3.0 for high-precision arithmetic, and Unicorn 2.1.4 with pyelftools 0.33 for big-endian instruction emulation. Use an isolated development environment and locally reviewed packages. The numerical checks can also use `--zig /path/to/zig`.

```sh
python3 -B tools/check_api.py --cxx g++
python3 -B tools/allocation_oracle11.py --cxx g++ --cases 10000 --intervals 2500
python3 -B tools/allocation_oracle11.py --cxx g++ --cases 10000 --intervals 2500 --replay-math
python3 -B tools/math_oracle11.py --cxx g++ --cases 25000
python3 -B runtime/avionics/cross11.py --zig /path/to/zig
```

Each emulated instruction set exercises 388 transport vectors and 24 partition entry cases per fixture. These cover big-endian Cortex-R5 and e500mc instructions, the codec, adapter and a counter application. The exercise omits the commercial OS, real board, full mission and airborne bus. Emulator run time has no target timing meaning.
