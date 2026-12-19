# OpenTriplex Lab · Offline replay on Windows x64

[简体中文](README.zh-CN.md) · [Main repository](https://github.com/xyfyf/OpenTriplexFCS) · [Study scope](https://github.com/xyfyf/OpenTriplexFCS/blob/main/docs/v011/Review.md)

**Software in the loop only.** The runner starts local C++ programs and compares observations to the v0.11 records. `vx` and `gh` select the synthetic host interfaces for VxWorks 653 and INTEGRITY-178 respectively. No supplier kernel runs, no aircraft device is accessed and no actuation authority is issued. A match includes expected missed detections and stops.

## Three-minute review

With a trusted Windows x64 package, verify its origin and checksums and extract the entire directory. Start `OpenTriplex-Lab.exe`. Type `L` and press Enter to switch to English. Press Enter again for 32 demo calls. Use `Q` to quit. The programs require only Windows system libraries. Open `Review.html` separately for the archived traces. The viewer does not consume the current results. For a source checkout, build first.

1. Compare `vx/tilt_checked_pre` with `gh/tilt_checked_post`. Each sends 7,609 diagnostics. The first commits 7,608 frames. The second reports the overrun after committing frame number 7,608, the 7,609th commit. Swap platforms and repeat the same scenarios to isolate the effect of injection timing.
2. Inspect `vx/delay/blind` and `gh/delay/blind`. Both clocks pause, the external observer records `breach=8` at the final commit, and the application reports `hm=0`. This synthetic pause gives no basis for ranking the vendors.
3. Compare `loss-hover` and `retain0`. Loss of the same station yields `STOP / NO_EXIT` at 2,400 kg and local retention at 2,100 kg. Landing is unverified. In `pad/locked_coupled` all references drift together by about 1.032 m without an alarm, `flag=-1`.

## Scope and commands

Run these commands inside the extracted folder. Use `--lang en` for English or `--help` for options. `cases.csv` lists fixed IDs, programs, arguments and expected results. A supplied ID only selects a compiled test. Editing the list cannot change what executes.

```powershell
.\OpenTriplex-Lab.exe --suite demo --lang en
.\OpenTriplex-Lab.exe --case vx/tilt_checked_pre
.\OpenTriplex-Lab.exe --case gh/tilt_checked_post
.\OpenTriplex-Lab.exe --case vx/delay/blind
.\OpenTriplex-Lab.exe --case loss-hover
.\OpenTriplex-Lab.exe --suite platform --csv > platform.csv
```

| `--suite` | Calls | Scope |
|---|---:|---|
| `demo` | 32 | Subset of the following groups |
| `rtos`, `start` | 185, 110 | 92 + 93 interface cases plus 55 starts per fixture |
| `window`, `delay`, `restart` | 1,182, 7,720, 528 | Timing windows, pause placements and cross-process restarts |
| `platform` | 9,725 | Union of the five preceding partition suites |
| `tilt`, `explore`, `tilt-full` | 88, 1,851, 1,939 | Fixed regression, exploratory trials and their union |
| `height`, `pad`, `outages` | 125, 258, 1 | Height, pad and one program emitting 832 logical outages |
| `common` | 384 | Union of the three preceding common-cause suites |
| `all` | 12,048 | `platform`, `tilt-full` and `common` once each. Demo calls are counted once. |

Each invocation checks the exit code and full summary string. The outage run checks SHA-256 of the complete LF-normalized CSV. Use `--case` for a single command and actual output. Runner exit codes are 0 for a match, 2 for invalid arguments or selection, 3 for a difference, 4 for integrity or execution errors and 5 for a CSV write failure. Child processes may be expected to return 3. The full index contains 332 such calls across 265 tilt, 8 height and 59 pad cases. The 60-second timeout per child is a test harness limit with no real-time significance.

## Build from the public source

At the source root use PowerShell 7, Zig 0.13.0, Python 3.12, CMake 3.20+ and Ninja. Check `$LASTEXITCODE` after each command. Use fresh directories and output files. Keep the default system math configuration. `index.py` checks the image format of ten programs, copies them to a new directory and generates checksums. **Use only trusted local builds.** `test_lab.py --lab` runs the programs. No administrator access is required.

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

For local byte comparison, use two fresh build and output directories. The example fixes the linker timestamp to the v0.11 study commit `8e62895` and omits separate debug symbols with `-s`. Source paths in assertions are relative. The CMake host tests keep assertions enabled. Use a dedicated PowerShell session so later unrelated builds do not inherit the timestamp. Compare SHA-256 for the launcher and each of its ten child programs. This is a check on the specified build configuration. Different toolchains and libraries may change bytes or results.

Use `--part 1/3`, `--part 2/3` and `--part 3/3` for three disjoint parts of a suite. Capture each with `--csv` in a separate file. The following example verifies the complete platform suite. Missing, duplicate, changed or unexpected records are rejected.

```powershell
1..3 | ForEach-Object {
    & "$out/OpenTriplex-Lab.exe" --suite platform --part "$_/3" --csv > "../host-$_.csv"
    if ($LASTEXITCODE -ne 0) { throw "Lab run failed" }
}
py -3.12 -B tools/winlab11/receipts.py "$out/cases.csv" ../host-1.csv ../host-2.csv ../host-3.csv --suite platform
```

On Linux or Windows, `python3 -B tools/winlab11/index.py --check` and `python3 -B tools/winlab11/test_lab.py` check indexing and receipt handling without running any Windows binary. Use `runtime/avionics/paired11.py` separately for the 392-byte per-frame comparison. The lab checks summaries and selected records. Even rounding differences may be reported on other builds. Equal summaries cannot establish equal trajectories.

The launcher compares all ten binaries with build-time SHA-256 values before running any case. A mismatch blocks the run. A hash identifies bytes without authenticating the publisher. Indexing cannot validate vendor support, source-to-binary correspondence or signatures. Include complete corresponding source, build instructions and applicable licenses when redistributing under GPL-3.0-or-later.
