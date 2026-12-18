# How a flight command takes shape

[简体中文](Guide.zh-CN.md) · [Home](../../README.md) · [Replay](Replay.html) · [Results](Results.md) · [Hardware](../../hardware/README.md) · [Assurance](Assurance.md)

**Runtime.** The current system runs as a C11 software-in-the-loop (SIL) simulation on Windows or Linux. A call advances simulated time by 5 ms, equivalent to 200 Hz. It needs no real-time operating system. VxWorks 653 and INTEGRITY-178 are candidates. Two project-defined ARINC 653 APEX test doubles run the same simulation application. No vendor SDK, BSP or target hardware has been exercised.

![Sensor input, control allocation and six-degree-of-freedom feedback](Flow.svg)

## Start at frame 200

Download the repository and open [Replay.html](Replay.html) locally. Choose `spi` and step through the fault. The five sensor groups, lanes P1 to P3, ten receivers and actuator plots share one cursor. For frames between the displayed samples, run `--details` without `--stride`. The page shows recorded results. Rebuild and rerun the simulation to see the effect of changing a control law.

| Frame | Observation | Explanation |
|---|---|---|
| 199 | `vote_mask=7` | P1, P2 and P3 are eligible. |
| 200 | `imu_io=2` and `vote_mask=5` | The SPI read in P2 fails. P1 and P3 still have compatible commands. |
| 201 through 219 | P2 resumes reading. The mask stays at 5. | A recovering lane runs in the background and compares its offer with both healthy lanes. |
| 220 | `vote_mask=7` | P2 matches the healthy pair for 20 consecutive frames and rejoins. |

Try `split` next. Receiver 9 sees only P2 and P3. Its peers see all three. Each receiver can choose a command, but the overall frame is rejected. `committed=200` means frames 0 through 199 succeeded and attempt 200 failed. A simulation stop does not define an in-flight response.

## Build from source

From the repository root use a fresh build directory outside the checkout, CMake 3.20+, Ninja and a 64-bit C11 compiler. Enable strict replay math as below to check published state hashes. The [default build](../../runtime/CMAKE.md) is also suitable for development. The analysis and test scripts use the Python 3.12 standard library.

### Windows PowerShell

```powershell
$zig = (Get-Command zig.exe).Source
$b = "../ot12-win"
cmake -S . -B $b -G Ninja "-DOPENTRIPLEX_ZIG:FILEPATH=$zig" -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON
cmake --build $b --parallel 4
ctest --test-dir $b --output-on-failure -j 2
& "$b/triplex_bench.exe" --list
& "$b/triplex_tilt.exe" nominal --summary
& "$b/triplex_bench.exe" spi --frames 225 --details | Set-Content -Encoding ASCII "$b/spi.csv"
Import-Csv "$b/spi.csv" | Where-Object { $_.frame -in 199,200,201,219,220 } | Format-Table frame,imu_io,offer_mask,vote_mask,selected
& "$b/bench_vxworks653.exe" nominal --frames 512
& "$b/bench_integrity178.exe" nominal --frames 512 --warm
```

Tested with Zig 0.13.0. Check `$LASTEXITCODE` after each command. Capture `--states` using the Python tools below. A text pipeline can corrupt the binary stream.

### Linux

```sh
b=../ot12-linux
cmake -S . -B "$b" -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_REPLAY_MATH=ON
cmake --build "$b" --parallel 4
ctest --test-dir "$b" --output-on-failure -j 2
"$b/triplex_bench" --list
"$b/triplex_tilt" nominal --summary
"$b/triplex_bench" spi --frames 225 --details > "$b/spi.csv"
awk -F, 'NR==1 || $1==199 || $1==200 || $1==201 || $1==219 || $1==220' "$b/spi.csv"
"$b/bench_vxworks653" nominal --frames 512
"$b/bench_integrity178" nominal --frames 512 --warm
```

Expect exit code 3 for `triplex_bench split --summary`, 0 for completion and 2 for a usage error. `--frames` must include the specified fault onset and cannot exceed 27,600. `--stride` retains extra rows near events. See [CLI options](../../hardware/sil/main12.c) and the [injection catalog](../../hardware/sil/cases12.c).

## Follow the code

1. **Reference trajectory.** [m11_reference](../../runtime/src/reference11.c) specifies 138 seconds. Hover for 2 s, climb to 12 m by 14 s, convert during 18–56 s, cruise until 65 s and decelerate until 113 s. Descent starts at 119 s. The last 6 s target a 2 m hover. The bench requests 62 m/s in cruise. Touchdown and a complete diversion are outside this model.
2. **Sensors and time.** [observe10.c](../../runtime/src/observe10.c) turns the previous aircraft state into quantized, biased and noisy register values or bytes for the drivers below. Each lane has its own sensor records and filter state. On a pressure trigger, save the state. Three frames later, apply the reading at its original timestamp and replay up to four inputs. Drop the conversion on a failed read. Differential pressure feeds airspeed and consistency checks separately from the navigation updates.
3. **Estimation.** [nav15_step](../../engineering/sensors/frontend/nav15.c) propagates a quaternion, position and velocity from specific force and angular rate. Body axes are forward, right and down (FRD). Local axes are north, east and down (NED). The 15 errors cover three components each of position, velocity, small attitude error, accelerometer bias and gyro bias. [Observation updates](../../engineering/sensors/frontend/nav_update.inc) check times and innovations for barometer, magnetic and GNSS measurements. Assumptions include near-level initial alignment, a known magnetic field, colocated sensors and synchronized clocks.
4. **Cross-checks.** [evaluate](../../runtime/src/mission11.c) calls `acquire`, `monitor_air`, `actuators`, `exit_check` and `route`. Checks include local height and vertical speed, pitot data against ground velocity minus wind, estimated wing support, thrust and position feedback, power supplies and exit feasibility. Some faults abort conversion. Others stop the run. Several references and supervisory functions are shared.
5. **Control and allocation.** [f11_control](../../runtime/src/tilt_law11.c) uses height, climb rate, speed error and wing support to request collective thrust, pitch and six tilt angles. Track, crosswind and attitude loops produce roll, pitch and yaw moment demands. [f11_allocate](../../runtime/src/tilt_alloc11.c) solves for six thrusts and four surface deflections using bounded damped least squares and Givens QR, with current tilt, moment arms, dynamic pressure and actuator limits. The longitudinal law schedules tilt separately. [f11_recheck](../../runtime/src/tilt_recheck11.c) checks the proposed command.
6. **Voting and delivery.** `select_lane` requires a compatible pair. With one pair, use that pair. With two, select the lane common to both. With three, select the lane with the smallest total distance. One lane supplies an entire command. `triplex_tilt` calls `m11_pick` directly. `triplex_bench` adds [authorization, dual paths and ten local votes](../../hardware/sil/bench12.c), then checks against the original offers. Two copies of one source count once. A central simulation barrier enforces agreement.
7. **Feedback.** `enforce` checks movement direction, zone power and energy. [f11_integrate](../../runtime/src/tilt_plant11.c) integrates the actuators and six-degree-of-freedom aircraft with two RK4 substeps per bench frame. The simulator also checks limits using plant truth. Success supplies the next sensor frame. A failed attempt leaves the previous committed state intact.

| Driver | Simulated input and rate | Purpose |
|---|---|---|
| [ICM-42688-P](../../engineering/sensors/drivers/icm42688p.c) | SPI, 200 Hz | Inertial propagation, angular rate and specific force |
| [BMP280](../../engineering/sensors/drivers/bmp280.c) | I²C, 50 Hz, 15 ms delay | Pressure altitude update |
| [MS4525DO](../../engineering/sensors/drivers/ms4525do.c) | I²C, 50 Hz | Differential pressure and airspeed cross-check |
| [LIS3MDL](../../engineering/sensors/drivers/lis3mdl.c) | I²C, 40 Hz | Magnetic direction update |
| [UBX-NAV-PVT](../../engineering/sensors/drivers/ubx_nav.c) | Serial byte stream, 10 Hz | GNSS position, velocity and message checks |

## Read the traces

- Frames start at zero. `time_s` is `(frame+1)×0.005` after a commit and `frame×0.005` for a refusal. Sensors and estimates precede integration. Aircraft response follows it. `nav_height_m` comes from the selected filter before any vertical reference substitution. `speed_mps` is the north component of NED velocity, distinct from airspeed.
- `imu_ok` and similar columns are three-bit masks of successful reads this frame. Zero can mean waiting between samples. `*_io` records transaction errors. `*_age_us` gives the age of the selected lane's last accepted observation. 4294967295 indicates missing or saturated age. `nav_mask` marks available estimates. `offer_mask` identifies eligible proposals.
- P1, P2 and P3 have bit values 1, 2 and 4. `selected` is zero based, with 3 for no selection. `ready_ends=1023` means ten receivers can vote. `end0` through `end9` hold individual vote masks. `split_ends` marks differences from the first receiver able to vote. This cannot localize the faulty unit.
- `--details` includes attitude, collective force and three moments from the selected lane. Refused frames leave new estimates, demands and actuator results blank. `--states` records 392 bytes per successful frame, including 16 actual and 16 requested values. [Format and per-frame checks](../../hardware/test/campaign.py).

## RTOS and code size

The [partition application](../../hardware/partition/app12.c) prepares a frame in a second bank. A 48-byte sampling message permits only the next predefined synthetic frame. The application sends a `PREPARED` diagnostic and checks time before changing banks. A late discovery after commit cannot undo it. [Interface timing and object builds](../../runtime/avionics/README.md) describe both bindings. `triplex_schedule` is a static cyclic executive for a [separate hover study](../../runtime/CYCLIC.md).

The [T10 hover restart exercise](../../assurance/simulation/Interfaces.md) checks each lane’s parameters before frame zero. Run `triplex_sil track --restart 2 confirmed confirmed tried` to reproduce P3 falling back to revision 1. Expect exit code 3 and empty CSV output.

Run `python3 -B tools/source_count.py --files` for an inventory. The current checkout, including [distributed simulation](../../simulation/distributed/README.md), has 126 C sources, 46 headers and one included C fragment with **19,802 physical lines and 18,143 lines with code**. Tests account for 5,085 code lines and host programs and tools for 3,488. The remaining 9,570 still include the simulated aircraft, virtual buses and interface definitions. Two Verilog files add 172 physical lines. See the [counting method](../../tools/source_count.py). These figures give neither installed size nor coverage.

| C source group | Lines with code | Contents |
|---|---:|---|
| Runtime | 4,776 | Mission management, control laws, allocation, voting and simulation |
| Simulation | 1,898 | Scenario driver, process workers, continuation, descent and virtual peripherals |
| Sensors | 831 | Drivers, calibration, navigation filter and interfaces |
| Partition integration | 797 | APEX binding, startup, epochs and compilation checks |
| Bench | 813 | Grants, transport, ten receivers and partition application |
| Earlier controller and platform | 455 | Earlier flight control, execution and supervision interfaces |
| Host programs and tools | 3,488 | Simulator entry points, host APEX services and tools |
| Tests | 5,085 | C unit and integration tests |

Use `python3 -B tools/source_count.py --all` for separate Python, Verilog and combined counts. This excludes build scripts, documentation, HTML pages, drawings and data. Run `python3 -B tools/check_api.py --cc gcc` to verify the host link for 147 external functions across 30 headers and 53 implementation files.

Next, [reproduce the 42 bench cases and broader tilt study](Results.md) or [review unresolved hardware, sensing and integration questions](Assurance.md).
