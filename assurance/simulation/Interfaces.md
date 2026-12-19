# All three lanes started. Do they agree on configuration?

[简体中文](Interfaces.zh-CN.md) · [Safety review](README.md) · [Partition interfaces](../../runtime/avionics/README.md) · [Parameter slots](../../runtime/LOAD.md)

**Three successful starts can hide a configuration mismatch.** All three lanes try revision 2. Only two confirm it. On the next simulated restart each lane finds a complete, compatible record. Together they select `[2,2,1]`. A startup counter or a majority decision alone would miss the disagreement.

The public part of an [open avionics discussion](https://homebuiltairplanes.com/threads/people-projects-working-toward-potentially-certifiable-hardware-or-software-in-the-open-source-avionics-space.51467/) suggested several leads. The original sources below bound each claim. Both experiments use this project's code. Neither imports an external kernel, bootloader, firmware image or licensed data package.

## Reproduce the experiments

From the repository root, use trusted tools and a new build directory outside the checkout. Use Python 3.10+, CMake 3.20+, Ninja and a C++20 compiler. The [build notes](../../runtime/CMAKE.md) cover Zig on Windows.

```sh
cmake -S . -B ../ot-tests -G Ninja -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release -DOPENTRIPLEX_NAV=15 -DOPENTRIPLEX_RATE_PID=OFF
cmake --build ../ot-tests --parallel 3
ctest --test-dir ../ot-tests -R "load10|restart10|reentry" -V
python3 -B hardware/test/campaign.py ../ot-tests --injections-only
python3 -B runtime/avionics/reentry11.py --build ../ot-tests
python3 -B runtime/avionics/reentry11.py --build ../ot-tests --event commit-after
```

The last command selects 48 cases where the commit callback has already switched the active image when recursive entry occurs. Select `--event wait` for the wait boundary. The runner computes SHA-256 over the selected inputs and observations in a fixed order. Field checks determine the result. The digest helps compare runs.

## Experiment 1. A callback enters the periodic process on the same stack

In each 5 ms cycle the [partition adapter](../../runtime/avionics/apex11.cpp) reads a sample, prepares a candidate, writes a preparation diagnostic and then commits local state. The diagnostic only describes preparation. The [fixture](../../runtime/avionics/host/test_reentry11.cpp) calls the same entry point while a service or application callback is still running.

| Interruption | Reproduced before the fix | Checked now |
|---|---|---|
| `prepare-before` | Early cleanup left a candidate pending after the outer callback returned | One cleanup after return. The active image is unchanged byte for byte |
| `commit-after` | One frame counted as both committed and discarded. Single-clock completion could overwrite the first fault on the last frame | One successful switch, no discard. Retain `REENTRY` and the original frame number |
| `wait` | Health monitoring recorded the current frame while the review advanced and read another clock | Both records identify the same frame. No next-frame clock read. Keep the committed state |

The driver latches the first fault. Only the outer caller settles the transaction and reports it. Once a commit callback starts, the driver cannot prevent a switch inside it. A successful callback must have changed the live image. A failed callback must leave it unchanged. In `commit-before` the callback continues and commits. In `commit-fail` it declines. A failure with the frame already live sets `failed_after_commit=1`. This includes ordinary wait timeouts in this revision. Their status remains `WAIT`. The [historical table](../../docs/v011/data/partitions.csv) retains the earlier flag value. Recursive calls during cleanup or health reporting cannot trigger a second discard or report.

The [expected transitions](../../runtime/avionics/reentry11.py) specify clock reads, accepted preparations, successful diagnostic writes, image changes, cleanups and first faults independently of the observed output. Each case runs in a fresh process with 15 checked fields. Each interface, application and startup combination covers the following cases.

- A single clock gives 59 cases. Inject 17 events at frames 0, 1 and 2. Three wait events apply only to frames 0 and 1 because there is no final wait. Controls cover nominal execution and rejection of nested installation.
- Adding a second clock gives 74 cases with five additional checkpoints on three frames. Two synthetic layouts, hover and tilt applications, and cold and warm startup give `2 × 2 × 2 × (59 + 74) = 1,064` cases. These short traces exercise only the first three cycles.
- The [instruction check](../../runtime/avionics/cross11.py) uses a counter application. Both big-endian architectures run both layouts, with 34 cases each including 10 new reentry cases. Install Zig, Unicorn and pyelftools as described in the [peripheral notes](../../simulation/peripheral/README.md) and run `python3 -B runtime/avionics/cross11.py --zig zig`.

These tests cover synchronous reentry under one owner. Preemption, concurrent writers, thread safety, hardware timing and actual partition isolation remain unverified.

### Did the bench really commit that frame?

The [partition campaign](../../hardware/test/campaign.py) first runs the direct model for 12 frames. It compares the committed bytes for two interfaces, ten inputs and cold and warm starts. Inject at zero-based frame 3. Failure before commit should retain the first three frames, or 1,176 bytes. Failure after commit or during the wait should retain four frames, or 1,568 bytes. A wait failure must yield four commits, zero discards, 20 checks, one health report and `after=1`. The [historical bench table](../../docs/v012/data/injections.csv) preserves its original 0 on the `wait` rows. The current test checks 20 records and 40 state prefixes separately.

## Experiment 2. Independent confirmation and fallback

The [three-lane test](../../runtime/tests/test_load10_triplex.cpp) calls [L10](../../runtime/src/load10.cpp) directly. Each lane has 64 incomplete write budgets, one full unconfirmed trial and one confirmed trial. Revisions 1 to 2 and 2 to 3 exercise opposite slot directions. A restart clears the volatile context.

| Lanes on the new revision after restart | Combinations | Check against the planned new revision |
|---|---:|---|
| 0 | 549,250 | All old, reject |
| 1 | 25,350 | Mixed, reject |
| 2 | 390 | Mixed, reject |
| 3 | 2 | All confirmed and compatible, accept |

The test enumerates `2 × 66³ = 574,992` combinations and compares the read-only review with each lane's actual boot selection. The 25,740 mixed results **do not estimate a failure rate**. In `[2,2,1]` the third lane already tried revision 2 and rejects a direct retry. After all lanes independently confirm revision 3 the check passes even if the active slot indices differ.

### Block incompatible configurations before frame zero

The [hover simulator](../../runtime/cli.cpp) can start from three parameter snapshots. Run these commands separately. The first three should exit with code 3 and empty standard output. The fourth starts and completes 3,000 frames. On Windows add `.exe` to each executable name.

```sh
../ot-tests/triplex_sil track --restart 2 confirmed confirmed tried
../ot-tests/triplex_sil track --restart 2 pending pending pending
../ot-tests/triplex_sil track --restart 2 confirmed empty confirmed
../ot-tests/triplex_sil track --restart 2 confirmed confirmed confirmed > ../ot-tests/track.csv
python3 -B tools/scenarios.py ../ot-tests/triplex_sil
```

The arguments select the plan, P1, P2 and P3 in that order. Each invocation creates fresh RAM records. The first command reports `selected=2,2,1`, `mismatch=4` and `committed=0` on standard error. In the second, all three select revision 2 but `trial=7`. The third lacks P2, so `unavailable=2`. Bits 0 to 2 correspond to P1 through P3. The restart line counts commits at initialization only.

| Lane input | History from revision 1 | Next boot selection |
|---|---|---|
| `old`, `short`, `tried` | No update, 63 bytes written, or revision 2 already tried without confirmation | Confirmed 1 |
| `pending` | Complete write of 2, never tried | Trial 2, block the hover loop |
| `confirmed` | Revision 2 tried and confirmed | Confirmed 2 |
| `empty` | Both slots blank | Unavailable, reported as 0 |

The [CLI check](../../tools/scenarios.py) covers 432 combinations of two plans and six histories per lane. The 27 runs matching plan 1 and one run matching plan 2 produce byte-identical output to the default trajectory from the same build. The other 404 stop before the first frame. The [startup test](../../runtime/tests/test_restart10.cpp) flips every bit in the selected slot of each lane, one at a time. All 1,536 local fallbacks must block plan 2.

The [startup path](../../runtime/src/triplex10.cpp) reads private copies so repeated reviews cannot consume a trial. Physical parameters stay fixed across revision labels. The caller supplies a trusted plan. This check misses a common rollback of all stores and the plan itself. It covers cold starts of the T10 hover simulator only. In-flight rejoining and the tilt model remain outside its scope. No real flash, atomic cross-lane update, digital signature or trusted monotonic counter is modeled. CRC provides no source authentication.

## Traceability and remaining work

| Local test | Related requirements | Gates and future trials | Missing evidence |
|---|---|---|---|
| `prepare-before`, `commit-after`, `wait` | SW-05, SYS-07 | F04, A06 / A07, H03 | Real schedules, external supervision and hardware response |
| `test_load10_triplex`, `test_restart10`, `--restart` | HW-15, SW-04 | F06, A09, H09 | Trusted version origin, update authority, power loss on actual storage and rejoining |

The [requirements register](../../runtime/trace.csv), [gates](../gates.csv) and [physical tests](../hil_cases.csv) retain their own identifiers. These links express relevance only. All crewed-flight gates are open and all physical tests remain unexecuted.

## What informed the design

| Primary source | Method and limits |
|---|---|
| [RTEMS 6.3 condition example](https://docs.rtems.org/docs/6.3/eng/req/howto.html#example), [traceability](https://docs.rtems.org/docs/6.3/eng/req/traceability.html), [prequalification](https://docs.rtems.org/docs/6.3/eng/prequalification.html) | Specify inputs and postconditions before generating trials. Check planned counts and omissions. Final qualification depends on the target system and hardware. |
| [ESA presentation, 2018, slides 3–5](https://microelectronics.esa.int/gr740/rtems-smp-02122018-FSC_v3.pdf) | Slide 3 describes the EDISOFT variant based on RTEMS 4.8.0 as DAL-B qualified with a separately licensed data pack. Slide 5 places DO-178C outside the separate SMP contract. These statements confer no civil aviation level on upstream RTEMS or this project. |
| [Phoenix sample project](https://github.com/phoenix-rtos/phoenix-rtos-project), [January 2026 announcement](https://phoenix-rtos.com/2026/01/12/phoenix-systems-and-licrit-announce-partnership-towards-aviation-certification-of-phoenix-rtos-178/) | Distinguish the interface, actual kernel and delivered evidence. The announcement describes ongoing work, initially targeting the microkernel up to DAL B. This project runs two self-contained APEX fixtures. |
| [wolfBoot backup and restore](https://www.wolfssl.com/products/wolfboot/), [wolfCrypt avionics product](https://www.wolfssl.com/wolfssl-support-178-dal/) | Exercise trial, confirmation and fallback separately. Our experiment uses RAM parameter records only. Neither product is integrated. |
| [FlyONSPEED](https://www.flyonspeed.org/), [Open-DO interview](https://opensource.com/government/13/4/can-do-interview) | Help contributors follow [hardware design](../../hardware/README.md) through tests and counterexamples. A change should identify the affected assumption, a reproducible failure and a comparison after the fix. |
