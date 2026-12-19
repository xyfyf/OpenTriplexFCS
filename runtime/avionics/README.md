# VxWorks 653 and INTEGRITY-178 integration review

[简体中文](README.zh-CN.md) · [Reproduce the study](../../docs/v011/Reproduce.md) · [Results and adverse cases](../../docs/v011/Review.md) · [Reentry and configuration agreement](../../assurance/simulation/Interfaces.md) · [Legacy APEX10](APEX10.md)

**Evidence level — host interface tests.** A common partition application runs against two intentionally different synthetic C bindings. These exercise APEX calls, sampling, state changes and error handling. Both layouts are project assumptions. No supplier headers, SDK build, commercial kernel, generated partition, physical I/O or demonstrated temporal or spatial isolation are present.

## Run the host matrix

Follow the [build guide](../CMAKE.md) from the repository root. These commands assume a 64-bit host, Python 3.12, GCC with C++20 support and a build at `../triplex-build`. Other options include `--cc clang++` or `--zig /path/to/zig`. Omitting `--build` compiles the two fixtures directly with NAV15 and rate PID disabled. CMake defaults to NAV24 with rate PID enabled.

Use `python3 -B runtime/avionics/cross11.py --zig /path/to/zig --compile-only` to build and link the e500mc and Cortex-R5 partition and codec probes without loading an emulator or executing either image.

```sh
python3 -B runtime/avionics/run.py --cc g++ --build ../triplex-build
python3 -B runtime/avionics/paired11.py ../triplex-build
python3 -B runtime/avionics/capture11.py ../triplex-build --repeat 3 --out ../receipts
python3 -B tools/windows11.py ../triplex-build
python3 -B tools/stalls11.py ../triplex-build
python3 -B tools/restarts11.py ../triplex-build
python3 -B tools/launch11.py ../triplex-build
python3 -B runtime/avionics/test_contracts11.py
python3 -B runtime/avionics/test_project11.py
```

`host_vxworks653 --cases` and `host_integrity178 --cases` list the trials. Compare `host_vxworks653 tilt_checked_pre` with `host_integrity178 tilt_checked_post`. Frames start at zero, so `committed=7608` ends at frame 7607. `PASS` means the test observed its expected behavior. A test can intentionally reproduce a missed detection, rejection or stopped calculation.

## v0.12 bench partition

`bench_vxworks653` and `bench_integrity178` connect the same [bench application](../../hardware/partition/app12.cpp) to `p11_launch`. The `P11_ENABLE_BENCH12` build adds [profiles](../../hardware/sil/cases12.cpp) 1200 through 1241. Startup checks the planned release, profile and frame count before reserving the epoch. Cold startup uses 1. The host `--warm` path uses simulated storage at epoch 2 and begins from the same initial state. This checks stale authorization after restart. Airborne takeover remains open.

```sh
b=../triplex-build
"$b/bench_vxworks653" spi --frames 225
"$b/bench_integrity178" spi --frames 225 --warm
python3 -B hardware/test/campaign.py "$b" ../bench-check --quick
```

All four fields of the 48 B input must be zero. Output fields are masks for votes, ready receivers, stale permissions and rejected sources. After `PREPARED` the application still compares votes, selection, observed source sets and commands across ten receivers. The table below lists bench image and application sizes for both navigation configurations. `P11Images` must still fit its largest member, with stack and system overhead accounted for separately. The internal 272 B message and external 48 B sampling port are different interfaces. The internal 3,200 to 3,500 µs transmission window and scripted APEX clock run on separate timelines. Adding them cannot establish physical timing.

The [reproduction guide](../../docs/v012/Results.md) covers 42 cases. Both injections below should exit with code 3. Compare `committed`, `discarded`, `diagnostics`, `after` and `hm`.

```sh
"$b/bench_vxworks653" nominal --frames 12 --inject pre
"$b/bench_integrity178" nominal --frames 12 --inject post
```

## What differs between the two candidates

| Check | VxWorks 653 candidate | INTEGRITY-178 candidate |
|---|---|---|
| Selector and family ID | `P11_VXWORKS653`, 653 | `P11_INTEGRITY178`, 178 |
| Synthetic tick and widths of process and port IDs | 1 ns, both 4 bytes | 1,000 ns, both 2 bytes |
| Synthetic stack and priority | 65,536 × 1 B, 21 | 32,768 × 2 B, 37 |
| Synthetic process attribute size, entry offset and name capacity | 72 B, 16 B, 32 B | 64 B, 48 B, 24 B |
| First supplier review | Exact release, CPU and board support, APEX components, module schedule and configuration tools, BSP errata, available assurance data and rights | Product variant, active cores, APEX interface package and restricted services, MULTI version, resource configuration, recovery and life cycle data |
| Host evidence | 92 scenarios | 93 scenarios including a first release not representable in whole microseconds |

The numbers describe the [host fixtures](host/fixture11.h) and [measured host layouts](../../docs/v011/data/layout.csv). **Do not copy them into a supplier configuration.** There is no assumption of API equivalence or support for either the TMS570LC4357 or P3041. Obtain a supported configuration for a specific product, CPU revision, board, core configuration, compiler, BSP and service package.

[Binding selection](binding11.h) rejects missing, conflicting or fixture-contaminated external declarations. Per fixture, the compiler must reject 13 parameter or member-range defects, 12 layout defects, 12 incorrect service declarations, one bad entry point and three invalid schedule constants, 41 rejections in total. [services11.h](services11.h) uses C++20 to check the exact local function pointer types. The public adapters and host doubles keep C linkage. Use reviewed, named wrapper functions where the underlying declaration differs. [abi11.py](abi11.py) generates 32 C++20 assertions over three structures and 13 fields, checking size, alignment, offset and member width. [review11.cpp](review11.cpp) additionally checks ID, name, message, timing, stack and storage assumptions. Compatible local signatures and layouts still need formal review of supplier declarations, calling conventions, enumerations, signedness, linkage, byte order and service behavior.

## Process and service contract

[apex11.cpp](apex11.cpp) and [apex11.h](apex11.h) use ARINC 653 Part 1 service names. This table defines the local subset. Reconcile each declaration with the controlled standard revision and supplier binding.

| Service | Project use |
|---|---|
| `GET_PARTITION_STATUS` | Check cold or warm start, a 5 ms period and a duration from 3.5 to 5 ms. A reported duration cannot prove contiguous availability. |
| `CREATE_SAMPLING_PORT`, `GET_SAMPLING_PORT_STATUS` | `T11_SIL_IN` is the destination and `T11_SIL_REVIEW` the source. Check names, distinct valid IDs, direction, 48 bytes and a 2 ms refresh period. |
| `CREATE_PROCESS`, `START`, `SET_PARTITION_MODE` | Start a single `T11_SIL` periodic process, request HARD and a 3.5 ms budget, then enter NORMAL. Initialization cannot rely on returning after a successful mode change. |
| `GET_TIME`, `READ_SAMPLING_MESSAGE` | Check local clock, validity, actual length, integrity, version, profile, epoch, frame and sample age. |
| `WRITE_SAMPLING_MESSAGE` | A `PREPARED` diagnostic grants no control authority or confirmation of a commit. |
| `PERIODIC_WAIT` | Wait once between frames. No catch-up loop. |
| `RAISE_APPLICATION_ERROR`, `STOP_SELF` | On the first runtime fault preserve the reason, discard any pending image, attempt one eight-byte project event and stop. The caller handles initialization failures. |

Install `P11Plan` only once per fresh process image for 1 to 40,000 frames. Derive `release_ns` from the module schedule on the same epoch as the process clock. Require `epoch` strictly greater than `previous_epoch`. A single owner retains the context throughout the run. Read `p11_review()` after termination. There is no concurrent writer protection or airborne re-admission logic. Process termination alone gives no aircraft recovery strategy.

[Wire format](../src/link11.cpp) uses 48 bytes in big-endian order. Bytes 0–3 hold `OTF1` and 4–7 hold a 16-bit version and a 16-bit type. Offsets 8, 12 and 16 hold a 32-bit epoch, frame and profile. Offset 20 holds a 64-bit timestamp in ns. Offset 28 holds four signed 32-bit fields. Offset 44 holds the CRC-32C of the preceding 44 bytes. CRC cannot authenticate a producer. The hover input supplies NED millimetres and milliradians of yaw. The [tilt callback](mission_port11.cpp) selects internally generated stimuli with profile IDs 611–622 and requires four zero fields. It returns the vote mask, phase, air flags and limit flags only.

## Checked startup from the schedule

The [startup implementation](launch11.cpp) and [caller types](launch11.h) connect scheduling, generation reservation and clock checks to one application. `p11_launch` uses a `P11Images` union to select hover profile 610 or tilt profiles 611 through 622 with 1 to 27,600 frames. Supply a major frame origin, initial slot, independently specified scheduled release, installation identity, current counter, two slots, counter callback and witness clock. Keep contexts alive under a single owner.

1. Private object compilation takes major frame, phase and clock error from the `P11-C1` schedule. Declared error must fit within the assumed 10 µs single-clock reserve. The [configuration checks](test_contracts11.py) reject 43 defects per fixture. Startup validates parameters, slot, tick alignment and the full mission time horizon. It checks `major origin + phase + slot × 5 ms` against the caller's first release. A rejection here leaves the journal untouched.
2. Reserve a generation for the owner and profile. A reservation or readback failure precludes APEX installation. Once advanced, the counter must stay advanced even if entry into NORMAL fails. Re-entry on the same image returns `P11_BOOT_REPEAT` and preserves the first result.
3. Install exclusively through `p11_install_checked`. A transition to NORMAL can dispatch the process before the initializer returns or prevent its return. `p11_boot_review` can still be `BUSY`. Inspect `p11_review` after termination for the runtime outcome. `STARTED` can coexist with failure on the first frame due to late dispatch, invalid witness identity or an old input.

An [independent script](../../tools/launch11.py) checks [110 startup observations](../../docs/v011/portability/launch.csv) against a 100 ms major frame with twenty 4 ms windows and 0.5 ms phase. Each fixture has 55 trials, including all 20 valid slots and the adjacent invalid index, cold and warm starts, complete tilt, replay, simulated power interruption and port and mode errors. `boot` follows `P11BootCode`. The sentinel 4294967295 in `reserve` means no reservation attempt. `epoch` is a successfully reserved generation. `counter` is the separately observed value. `advances` counts attempts, `starts` counts APEX START calls, and `committed` counts accepted frames. Read these separately.

Run `launch_vxworks653 mission` and `launch_integrity178 mission` for the full startup-to-tilt sequence. `set_mode` retains generation 2 without a commit. `power_cut` loses acknowledgment after advance, leaving counter 2 with an unsuccessful reservation. The bank is held in host memory. Physical persistence, clock provenance, partition loading and arbitrary power interruptions remain unverified. Count startup cases separately from the [restart matrix](../../docs/v011/data/restarts.csv).

## Time and state changes

The [hover](../src/stage11.cpp) and tilt applications copy the full current image into the other buffer before evaluating a frame. Only a successful check permits a change of active index. A rejected frame, failed write or pre-commit overrun leaves the current image unchanged.

Compile-time `sizeof` values in bytes for GCC 13.3 on x86-64 follow. Double buffers include bookkeeping. All columns exclude stack, other globals and kernel objects. Verify sizes with the target toolchain.

| Navigation and rate PID | Hover double buffer | Tilt double buffer | Single bench image | Bench double buffer | `P11Images` |
|---|---:|---:|---:|---:|---:|
| NAV15 / OFF | 51,704 | 26,800 | 16,792 | 33,888 | 51,704 |
| NAV24 / ON | 101,720 | 78,192 | 42,488 | 85,280 | 101,720 |

- Local due time is `release_ns + frame × 5,000,000` ns. Start within 0–250 µs inclusive. Complete the read and computation before 3,200 µs. Pass the final local check after the diagnostic write before 3,500 µs. Age at read is 0–2,000 µs. These limits are experimental.
- `p11_install_checked` also reads a second clock at release, receipt, computation, before commit and after commit. Require expected source, frame, checkpoint and strictly increasing time. Assume 10 µs uncertainty per clock, at most 20 µs difference and a 100 µs tail reserve. Start within 10–240 µs, read and compute before 3,190 µs, accept age 20–1,980 µs and inspect before 3,390 and 3,490 µs around the state switch. Missing second clock input is rejected.
- `tilt_checked_pre` issues 7,609 diagnostics but commits only 7,608 frames. `tilt_checked_post` detects a late switch after 7,609 commits and can only report it. Independent enforcement, receiver behavior and authority remain open.
- The [window matrix](../../docs/v011/data/windows.csv) contains 1,182 two-frame trials. Each fixture and mode gets 180 timing combinations plus 17 input defects. In the 180-point grids the local clock alone misses 104 violations. The separate clock misses zero, blocks 168 and flags two after commit. Shared clock errors still hide 36. Some rejections are conservative. The four bits of `breach` denote release, age, computation and final commit. These conclusions depend on the injected grid and simulated time bases.

## Restart, streamed state and elapsed time

[epoch11.cpp](epoch11.cpp) implements `e11_reserve` for an offline restart experiment. Each 24-byte slot includes a format, owner, profile, epoch, complement and CRC-32. Validate the current slot, write and read back its alternate, request an atomic change from the external simulated monotonic counter and check again. Populate the plan only after success. With a one-generation rollback and an already complete next record, `E11_SKIPPED` consumes the ambiguous generation without starting the trial. A corrupted current slot never causes fallback to an older slot. There is no persistence driver. `p11_install` does not reserve an epoch automatically.

[528 cross-process trials](../../docs/v011/data/restarts.csv) include 24 interrupted writes and 192 one-bit corruptions of the current slot per fixture. `shared-rollback` admits an old message after both stores and the time origin roll back together. In `same-domain` a second producer can reproduce a logical identity. Independent installation identity, monotonic storage, power-interruption tests and re-admission rules are still needed.

[Partition receipts](../../docs/v011/data/partitions.csv) record 333,279 commits per family. There are 91 comparable normalized cases. The last signed tick in `overflow_ticks` is a representable late timestamp at 1 ns and a conversion overflow at 1,000 ns. Check the two status codes separately. `last_prepare` uses different last representable ticks. `inexact` only applies to the microsecond fixture. FNV-1a covers committed diagnostic bytes only.

[Paired checks](paired11.py) compare 19 partition scenarios with 12 direct invocations and cover 332,429 committed tilt frames per fixture. `--states` streams binary stdout for the test harness. Capture it through the script. Each record is 392 bytes with eight big-endian 32-bit integers for frame, phase, votes, selection, air flags, supply loss, limits and failed stations. There are 45 big-endian binary64 fields for position, velocity, quaternion, angular velocity, 16 actual effector values and 16 requests. The compact [SHA-256 records](../../docs/v011/data/paired.csv) follow exact byte comparisons. All three paths share dynamics and controls and can reproduce the same algorithmic defect.

[Host times](../../docs/v011/data/elapsed.csv) come from an OS monotonic clock around the first `GET_TIME` of each frame through entry to `PERIODIC_WAIT` or `STOP_SELF`. Some test instrumentation is included. Actual partition preemption is absent. Run `--timing` separately from `--states`. Observations depend on host load and cannot establish target WCET, stack bounds or scheduling margin.

The initial and [repeat](../../docs/v011/portability/repeat.csv) captures each cover 60 timed missions. The second recorded 722 callbacks at or above 3.5 ms with a maximum of 48.2413 ms. The [timing comparison](../../docs/v011/Portability.md) retains single-clock rounding, delay during commit and shared clock counterexamples. A separate two-frame hover program injects hypothetical pauses in 7,720 additional cases. Host callback time never drives an actual APEX clock.

## After licensed materials become available

For the extended bench application append `--bench12` to the external object build in step 7 below. This option requires `--target`, `--project` and `--objects`. It adds five sources and checks the reviewed state capacity. The `bench12` field in `object-receipt.json` records the choice. The vendor toolchains have not run. Neither host checks nor an object inventory establishes target readiness.

1. Run `python3 -B runtime/avionics/intake11.py --out ../private-p11` for two disabled templates in a new external directory. `contracts11.py --examples` produces separate synthetic examples. Keep project inputs distinct.
2. Maintain a private `P11-1` manifest per family. Record SDK, BSP, board, processor, compiler version, review ID and a SHA-256 digest for seven distinct inputs named `compiler`, `mapping`, `sdk_record`, `bsp_record`, `module_schedule`, `hm_table` and `memory_map`. Hashes identify bytes without establishing authenticity or license rights.
3. Replace the disabled placeholder in `p11_project.h` with a reviewed mapping. Define APEX types, services, family, time and stack units, priority, HM code, reserved invalid process and port IDs and `P11_MAPPING_REVIEWED`. Document any service conversions and error mapping in the private adapter. Keep synthetic headers out of the supplier configuration.
4. [P11-I1](intake11.py) records the controlled service references, APEX revision and field layouts. Record each member as `[offset, size]` in bytes, independently checked for the actual compiler options. BSP references cover CPU, startup, schedule, caches and DMA, time source, warm epochs, HM and isolation.
5. [P11-C1](contracts11.py) checks coverage and non-overlap on the selected CPU, ports and arrival budgets, RX code, R constants, RW data and stack, DMA write restrictions and declared stack use. Cover application, deadline, memory, stack, hardware and initialization events in the HM table. Reconcile these review records with supplier-generated tables and the actual link map.
6. Validate offline with the two commands below. Missing projects or unfilled placeholders should return 2. Validation alone never executes the compiler.

```sh
python3 -B runtime/avionics/run.py --target vxworks653 --project ../private-p11/vxworks653/p11-private.json
python3 -B runtime/avionics/run.py --target integrity178 --project ../private-p11/integrity178/p11-private.json
```

7. After private review, explicitly append `--objects ../vx-objects` or `--objects ../gh-objects` respectively. This executes the specified local compiler. Supply only trusted inputs. The driver requires C++20 and compatible `-I -D -c -o` arguments. Compile the generated layout check first, then each project source. Successful receipts are marked `OBJECTS_ONLY`. Transitive SDK headers and toolchain internals are unverified. Failed directories can contain intermediates. Choose a fresh directory for a retry.
8. In the private project, baseline dependencies and demonstrate linking, loading, scheduling, isolation, resets, bus contention, thermal stress, stack bounds and HM actions. Map evidence to [H03, H08, H09, H11 and H13](../../assurance/hil_cases.csv). Substantiate the first release and `p11_install_checked` clock model. Resolve [GPL obligations](../../LICENSE) and proprietary distribution rights before any redistribution. Keep supplier packages, credentials, customer data and internal receipts out of the public repository.
