# POSIX periodic messaging check

[简体中文](README.zh-CN.md)

[`periodic_probe.cpp`](periodic_probe.cpp) exercises two threads, a POSIX message queue and a periodic producer against synthetic data. The producer uses a monotonic clock and requests releases 5 ms apart. The queue uses a real-time clock for the receive timeout.

Run from the repository root on Linux with a C++20 compiler and POSIX message queue support.

```bash
build_dir="$(mktemp -d)"
c++ -std=c++20 -O2 -Wall -Wextra -Wpedantic -Werror -Wconversion \
  -Wno-missing-field-initializers -fno-exceptions -fno-rtti -fno-fast-math -ffp-contract=off -pthread \
  bench/rtos/periodic_probe.cpp -lrt -o "$build_dir/periodic_probe"
"$build_dir/periodic_probe"
```

| Case | Expected result |
| --- | --- |
| Nominal | Accept 16 messages in order |
| Duplicate | Accept the same 16 unique messages and count one duplicate |
| Missing | Accept 15 messages and time out waiting for the final one |

A successful run prints `OTLAB RESULT PASS` and exits with status 0. Each run uses its own queues and releases them before exiting. The program runs without any flight hardware. Use the [physical bench plan](../../assurance/Bench.md) for deadline measurements, timestamp checks and fault injection on a target board.
