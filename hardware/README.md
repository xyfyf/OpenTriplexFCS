# Flight computer bench hardware

[简体中文](README.zh-CN.md) · [Home](../README.md) · [Control flow](../docs/v012/Guide.md) · [Fault experiments](../docs/v012/Results.md) · [Assurance](../docs/v012/Assurance.md)

**Design status.** v0.12 includes four KiCad 9 schematics for a single bench lane, one sensor adapter PCB, parts and pin lists, and executable grant logic. Three lanes run together only in software. The processor, independent supervisor, physical transceivers, sensor modules and isolated supplies still require selection and verification. There is no complete flight computer PCB, production release or power-on record.

![KiCad rendering of the bare Sense adapter](../docs/v012/Sense.png)

*Bare two-layer, through-hole Sense adapter. No components are fitted in this rendering.*

## Interfaces

| Project | Scope | Open work |
|---|---|---|
| [Link](kicad/Link.kicad_sch) | Current-limited 24 V lab input, 3.3 V buck supply, slow watchdog, transmit permission and isolated diagnostic serial port. J2 pairs with Lane J3. | Input transients, coordinated protection, loop stability, thermal behavior, separate host power and backfeed. |
| [Lane](kicad/Lane.kicad_sch) | Boundaries for compute (COM), monitor (MON) and timing modules. J10/J11 and J20/J21 are the A/B module interfaces. | Module internals, clocks and clock-domain crossings, transceivers, independent final inhibit and readback. Shares a reference with Link. |
| [Sense](kicad/Sense.kicad_sch) · [PCB](kicad/Sense.kicad_pcb) | Inertial SPI, GNSS serial, shared auxiliary I²C and a separate observation path. | Module voltages, startup, harness, magnetic interference, pressure lines, synchronization and independence of reference instruments. |
| [Branch](kicad/Branch.kicad_sch) | Alternative to Sense J5 through J7 using three external I²C controllers and separate positive supplies with a common return. | Schematic only. Check current limiting, supply coupling, return faults, pin backfeed and shared processors. |

Look up each `board,ref` in the [BOM](kicad/bom.csv) and [pin table](kicad/pins.csv). The four drawings contain 168 references, 457 pins and 102 local nets. Branch is an alternative, so these totals do not represent one assembled computer. Open the corresponding `.kicad_pro` in KiCad. The project includes symbols, footprints and library tables. Only Sense has a board layout. It measures 132.08 × 83.82 mm, with nominal thickness 1.6 mm, 36 footprints, 81 pads, 65 segments and two rear return zones. The 7.62 mm design gap between return regions establishes no isolation voltage rating.

| Sense interface | Signals from pin 1 | Software |
|---|---|---|
| J1 / J2 | J1 carries 3V3 and GND. J2 carries SCK, MOSI, MISO, CS_N, SDA, SCL, GNSS_RX and GND. | [Host bus model](../runtime/src/observe10.cpp). J2 has no positive supply pin. |
| J3 | 3V3, IMU_SCK, IMU_SDI, MISO, IMU_CS_N, GND | [ICM-42688-P](../engineering/sensors/drivers/icm42688p.cpp) |
| J4 | GNSS_TX, GND. The receiver has its own power. | [UBX byte parser](../engineering/sensors/drivers/ubx_nav.cpp) |
| J5 / J6 / J7 | 3V3, SDA, SCL, GND. Seven-bit addresses 0x76, 0x1E and 0x28 respectively. | [BMP280](../engineering/sensors/drivers/bmp280.cpp), [LIS3MDL](../engineering/sensors/drivers/lis3mdl.cpp), [MS4525DO](../engineering/sensors/drivers/ms4525do.cpp) |
| J8 / J9 | W_CLK, W_DATA, W_CS_N, W_GND. The separate region connects only the witness adapter and MON. | [Vertical reference model](../runtime/src/vertical11.cpp) supplies synthetic values. Physical protocol open. |

## Electrical checks

The [analysis](analysis/levels.py) reads values from the BOM. The [630 cases](analysis/corners.csv) include earlier options, trial values and the current drawing. ngspice 42 reproduces the same ideal passive networks within about 0.50 µV and 0.0051 ns. The following project screens leave full-temperature device behavior, transient simulation and measurement outstanding.

| Question | Observation and change |
|---|---|
| Can a disconnected power-good or watchdog input remain high? | At assumed leakage of 0–50 µA the earlier 10 kΩ / 47 kΩ and trial 4.7 kΩ / 18 kΩ pairs reached 2.374 V and 0.909 V disconnected. The drawn 3.9 kΩ / 13 kΩ pair reached 0.657 V disconnected and at least 2.146 V released. The 165 Ω power-good model does not establish the watchdog's low level over temperature. |
| How quickly does permission fall? | At 50–400 pF the trial 10 kΩ pull-down exceeded 5 µs in 24/120 cases. With 5.6 kΩ the longest time to 0.8 V was about 4.205 µs. |
| Does I²C meet the rise-time screen? | With 2.2 kΩ pull-ups, **12 of 30 cases exceeded 300 ns** from 30% to 70%, all at 200 or 400 pF. Only 50, 100 and 150 pF passed in this discrete sweep. Include module pull-ups, harnesses and probes when measuring rise time, sink current and low level. |
| What does the buck estimate cover? | A separate 96-corner ideal continuous-conduction estimate gave 3.261–3.369 V and inductor ripple of 0.220–0.500 A peak to peak. Verify limiting, saturation, effective capacitance, cooling and loop behavior. No supplier switching model ran. |

Device references are TI's [LMR36510](https://www.ti.com/lit/ds/symlink/lmr36510.pdf), [TPS3431](https://www.ti.com/lit/ds/symlink/tps3431.pdf), [SN74LVC1G08](https://www.ti.com/lit/ds/symlink/sn74lvc1g08.pdf), [SN74LVC1G126](https://www.ti.com/lit/ds/symlink/sn74lvc1g126.pdf) and [ISO7721](https://www.ti.com/lit/ds/symlink/iso7721.pdf). For TPS3431 with CWD tied to VDD via 10 kΩ and SET1 high, timeout spans 170–230 ms, typically 200 ms. This slow supervisor cannot enforce a 5 ms frame deadline.

## Permission and delivery

- The [RTL](logic/guard12.v) and [C++20 model](logic/guard12.cpp) model two clock domains. A 5 ms period has 50 assumed 100 µs slots. One completion toggle is required in slots 2 through 31. Both gates must qualify slots 32 through 34. Reset requires observing ARM low then high. A second path can limit some single-clock faults. Both clocks freezing during a high grant remains a counterexample.
- The [verification script](logic/verify.py) compares reference vectors with RTL and post-synthesis simulation. Both matched all 269,917 vectors in the archived C run before the C++20 migration. Yosys checks local assertions over 107 cycles and by induction, plus combinational logic. The test rejects an intentionally miswired B request. Physical timing, metastability, asynchronous reset release, glitches and clock independence remain open.
- [OT12](sil/transport12.cpp) is an in-memory format. Each 272 B packet contains a 20 B big-endian header, 31 binary64 values and 4 B CRC-32C. Checks cover source, path, epoch, frame, release and arrival time. The window is [3,200, 3,500) µs and maximum age is 200 µs. Conflicting copies exclude the source. CRC provides no authentication. The enclosing APEX timing experiment uses a separate synthetic timeline.
- A nominal frame delivers 60 copies across three sources, two paths and ten destinations. The main bench omits physical serialization, switch queues and transceiver delays. A packet has 2,176 bits. An output serializing three unicast copies in 200 µs would need at least 32.64 Mbit/s for payload alone. Budget topology, multicast, protocol overhead and margins separately.

## 480 queue schedules

[triplex_wire](analysis/wire12.cpp) starts with the same nominal first frame each time. It applies per-copy queue delays to `b12_step` and runs the actual encoder, receiver, voter and commit logic. An [independent calculation](analysis/network.py) advances queues in rational arithmetic and checks [every row](analysis/delivery.csv). These cases are separate from the 42 long missions with fixed delay.

All sources release at 3,200 µs. A and B run concurrently with three parallel inputs each. Charge 272 B plus 42 B for the preamble, tagged header, checksum and reserved gap. Assume store and forward. Age includes fixed delay, one input transmission, the output sequence up to and including this copy, and any prior load. Round up to µs once. Rates are 10, 50, 100, 250 and 1,000 Mbit/s. Fixed delays are 10, 100 and 110 µs. Prior loads are 0, 1,200, 1,542 and 3,084 B. For ten parallel outputs or a single serial replication queue, test identical order, reversed B order, A only and extra load limited to destination 9.

| Example at 100 Mbit/s | Oldest copy | Result |
|---|---:|---|
| Parallel, same order, empty, 10 µs fixed | 111 µs | Three votes at all receivers |
| Serial, same order, empty, 10 µs fixed | 789 µs | Only receivers 0 and 1 can vote, `NO_PAIR` |
| Parallel, same order, 1,200 B ahead at receiver 9 only, 10 µs fixed | 207 µs | Two votes at receiver 9, three elsewhere, `SPLIT` |
| Parallel, same order, empty, 100 µs fixed | 201 µs | Only P1 and P2 at every receiver, commit |
| Same with B reversed | 201 µs | Three distinct sources after merging, 20 late copies |

Of 480 schedules, 148 commit, 327 lack a pair at one or more receivers and 5 have local quorums with different views. The distribution depends on the chosen grid. Reverse ordering does not guarantee integrity after loss of a path. Bursty traffic feedback, retransmission, real switches, measured clocks and a worst-case scheduling proof remain outside the model.

## Check and revise

From the repository root, the first five commands use only Python 3.12. Additional checks need KiCad 9 CLI, ngspice, GCC, Icarus Verilog and Yosys. Select fresh output directories outside the repository.

```sh
python3 -B hardware/cad/generate.py
python3 -B hardware/cad/review.py
python3 -B hardware/test/test_drawings.py
python3 -B hardware/analysis/levels.py
python3 -B hardware/analysis/network.py
python3 -B hardware/cad/review.py --native ../cad-export
python3 -B hardware/cad/review.py --read ../cad-export
python3 -B hardware/analysis/levels.py --spice ../passive
python3 -B hardware/logic/verify.py ../logic
```

After building the host programs run `python3 -B hardware/analysis/network.py --binary ../ot12-linux/triplex_wire` to check the C++ receiver. KiCad 9.0.9 reported zero findings in all four schematic ERC runs, Sense DRC, unconnected items and schematic parity. `--native` also exports PDFs, XML netlists and JSON reports. The checker compares the exported connections pin by pin and examines specific layout geometry and nets. [Negative tests](test/test_drawings.py) cover miswiring, broken tracks and return-zone errors.

KiCad 9.0.2 JSON may omit `included_severities`. The older format is accepted only during a fresh `--native` check that requests all severities and fails on violations. `--read` always requires explicit error and warning coverage. Both paths check unconnected items, parity and every sheet's findings.

[boards.py](cad/boards.py), [footprints.py](cad/footprints.py) and [generate.py](cad/generate.py) define the drawings, parts lists and local libraries. `generate.py --write` overwrites generated files. Edit the PCB in KiCad, synchronize it separately and review the differences. See the [hardware-in-the-loop plan](../assurance/hil_cases.csv).
