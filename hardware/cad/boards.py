# SPDX-License-Identifier: GPL-3.0-or-later
"""Bench schematics, in pin-number order. No package or flight wiring release.

A module header models the driver/receiver visible *to* this board. For
example, an output at a COM header is sourced by the external computer.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Pin:
    name: str
    net: str
    kind: str
    side: str


@dataclass(frozen=True)
class Part:
    ref: str
    value: str
    pins: tuple[Pin, ...]
    shape: str
    remark: str


@dataclass(frozen=True)
class Board:
    name: str
    title: str
    description: str
    columns: tuple
    notes: tuple


TYPES = dict(i="input", o="output", z="tri_state", d="open_collector",
             b="bidirectional", p="passive", v="power_in", s="power_out")


def block(ref, value, form, memo, shape="ic"):
    """A token is name:net:electrical-kind:side. Pin number is positional."""
    pins = []
    for word in form.split():
        name, net, kind, side = word.split(":")
        assert kind in TYPES and side in ("L", "R")
        pins.append(Pin(name, net, TYPES[kind], side))
    return Part(ref, value, tuple(pins), shape, memo)


def header(ref, value, form, memo="Module boundary. Review voltage and reset state."):
    # Put external drivers on the right side, receivers on the left.
    fields = []
    for word in form.split():
        net, kind = word.split(":")
        side = "R" if kind in ("s", "o", "d", "z") else "L"
        fields.append(f"{net}:{net}:{kind}:{side}")
    return block("J" + str(ref), value, " ".join(fields), memo, "header")


def two(ref, value, first, second, note="", shape=""):
    kind = shape or ref[0]
    labels = ("K", "A") if kind == "D" else ("1", "2")
    form = f"{labels[0]}:{first}:p:L {labels[1]}:{second}:p:R"
    return block(ref, value, form, note, kind)


def r(n, value, a, b, note="1 percent unless noted"):
    return two(f"R{n}", value, a, b, note)


def c(n, a, b, value="100nF 16V"):
    return two(f"C{n}", value, a, b, "X7R. Verify effective capacitance under bias.")


def probe(n, net):
    return block(f"TP{n}", net, f"TP:{net}:p:L", "Passive observation only", "test")


def flag(n, net):
    return block(f"#FLG{n:02}", net, f"SRC:{net}:s:L",
                 "Power source through a passive part. No fitted part.", "flag")


def logic(n, a, b, y, v, g):
    return block(f"U{n}", "SN74LVC1G08DBV",
                 f"A:{a}:i:L B:{b}:i:L GND:{g}:v:L Y:{y}:o:R VCC:{v}:v:R",
                 "DBV. Two-input AND. Check loading and unpowered I/O.")


U, G = "IO_3V3", "IO_GND"
H, Z = "HOST_3V3", "HOST_GND"
V, R = "LOGIC_3V3", "REF_GND"

LINK = Board(
    "Link", "Bench supply and isolated diagnostic UART",
    "24 V limited lab input   /   local 3.3 V only   /   isolated host side   /   one lane",
    (
        ("01   Input and converter", [
            header(1, "Current-limited 24 V", "LAB24:s IO_GND:s", "Bench source only"),
            two("F1", "Fuse TBD", "LAB24", "FUSED", "Choose rating and interruption capacity for the bench"),
            two("D1", "Series diode TBD", "VIN_P", "FUSED", "Pin 1 cathode, pin 2 anode. Check surge and loss."),
            flag(1, "VIN_P"),
            c(1, "VIN_P", G, "2.2uF 100V"), c(2, "VIN_P", G, "220nF 100V"),
            block("U1", "LMR36510ADDAR",
                  "PGND:IO_GND:v:L VIN:VIN_P:v:L EN:VIN_P:i:L PG:PWR_OK:d:R "
                  "FB:FB:i:L VCC:VCC_INT:o:R BOOT:BOOT:p:R SW:SW:s:R PAD:IO_GND:v:L",
                  "DDA. 400 kHz. Exposed thermal pad represented by pin 9."),
            c(3, "VCC_INT", G, "1uF 16V"), c(4, "BOOT", "SW"),
            two("L1", "22uH", "SW", U, "Check saturation, DCR, EMI and temperature"),
            flag(2, U), r(1, "100k 0.1%", U, "FB", "Divider upper 0.1 percent"),
            r(2, "43.2k 0.1%", "FB", G, "Divider lower 0.1 percent"),
        ]),
        ("02   Rail and slow watchdog", [
            c(5, U, G, "22uF 25V"), c(6, U, G, "22uF 25V"), c(7, U, G, "22uF 25V"),
            r(3, "3.9k", U, "PWR_OK"),
            block("U2", "TPS3431SDRBR",
                  "VDD:IO_3V3:v:L CWD:CWD:p:L EN:IO_3V3:i:L GND:IO_GND:v:L "
                  "SET1:IO_3V3:i:L WDI:WDI:i:R WDO_N:WD_OK:d:R ENOUT:WD_OK:d:R PAD:IO_GND:v:L",
                  "DRB. WDO_N and ENOUT are open drain. Pad 9. Slow diagnostic only."),
            c(8, U, G), r(4, "10k", U, "CWD"), r(5, "3.9k", U, "WD_OK"),
            r(6, "47k", "WDI", G), logic(3, "PWR_OK", "WD_OK", "IO_OK", U, G),
            c(9, U, G), probe(1, U), probe(2, "WD_OK"),
        ]),
        ("03   Local serial inhibit", [
            header(2, "Lane J3", "TX_COM:o RX_COM:i WDI:o TX_REQ:o PWR_OK:i WD_OK:i "
                   "QUAL:o GATE:i IO_GND:p", "Same order as Lane J3. One common reference only."),
            r(7, "10k", "QUAL", G), r(8, "10k", "TX_REQ", G),
            logic(4, "TX_REQ", "QUAL", "REQUEST_OK", U, G), c(10, U, G),
            logic(5, "REQUEST_OK", "IO_OK", "GATE", U, G), c(11, U, G),
            block("U6", "SN74LVC1G126DBV",
                  "OE:GATE:i:L A:TX_COM:i:L GND:IO_GND:v:L Y:TX_IDLE:z:R VCC:IO_3V3:v:R",
                  "DBV. Active high output enable. Idle pull-up when disabled."),
            c(12, U, G), r(9, "4.7k", U, "TX_IDLE"), r(10, "10k", U, "TX_COM"),
            probe(3, "GATE"), probe(4, "TX_IDLE"),
        ]),
        ("04   Host isolation boundary", [
            header(4, "3.3 V host UART", "HOST_3V3:s TX_HOST:o RX_HOST:i HOST_GND:s",
                   "TTL levels. Host supply and return are separate from IO."),
            c(13, H, Z), r(11, "10k", H, "TX_HOST"),
            block("U7", "ISO7721D",
                  "VCC1:HOST_3V3:v:L OUTA:RX_HOST:o:L INB:TX_HOST:i:L GND1:HOST_GND:v:L "
                  "GND2:IO_GND:v:R OUTB:RX_COM:o:R INA:TX_IDLE:i:R VCC2:IO_3V3:v:R",
                  "SOIC-8 D. Non-F default high. Left side belongs to host.", "isolator"),
            c(14, U, G), probe(5, G), probe(6, Z), probe(7, "PWR_OK"),
            probe(8, "WDI"), probe(9, "IO_OK"), probe(10, "QUAL"),
        ]),
    ),
    ("Keep both host nets and the host return inside the isolation boundary.",
     "The slow watchdog releases after its reset delay. Fast permission comes from Lane.",
     "No creepage, EMI, thermal, transient or power-sequence qualification.")
)

def path(n, letter):
    x = letter + "_"
    k = 10 * n
    return [
        header(n, "COM SPI " + letter, " ".join(x + t for t in
               "SCK:o DO:o DI:i CS_N:o IRQ_N:i REQ:o READ:i PERMIT:i".split()) + " REF_GND:p"),
        header(n + 1, "Bench MAC " + letter, " ".join(x + t for t in
               "CLK:i MOSI:i DI:z SEL_N:i IRQ_N:d PERMIT:i READ:o".split()) + " REF_GND:p",
               "Externally supplied module. Final output inhibit and independent readback required."),
        r(k + 1, "33R", x + "SCK", x + "CLK"), r(k + 2, "33R", x + "DO", x + "MOSI"),
        r(k + 3, "33R", x + "CS_N", x + "SEL_N"), r(k + 4, "10k", V, x + "SEL_N"),
        r(k + 5, "10k", x + "REQ", R), r(k + 6, "5.6k", x + "PERMIT", R),
        r(k + 7, "10k", V, x + "IRQ_N"), r(k + 8, "10k", x + "READ", R),
        logic(n, x + "REQ", "QUAL", x + "PERMIT", V, R), c(n, V, R),
        probe(n, x + "PERMIT"), probe(n + 1, x + "READ"),
    ]


LANE = Board(
    "Lane", "Compute carrier and dual communications",
    "Three copies for P1 / P2 / P3   |   external compute, monitor and timing modules   |   logic level 3.3 V",
    (
        ("01   COM and monitor", [
            header(1, "Limited logic supply", "LOGIC_3V3:s REF_GND:s", "Carrier logic only"),
            c(7, V, R, "4.7uF 16V"),
            header(2, "COM diagnostic", "TX_COM:o RX_COM:i WDI:o TX_REQ:o PWR_OK:i WD_OK:i "
                   "QUAL:i GATE:i REF_GND:p", "External compute via a reviewed voltage adapter"),
            header(3, "Link J2", "TX_COM:i RX_COM:o WDI:i TX_REQ:i PWR_OK:d WD_OK:d "
                   "QUAL:i GATE:o REF_GND:p", "Ties IO_GND to REF_GND. Positive supplies stay separate."),
            header(4, "COM checkpoint", "DONE_TGL:o SNAP_TX:o SNAP_SCK:o SNAP_CS_N:o REF_GND:p"),
            header(5, "MON checkpoint", "SNAP_RX:i SNAP_CLK:i MON_CS_N:i MON_ALLOW:o "
                   "A_READ:i B_READ:i QUAL:i FAULT:i REF_GND:p WIN_FAULT:i"),
            r(1, "33R", "SNAP_TX", "SNAP_RX"), r(2, "33R", "SNAP_SCK", "SNAP_CLK"),
            r(3, "33R", "SNAP_CS_N", "MON_CS_N"), r(4, "10k", V, "MON_CS_N"),
            r(5, "10k", "MON_ALLOW", R), r(6, "10k", "QUAL", R),
            r(15, "10k", V, "FAULT"), r(16, "10k", V, "WIN_FAULT"),
            r(7, "13k", "PWR_OK", R), r(8, "13k", "WD_OK", R),
        ]),
        ("02   Frame and independent veto", [
            header(6, "External guard module", "TICK:i RESET_N:i ARM:i HEALTH:i MON_ALLOW:i "
                   "DONE_TGL:i FRAME_OK:o FAULT:o REF_GND:p WINDOW_OK:i",
                   "RTL contract. Separate module supply. Input conditioning and clock domain crossing TBD."),
            header(7, "Timing fixture", "TICK:o RESET_N:o ARM:o WINDOW_OK:o REF_GND:p FRAME_OK:i WIN_FAULT:o",
                   "Bench reference clock and distinct witness-window source required."),
            r(9, "5.6k", "FRAME_OK", R), r(10, "5.6k", "WINDOW_OK", R),
            r(11, "5.6k", "RESET_N", R), r(12, "5.6k", "ARM", R),
            r(13, "10k", "DONE_TGL", R), r(14, "10k", "TICK", R),
            logic(1, "PWR_OK", "WD_OK", "HEALTH", V, R), c(1, V, R),
            logic(2, "HEALTH", "MON_ALLOW", "READY", V, R), c(2, V, R),
            logic(3, "FRAME_OK", "WINDOW_OK", "SLOT_OK", V, R), c(3, V, R),
            logic(4, "SLOT_OK", "READY", "QUAL", V, R), c(4, V, R),
        ]),
        ("03   Path A", path(10, "A")),
        ("04   Path B", path(20, "B")),
    ),
    ("The two paths share COM, MON, power, return, guard and QUAL within a lane.",
     "Readback is an external module requirement. No live network or actuator wiring.",
     "Use one separate adapter per lane. Power, bus isolation and independence are open.")
)

S, SG = "SENS_3V3", "SENS_GND"
SENSE = Board(
    "Sense", "Sensor module interface",
    "One shared auxiliary I2C segment per lane   |   dedicated IMU SPI   |   GNSS receive only   |   local witnesses",
    (
        ("01   Reference and COM port", [
            header(1, "Limited sensor supply", "SENS_3V3:s SENS_GND:s",
                   "3.3 V candidate module rail. Verify each sensor board separately."),
            c(1, S, SG, "4.7uF 16V"), c(2, S, SG),
            header(2, "COM sensor header", "SCK:o MOSI:o MISO:i CS_N:o SDA:b SCL:b "
                   "GNSS_RX:i SENS_GND:p", "Logic adapter. Open-drain I2C required. Separate module power."),
            r(1, "33R", "SCK", "IMU_SCK"), r(2, "33R", "MOSI", "IMU_SDI"),
            r(3, "33R", "CS_N", "IMU_CS_N"), r(4, "10k", S, "IMU_CS_N"),
            r(5, "10k", "IMU_SCK", SG), probe(1, S), probe(2, SG),
        ]),
        ("02   Inertial and GNSS", [
            header(3, "ICM-42688-P module", "SENS_3V3:v IMU_SCK:i IMU_SDI:i MISO:z "
                   "IMU_CS_N:i SENS_GND:p", "3.3 V compatible adapter. SPI mode 0."),
            c(3, S, SG), r(6, "47k", "MISO", SG),
            header(4, "UBX navigation module", "GNSS_TX:o SENS_GND:p",
                   "Self-powered receiver. External configuration. UBX-NAV-PVT length 92."),
            r(7, "33R", "GNSS_TX", "GNSS_RX"), r(8, "10k", S, "GNSS_RX"),
            probe(3, "IMU_SCK"), probe(4, "IMU_CS_N"), probe(5, "GNSS_RX"),
        ]),
        ("03   Shared auxiliary I2C", [
            r(9, "2.2k", S, "SDA"), r(10, "2.2k", S, "SCL"),
            header(5, "BMP280 module   0x76", "SENS_3V3:v SDA:b SCL:b SENS_GND:p",
                   "7-bit 0x76. Address strap on module."),
            c(4, S, SG),
            header(6, "LIS3MDL module   0x1E", "SENS_3V3:v SDA:b SCL:b SENS_GND:p",
                   "7-bit 0x1E. Address strap on module."),
            c(5, S, SG),
            header(7, "MS4525DO adapter   0x28", "SENS_3V3:v SDA:b SCL:b SENS_GND:p",
                   "7-bit 0x28. Require voltage-compatible variant and adapter."),
            c(6, S, SG), probe(6, "SDA"), probe(7, "SCL"),
        ]),
        ("04   Separate witness input", [
            header(8, "Local witness adapter", "W_CLK:o W_DATA:o W_CS_N:o W_GND:s",
                   "Synthetic independent instrument. Isolated adapter and protocol TBD."),
            header(9, "MON observer", "W_CLK:i W_DATA:i W_CS_N:i W_GND:v",
                   "Dedicated isolated MON receiver side, no COM link."),
            probe(8, "W_CLK"), probe(9, "W_DATA"), probe(10, "W_CS_N"), probe(11, "W_GND"),
        ]),
    ),
    ("Every header defines a project adapter, never a bare IC pinout.",
     "All three I2C devices share pull-ups, supply and bus. Check total bus capacitance.",
     "W_GND stays separate on this sheet. End-to-end witness independence remains open.")
)

def branch(n, name, part, address):
    rail, data, clock = (name + suffix for suffix in ("_3V3", "_SDA", "_SCL"))
    return [
        header(n+4, f"{part} module  {address}", f"{rail}:v {data}:b {clock}:b AUX_GND:p",
               "One external 3.3 V module only. Check existing module pull-ups."),
        c(n, rail, "AUX_GND"), r(2*n-1, "2.2k", rail, data), r(2*n, "2.2k", rail, clock),
        probe(3*n-2, rail), probe(3*n-1, data), probe(3*n, clock),
    ]


BRANCH = Board(
    "Branch", "Alternative auxiliary sensor breakout",
    "Substitute for Sense J5 / J6 / J7 only   |   one assembly per lane   |   three controllers   |   common return",
    (
        ("01   Controller and rails", [
            header(1, "Three COM controllers", "BAR_SDA:b BAR_SCL:b MAG_SDA:b MAG_SCL:b "
                   "AIR_SDA:b AIR_SCL:b AUX_GND:p", "Separate open-drain interfaces. No multiplexer."),
            header(2, "Limited 3.3 V rails", "BAR_3V3:s MAG_3V3:s AIR_3V3:s AUX_GND:s",
                   "External current limitation, power sequencing and fault containment TBD."),
            probe(10, "AUX_GND"),
        ]),
        ("02   Barometric altitude", branch(1, "BAR", "BMP280", "0x76")),
        ("03   Magnetic heading", branch(2, "MAG", "LIS3MDL", "0x1E")),
        ("04   Differential pressure", branch(3, "AIR", "MS4525DO", "0x28")),
    ),
    ("Do not wire this alternative in parallel with the shared I2C on Sense. Retain only SPI, GNSS and witness there.",
     "Controllers, compatible level adapters and supply current limits are external assumptions. No isolation rating.",
     "AUX_GND, software, time, controller silicon and the upstream energy source may remain common causes.")
)

BOARDS = LINK, LANE, SENSE, BRANCH
