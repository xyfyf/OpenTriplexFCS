# SPDX-License-Identifier: GPL-3.0-or-later
"""Audit published pin tables without importing the schematic generator.

--native DIR copies the project into a fresh directory and checks every
electrical type, pin, local label and component value from KiCad 9 XML.
The CSV comparison catches export/placement drift. The assertions below
check selected circuit intent independently of the generator.
"""
import argparse
import csv
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections import Counter, defaultdict
from pathlib import Path
from layout_review import board_check, check_drc, check_severities, parse

ROOT = Path(__file__).resolve().parents[1] / "kicad"
NAMES = ("Link", "Lane", "Sense", "Branch")


def need(ok, detail):
    if not ok:
        raise ValueError(detail)


def records(name):
    with (ROOT / name).open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def tables():
    parts, pins = {}, {}
    for p in records("bom.csv"):
        key = (p["board"], p["ref"])
        need(key not in parts and p["board"] in NAMES, key)
        parts[key] = p["value"]
        for i in range(1, int(p["pins"]) + 1):
            pins[key + (i,)] = None
    for p in records("pins.csv"):
        key = p["board"], p["ref"], int(p["pin"])
        need(key in pins and pins[key] is None, key)
        pins[key] = p["net"], p["signal"], p["type"]
    need(all(pins.values()), "missing pin")
    return parts, pins


def rule_check(parts, pins):
    nets = defaultdict(list)
    for (sheet, ref, number), (net, signal, kind) in pins.items():
        need(net and signal and kind and (sheet, ref) in parts, (sheet, ref, number))
        nets[sheet, net].append((ref, number, kind))
    for (sheet, net), nodes in nets.items():
        need(len(nodes) > 1, ("orphan", sheet, net))
        drivers = sum(kind in ("output", "power_out", "tri_state") for _, _, kind in nodes)
        drains = sum(kind == "open_collector" for _, _, kind in nodes)
        need(drivers <= 1 and not (drivers and drains), ("drivers", sheet, net, nodes))

    def check(sheet, ref, spec, expected=None):
        key = sheet, ref
        if expected is not None:
            need(parts[key] == expected, (key, parts[key], expected))
        actual = [pins[k][0] for k in sorted(pins) if k[:2] == key]
        need(actual == spec.split(), (key, actual, spec))

    def contact(sheet, net, expect):
        found = {ref + "." + str(i) for ref, i, _ in nets[sheet, net]}
        need(found == set(expect.split()), (sheet, net, found, expect))

    check("Link", "J1", "LAB24 IO_GND")
    check("Link", "D1", "VIN_P FUSED")
    check("Link", "U1", "IO_GND VIN_P VIN_P PWR_OK FB VCC_INT BOOT SW IO_GND", "LMR36510ADDAR")
    check("Link", "U2", "IO_3V3 CWD IO_3V3 IO_GND IO_3V3 WDI WD_OK WD_OK IO_GND", "TPS3431SDRBR")
    check("Link", "U6", "GATE TX_COM IO_GND TX_IDLE IO_3V3", "SN74LVC1G126DBV")
    check("Link", "U7", "HOST_3V3 RX_HOST TX_HOST HOST_GND IO_GND RX_COM TX_IDLE IO_3V3", "ISO7721D")
    check("Link", "L1", "SW IO_3V3", "22uH")
    check("Link", "C4", "BOOT SW", "100nF 16V")
    for code, expected, rating in [
        ("R1", "IO_3V3 FB", "100k 0.1%"), ("R2", "FB IO_GND", "43.2k 0.1%"),
        ("R3", "IO_3V3 PWR_OK", "3.9k"), ("R4", "IO_3V3 CWD", "10k"),
        ("R5", "IO_3V3 WD_OK", "3.9k"), ("R7", "QUAL IO_GND", "10k"),
        ("R8", "TX_REQ IO_GND", "10k"), ("R9", "IO_3V3 TX_IDLE", "4.7k")]:
        check("Link", code, expected, rating)
    contact("Link", "HOST_GND", "C13.2 J4.4 TP6.1 U7.4")
    contact("Link", "HOST_3V3", "C13.1 J4.1 R11.1 U7.1")
    contact("Link", "TX_HOST", "R11.2 J4.2 U7.3")
    contact("Link", "RX_HOST", "J4.3 U7.2")
    order = "TX_COM RX_COM WDI TX_REQ PWR_OK WD_OK QUAL GATE "
    check("Link", "J2", order + "IO_GND")
    check("Lane", "J3", order + "REF_GND")
    for i in range(1, 10):
        source = pins["Link", "J2", i][2]
        peer = pins["Lane", "J3", i][2]
        need((source, peer) in {("input", "output"), ("output", "input"),
                                ("input", "open_collector"), ("passive", "passive")}, ("harness", i))
    check("Lane", "J6", "TICK RESET_N ARM HEALTH MON_ALLOW DONE_TGL FRAME_OK FAULT REF_GND WINDOW_OK")
    contact("Lane", "WINDOW_OK", "J6.10 J7.4 R10.1 U3.2")
    check("Lane", "J7", "TICK RESET_N ARM WINDOW_OK REF_GND FRAME_OK WIN_FAULT")
    contact("Lane", "WIN_FAULT", "J5.10 J7.7 R16.2")
    contact("Lane", "FRAME_OK", "J6.7 J7.6 R9.1 U3.1")
    for n, name in [(5, "MON_ALLOW"), (6, "QUAL"), (7, "PWR_OK"), (8, "WD_OK"), (9, "FRAME_OK"),
                    (10, "WINDOW_OK"), (11, "RESET_N"), (12, "ARM"), (13, "DONE_TGL"), (14, "TICK")]:
        value = "13k" if n in (7, 8) else "5.6k" if 9 <= n <= 12 else "10k"
        check("Lane", f"R{n}", name + " REF_GND", value)
    check("Lane", "R15", "LOGIC_3V3 FAULT", "10k")
    check("Lane", "R16", "LOGIC_3V3 WIN_FAULT", "10k")
    for sheet, ref, a, b, out in [
        ("Link", "U3", "PWR_OK", "WD_OK", "IO_OK"), ("Link", "U4", "TX_REQ", "QUAL", "REQUEST_OK"),
        ("Link", "U5", "REQUEST_OK", "IO_OK", "GATE"),
        ("Lane", "U1", "PWR_OK", "WD_OK", "HEALTH"), ("Lane", "U2", "HEALTH", "MON_ALLOW", "READY"),
        ("Lane", "U3", "FRAME_OK", "WINDOW_OK", "SLOT_OK"), ("Lane", "U4", "SLOT_OK", "READY", "QUAL"),
        ("Lane", "U10", "A_REQ", "QUAL", "A_PERMIT"), ("Lane", "U20", "B_REQ", "QUAL", "B_PERMIT")]:
        v, g = ("IO_3V3", "IO_GND") if sheet == "Link" else ("LOGIC_3V3", "REF_GND")
        check(sheet, ref, f"{a} {b} {g} {out} {v}", "SN74LVC1G08DBV")
        for k, kind in enumerate(["input", "input", "power_in", "output", "power_in"], 1):
            need(pins[sheet, ref, k][2] == kind, (sheet, ref, k, kind))
    for tag, n, mon_pin in [("A", 10, 5), ("B", 20, 6)]:
        contact("Lane", tag + "_PERMIT", f"J{n}.8 J{n+1}.6 R{n*10+6}.1 U{n}.4 TP{n}.1")
        contact("Lane", tag + "_READ", f"J{n}.7 J{n+1}.7 J5.{mon_pin} R{n*10+8}.1 TP{n+1}.1")
        check("Lane", f"R{n*10+5}", tag + "_REQ REF_GND", "10k")
        check("Lane", f"R{n*10+6}", tag + "_PERMIT REF_GND", "5.6k")
    for i, wire in enumerate(("SDA", "SCL"), 1):
        check("Sense", f"R{i+8}", "SENS_3V3 " + wire, "2.2k")
        contact("Sense", wire, f"J2.{i+4} J5.{i+1} J6.{i+1} J7.{i+1} R{i+8}.2 TP{i+5}.1")
    check("Sense", "J3", "SENS_3V3 IMU_SCK IMU_SDI MISO IMU_CS_N SENS_GND")
    check("Sense", "J4", "GNSS_TX SENS_GND")
    check("Sense", "R7", "GNSS_TX GNSS_RX", "33R")
    for i, line in enumerate(["W_CLK", "W_DATA", "W_CS_N", "W_GND"], 1):
        contact("Sense", line, f"J8.{i} J9.{i} TP{i+7}.1")
    check("Branch", "J1", "BAR_SDA BAR_SCL MAG_SDA MAG_SCL AIR_SDA AIR_SCL AUX_GND")
    check("Branch", "J2", "BAR_3V3 MAG_3V3 AIR_3V3 AUX_GND")
    for i, (prefix, address) in enumerate([("BAR", "0x76"), ("MAG", "0x1E"), ("AIR", "0x28")], 1):
        ref = f"J{4+i}"
        need(parts["Branch", ref].endswith(address) and parts["Sense", ref].endswith(address), ref)
        v = prefix + "_3V3"
        check("Branch", ref, f"{v} {prefix}_SDA {prefix}_SCL AUX_GND")
        check("Branch", f"C{i}", v + " AUX_GND", "100nF 16V")
        contact("Branch", v, f"J2.{i} {ref}.1 C{i}.1 R{2*i-1}.1 R{2*i}.1 TP{3*i-2}.1")
        for j, suffix in enumerate(["SDA", "SCL"]):
            net = prefix + "_" + suffix
            k = 2*i-1+j
            check("Branch", f"R{k}", v + " " + net, "2.2k")
            contact("Branch", net, f"J1.{k} {ref}.{2+j} R{k}.2 TP{3*i-1+j}.1")
            for plug, pin in (("J1", k), (ref, 2+j)):
                need(pins["Branch", plug, pin][2] == "bidirectional", (plug, pin))
    contact("Branch", "AUX_GND", "J1.7 J2.4 J5.4 J6.4 J7.4 C1.2 C2.2 C3.2 TP10.1")
    return Counter(s for s, _ in nets)

def native_compare(directory, parts, pins, live=False):
    drc = json.loads((directory / "Sense-drc.json").read_text(encoding="utf-8"))
    check_drc(drc, live)
    print("Sense DRC and schematic parity clean", drc["kicad_version"])
    read_parts, read_pins = {}, {}
    for board in NAMES:
        report = json.loads((directory / f"{board}.json").read_text(encoding="utf-8"))
        check_severities(report, live)
        need(report["sheets"] and report["source"] == board + ".kicad_sch", board)
        for sheet in report["sheets"]:
            need(sheet.get("violations") == [], (board, sheet.get("violations")))
        xml = ET.parse(directory / f"{board}.xml")
        for component in xml.findall("components/comp"):
            key = board, component.attrib["ref"]
            need(key not in read_parts, key)
            read_parts[key] = component.findtext("value")
        for net in xml.findall("nets/net"):
            for node in net.findall("node"):
                k = node.attrib
                key = board, k["ref"], int(k["pin"])
                need(key not in read_pins, key)
                read_pins[key] = net.attrib["name"].removeprefix("/"), k["pinfunction"], k["pintype"]
        print(board, "ERC clean", report["kicad_version"], "contacts", sum(k[0] == board for k in read_pins))
    for expected, found in [(parts, read_parts), (pins, read_pins)]:
        if found != expected:
            raise ValueError(("export mismatch", sorted(found.items() ^ expected.items())[:10]))
    return rule_check(read_parts, read_pins)


def native(dest):
    need(not dest.exists(), "Use a new directory for each export")
    need(not dest.resolve().is_relative_to(ROOT.parents[1]), "Export outside checkout")
    shutil.copytree(ROOT, dest)
    for board in NAMES:
        def run(*options):
            subprocess.run(["kicad-cli", "sch", *options, board + ".kicad_sch"],
                           check=True, cwd=dest, timeout=120)
        run("erc", "--exit-code-violations", "--severity-all", "--format", "json", "-o", board + ".json")
        run("export", "netlist", "--format", "kicadxml", "-o", board + ".xml")
        run("export", "pdf", "-o", board + ".pdf")
    subprocess.run(["kicad-cli", "pcb", "drc", "--format", "json", "--all-track-errors",
                    "--schematic-parity", "--severity-all", "--exit-code-violations",
                    "-o", "Sense-drc.json", "Sense.kicad_pcb"], check=True, cwd=dest, timeout=120)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    which = parser.add_mutually_exclusive_group()
    which.add_argument("--native", type=Path, help="fresh directory for KiCad export")
    which.add_argument("--read", type=Path, help="check an existing export (no regeneration)")
    args = parser.parse_args()
    subprocess.run([sys.executable, "-B", str(Path(__file__).with_name("generate.py"))], check=True)
    parts, pins = tables()
    counts = rule_check(parts, pins)
    board = parse((ROOT / "Sense.kicad_pcb").read_text(encoding="utf-8"))
    print("Sense footprints / pads / segments / zones", board_check(board, parts, pins))
    if args.native:
        native(args.native)
    if args.native or args.read:
        # Only native() has just run KiCad in a fresh directory with both
        # --severity-all and --exit-code-violations. Never infer that for --read.
        need(native_compare(args.native or args.read, parts, pins, live=args.native is not None)
             == counts, "net counts")
    print("Reviewed", len(parts), "parts", len(pins), "pins", sum(counts.values()), "nets", dict(counts))


if __name__ == "__main__":
    main()
