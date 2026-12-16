# SPDX-License-Identifier: GPL-3.0-or-later
"""RC and DC screens for the bench interface. Passive models only.

Analytical rows are reproducible with the standard library. With --spice,
generate simultaneous *physical* pull-up, pull-down, current source and
capacitor circuits and compare ngspice measurements to the equations.
"""
import argparse
import csv
import io
import itertools
import math
import re
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
EVIDENCE = HERE / "corners.csv"


def require(value, why):
    if not value:
        raise ValueError(why)


def bom_values():
    with (HERE.parent / "kicad/bom.csv").open(encoding="utf8", newline="") as f:
        return {(x["board"], x["ref"]): x["value"] for x in csv.DictReader(f)}


def resistor(values, sheet, *refs):
    s, = {values[sheet, ref] for ref in refs}
    return 1000 * float(s.split()[0].removesuffix("k"))


def scenarios():
    values = bom_values()
    pull = resistor(values, "Link", "R3", "R5")
    down = resistor(values, "Lane", "R7", "R8")
    bus = resistor(values, "Sense", "R9", "R10")
    require(bus == resistor(values, "Branch", *(f"R{i}" for i in range(1, 7))),
            "model Branch pull-ups separately if their values change")
    grant = resistor(values, "Lane", "R106", "R206")
    controls = resistor(values, "Lane", "R9", "R10", "R11", "R12")
    require(controls == grant, "separate pull-down discharge models needed")
    circuits = ["OpenTriplexFCS passive bench models", ".options reltol=1e-6 abstol=1e-13"]
    measurements, rows = [], []
    # Each assertion is a screening inequality, not an airworthiness limit.
    def add(test, version, supply, up, dn, leak_ua, cap_pf, expected, limit, lower, unit):
        i = len(rows)
        n = f"n{i}"
        v = f"s{i}"
        key = f"result{i}"
        circuits.append(f"V{i} {v} 0 {supply:.9f}")
        if up:
            circuits.append(f"Ru{i} {v} {n} {up:.9f}")
        if dn:
            circuits.append(f"Rd{i} {n} 0 {dn:.9f}")
        if leak_ua:
            circuits.append(f"I{i} {n} 0 {leak_ua:.9f}u")
        if cap_pf:
            init = 0 if test == "i2c_rise" else supply
            circuits.append(f"C{i} {n} 0 {cap_pf:.9f}p IC={init:.9f}")
            if test == "i2c_rise":
                measurements.append(f".meas tran {key} TRIG v({n}) VAL={0.3*supply:.9f} RISE=1 "
                                    f"TARG v({n}) VAL={0.7*supply:.9f} RISE=1")
            else:
                measurements.append(f".meas tran {key} WHEN v({n})=0.8 FALL=1")
        else:
            measurements.append(f".meas tran {key} FIND v({n}) AT=5u")
        passed = expected >= limit if lower else expected <= limit
        rows.append((key, test, version, supply, up, dn, leak_ua, cap_pf, expected,
                     ">=" if lower else "<=", limit, unit, "IN" if passed else "OUT"))

    for version, r_up, r_down in (("previous", 10000, 47000), ("trial", 4700, 18000),
                                 ("drawing", pull, down)):
        # Negative leakage supplies current into the pin. A disconnected
        # harness removes the pull-up, the open drains and the remote ground path.
        for s, beta, leak in itertools.product((3., 3.3, 3.6), (0.99, 1.01), (0., 12., 24., 50.)):
            d = r_down * beta
            add("unplug", version, s, 0., d, -leak, 0., d * leak * 1e-6, .8, False, "V")
            for alpha in (.99, 1.01):
                u = r_up * alpha
                high = (s / u - leak * 1e-6) / (1/u + 1/d)
                add("released", version, s, u, d, leak, 0., high, 2., True, "V")
                # Only the LMR power-good on-resistance corner, not TPS3431 VOL.
                effective = 1 / (1/d + 1/165.)
                low = (s/u + leak * 1e-6) / (1/u + 1/effective)
                add("pg_sink", version, s, u, effective, -leak, 0., low, .8, False, "V")
    for s, beta, picofarads in itertools.product((3., 3.3, 3.6), (.99, 1.01), (50., 100., 150., 200., 400.)):
        rp = bus * beta
        ns = 1e-3 * rp * picofarads * math.log(.7/.3)
        add("i2c_rise", "drawing", s, rp, 0., 0., picofarads, ns, 300., False, "ns")
        for (version, pull_down), leak in itertools.product((("trial", 10000), ("drawing", grant)),
                                                            (0., 12., 24., 50.)):
            d = beta * pull_down
            asymptote = d * leak * 1e-6
            ns = 1e-3 * d * picofarads * math.log((s-asymptote)/(.8-asymptote))
            add("permit_fall", version, s, 0., d, -leak, picofarads, ns, 5000., False, "ns")
    circuits.extend([".tran 1n 10u 0 1n uic", *measurements, ".end", ""])
    return rows, "\n".join(circuits)


def compare(dest, rows, circuit):
    require(not dest.resolve().is_relative_to(HERE.parents[1]), "write outside checkout")
    dest.mkdir(parents=True, exist_ok=False)
    (dest / "passive.cir").write_text(circuit, encoding="ascii")
    subprocess.run(["ngspice", "-n", "-b", "-o", "spice.log", "passive.cir"],
                   check=True, cwd=dest, timeout=120)
    log = (dest / "spice.log").read_text(encoding="utf8", errors="replace")
    samples = re.findall(r"(?mi)^\s*(result\d+)\s*=\s*([-+\deE.]+)", log)
    data = dict(samples)
    require(len(rows) == len(data) == len(samples), ("ngspice measurements", len(rows), len(samples)))
    peaks = {"V": 0., "ns": 0.}
    with (dest / "compare.csv").open("x", encoding="ascii", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["id", "unit", "computed", "spice", "difference", "screen"])
        for row in rows:
            key, expected, op, threshold, unit, screen = row[0], *row[8:]
            actual = float(data[key]) * (1e9 if unit == "ns" else 1.)
            delta = abs(expected - actual)
            tolerance = .08 if unit == "ns" else 1e-5
            require(math.isfinite(actual) and delta < tolerance, (row, actual, delta))
            meets = actual >= threshold if op == ">=" else actual <= threshold
            require(meets == (screen == "IN"), (row, actual))
            peaks[unit] = max(peaks[unit], delta)
            writer.writerow([key, unit, expected, actual, delta, screen])
    print("ngspice agreement", len(data), "max differences", peaks)

def report(rows):
    buf = io.StringIO(newline="")
    writer = csv.writer(buf, lineterminator="\n")
    writer.writerow(["id", "test", "network", "supply_V", "pull_ohm", "shunt_ohm", "sink_uA", "cap_pF",
                     "computed", "op", "threshold", "unit", "screen"])
    for row in rows:
        writer.writerow([f"{x:.6f}" if isinstance(x, float) else x for x in row])
    for name in ("unplug", "released", "pg_sink", "i2c_rise", "permit_fall"):
        for net in ("previous", "trial", "drawing"):
            group = [r for r in rows if r[1:3] == (name, net)]
            if not group:
                continue
            values = [r[8] for r in group]
            print(name, net, len(group), "outside", sum(r[-1] == "OUT" for r in group),
                  f"{min(values):.6f} to {max(values):.6f}", group[0][11])
    current = [r for r in rows if r[2] == "drawing" and (r[1] != "i2c_rise" or r[7] <= 150)]
    require(current and all(r[-1] == "IN" for r in current), "one or more selected passive screening rows outside")
    for kind, version in (("unplug", "trial"), ("permit_fall", "trial"), ("i2c_rise", "drawing")):
        require(any(r[1] == kind and r[2] == version and r[-1] == "OUT" for r in rows),
                ("lost adverse case", kind))
    return buf.getvalue().encode("ascii")


def converter():
    parts = bom_values()
    a = resistor(parts, "Link", "R1")
    b = resistor(parts, "Link", "R2")
    l = float(parts["Link", "L1"].removesuffix("uH")) * 1e-6
    output = [v * (1. + (a*top)/(b*bottom))
              for v, top, bottom in itertools.product((.985, 1.015), (.999, 1.001), (.999, 1.001))]
    ripple = [v * (1. - v/u) / (l*t*f)
              for v, u, t, f in itertools.product(output, (18., 24., 30.), (.8, 1.2), (340000., 460000.))]
    print("Ideal CCM only", len(ripple), "corners. Vout %.6f..%.6f V. Ripple %.6f..%.6f A p-p." %
          (min(output), max(output), min(ripple), max(ripple)))
    require(min(output) > 3. and max(output) < 3.6, "ideal divider")
    require(max(ripple) > .30, "review inductor ripple before component selection")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="replace the analytical CSV")
    parser.add_argument("--spice", type=Path, help="new external directory for an ngspice run")
    args = parser.parse_args()
    converter()
    cases, deck = scenarios()
    content = report(cases)
    if args.write:
        EVIDENCE.write_bytes(content)
    require(EVIDENCE.read_bytes() == content, "published RC table differs")
    if args.spice:
        compare(args.spice, cases, deck)
