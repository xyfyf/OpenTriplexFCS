"""Capture test outcomes and optional wall time, using the two CMake fixtures."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
import os
from pathlib import Path
import subprocess

from ports11 import FAMILIES
import contracts11


def require(pred, message):
    if not pred:
        raise ValueError(message)


def call(exe, *args):
    return subprocess.check_output([str(exe), *args], text=True, timeout=60).splitlines()


def table(path, rows):
    with path.open("x", encoding="ascii", newline="") as fp:
        writer = csv.DictWriter(fp, list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def capture(build, out, repeat):
    if out:
        out.mkdir(exist_ok=False, parents=True)
    records, times, golden, layouts = [], [], {}, []
    for family, (_, key, count) in FAMILIES.items():
        exe = build/("host_"+family+(".exe" if os.name == "nt" else ""))
        layout = build/("layout_"+family+(".exe" if os.name == "nt" else ""))
        actual = dict(item.split("=") for item in call(layout)[0].split())
        cfg = dict(target=family, board="test", review_id="test")
        checked = contracts11.validate(contracts11.synthetic(family), cfg)
        for field in ("priority", "tick_ns", "stack_units", "stack_unit_bytes", "hm_code"):
            require(int(actual[field]) == checked[field], (family, field))
        require(int(actual["family_id"]) == key, family)
        for image in ("hover", "tilt"):
            require(checked["state_bytes"] >= int(actual[image+"_storage"]) >=
                    2*int(actual[image+"_image"]), (family, image))
        layouts.append(dict(family=family, **actual))
        names = call(exe, "--cases")
        require(len(set(names)) == len(names) == count, family)
        for name in names:
            lines = call(exe, name)
            require(len(lines) == 1 and lines[0].startswith(f"PASS {name} fixture={key} "), name)
            fields = dict(word.split("=") for word in lines[0].split()[2:])
            records.append(dict(family=family, case=name, **fields))
            if name not in ("inexact", "last_prepare"):
                # INT64_MAX ticks is a valid, late timestamp at 1 ns, but
                # overflows the nanosecond representation at 1000 ns.
                common = {k: v for k, v in fields.items() if k != "fixture"}
                if name == "overflow_ticks":
                    expected = ("10", "0") if key == 653 else ("8", "1")
                    require((common.pop("status"), common.pop("cause")) == expected, name)
                require(golden.setdefault(name, common) == common, ("profile disagreement", name))
            if not name.startswith("tilt") or int(fields["committed"]) != 27600:
                continue
            for trial in range(repeat):
                timed = call(exe, name, "--timing")
                require(len(timed) == 2 and timed[1] == lines[0], (family, name, "changed diagnostics"))
                row = dict(word.split("=") for word in timed[0].split()[1:])
                require(timed[0].startswith("HOST_TIME ") and row["case"] == name
                        and row["fixture"] == str(key) and int(row["frames"]) == 27600, name)
                require(0 <= int(row["median_ns"]) <= int(row["p99_ns"]) <= int(row["peak_ns"])
                        and 0 <= int(row["peak_frame"]) < 27600 and 0 <= int(row["at_least_3500us"]) <= 27600,
                        (family, name, row))
                times.append(dict(family=family, repeat=trial+1, **row))
    require(len(golden) == 91, "incomplete cross-fixture comparison")
    for family in FAMILIES:
        rows = {r["case"]: r for r in records if r["family"] == family}
        require(rows["tilt_checked"]["signature"] == rows["tilt_supply"]["signature"], family)
        require(sum(int(r["committed"]) for r in rows.values()) == 333279, family)
    if out:
        table(out/"layout.csv", layouts)
        table(out/"partitions.csv", records)
        if times:
            table(out/"elapsed.csv", times)
    print("PASS host fixtures", len(records), "scenarios and", len(golden), "comparable receipts")
    if times:
        print("Wall-time observations, instrumented host only. No RTOS, WCET or target evidence.")
        print(len(times), "runs", sum(int(r["frames"]) for r in times), "frames",
              max(int(r["peak_ns"]) for r in times), "ns maximum observed",
              sum(int(r["at_least_3500us"]) for r in times), "frames >=3500 us")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--repeat", type=int, default=0, choices=range(11))
    args = parser.parse_args()
    capture(args.build.resolve(strict=True), args.out, args.repeat)
