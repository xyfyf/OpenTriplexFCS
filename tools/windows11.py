"""Check the APEX host clock experiment against an integer, microsecond oracle."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
from itertools import product
import os
from pathlib import Path
import subprocess

FAMILY = {"vxworks653": 653, "integrity178": 178}
MODES = ["local", "separate", "shared"]
COLUMNS = ("fixture status cause point committed discarded diagnostics after_commit "
           "breach hm checked").split()
FAULTS = ("none absent point old_epoch old_frame source repeat negative lost_after "
          "edge_skew excess_skew margin_age dropout stale_image replay no_tap blank future").split()


def inputs():
    for values in product([0, 20, 21, 151, 1800], [0, 20, 2100], [1400, 3389, 3390, 3500],
                          [40, 110, 225]):
        yield (*values, 0)
    for code in range(1, len(FAULTS)):
        yield (0, 0, 1400, 40, code)


def predict(fixture, mode, delay, pause, end, cost, error):
    """Separate from the C harness. All times in this function are microseconds."""
    guarded = mode != 0
    if guarded and error == 15:
        return fixture, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0
    if guarded and (error == 10 or mode == 1 and delay > 20):
        return fixture, 19, 4, 0, 1, 0, 1, 0, 0, 1, 6
    if error in (12, 13, 14, 17):
        return fixture, 11, {12: 0, 13: 5, 14: 6, 17: 7}[error], 0, 1, 0, 1, 0, 0, 1, 6 if guarded else 0
    if guarded and error == 11:
        return fixture, 19, 6, 1, 1, 0, 1, 0, 0, 1, 7
    drift = delay+pause if mode == 1 else 0
    if guarded and drift > 20:
        return fixture, 19, 4, 2, 1, 1, 1, 0, 0, 1, 8
    if end >= 3500:
        return fixture, 13, 3, 2 if guarded else 0, 1, 1, 2, 0, 0, 1, 8 if guarded else 0
    codes = {1: 1, 2: 2, 3: 2, 4: 2, 5: 2, 6: 3, 7: 1, 16: 1}
    if guarded and error in codes:
        return fixture, 19, codes[error], 3, 1, 1, 2, 0, 0, 1, 8
    if guarded and end+drift >= 3390:
        return fixture, 19, 5, 3, 1, 1, 2, 0, 0, 1, 9
    # Independent test observer scores only committed frames. This represents
    # hypothetical ground truth, intentionally not available to the adapter.
    breach = sum(1 << i for i, value in enumerate((
        delay+100 > 250, delay+280 > 2000, delay+pause+1210 >= 3200, delay+pause+end+cost >= 3500
    )) if value)
    if guarded and error == 8:
        return fixture, 19, 1, 4, 2, 0, 2, 1, breach, 1, 9
    if guarded and end+drift+cost >= 3490:
        return fixture, 19, 7, 4, 2, 0, 2, 1, breach, 1, 10
    return fixture, 17, 0, 4 if guarded else 0, 2, 0, 2, 0, breach, 0, 10 if guarded else 0


def rows():
    for family, mode, args in product(FAMILY, range(3), inputs()):
        expected = predict(FAMILY[family], mode, *args)
        row = dict(family=family, mode=MODES[mode], delay_us=args[0], pause_us=args[1],
                   finish_us=args[2], tail_us=args[3], fault=FAULTS[args[4]])
        row.update(zip(COLUMNS, expected, strict=True))
        yield row, (mode, *args), expected


def audit(records):
    if list(records) != [{k: str(v) for k, v in row.items()} for row, _, _ in rows()]:
        raise ValueError("APEX clock experiment disagreement")
    results = {}
    for mode in MODES:
        counts = Counter()
        for r in records:
            if r["mode"] != mode or r["family"] != "vxworks653" or r["fault"] != "none":
                continue
            if r["committed"] == "1":
                counts["blocked"] += 1
            elif r["after_commit"] == "1":
                counts["flagged_after"] += 1
            elif r["breach"] != "0":
                counts["undetected"] += 1
            else:
                counts["on_time"] += 1
        print("Window audit per fixture", mode, dict(counts))
        results[mode] = counts
    if results["separate"]["undetected"] or not results["shared"]["undetected"]:
        raise ValueError("Common-timebase counterexample missing")
    return results


def run(build, out, jobs):
    def execute(item):
        row, args, expected = item
        exe = build/("window_"+row["family"]+(".exe" if os.name == "nt" else ""))
        raw = subprocess.check_output([exe, *map(str, args)], text=True, timeout=20)
        actual = tuple(map(int, raw.strip().split(",")))
        if actual != expected:
            raise ValueError((row, actual))
        return {k: str(v) for k, v in row.items()}

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        records = list(pool.map(execute, rows()))
    audit(records)
    if out:
        with out.open("x", encoding="ascii", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=records[0], lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)
    print(f"PASS {len(records)} two-frame synthetic clock cases on two host profiles")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, default=4, choices=range(1, 9))
    a = p.parse_args()
    run(a.build.resolve(strict=True), a.out, a.jobs)
