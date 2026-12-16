"""Inject observed peak durations as synthetic delays into a separate hover test.

Each two-frame experiment represents a hypothesized delay placement. A measured
callback duration does not tell us which operation was delayed or why.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import os
from pathlib import Path
import subprocess

from evidence11 import SNAPSHOT, read, require, verify_host
from windows11 import COLUMNS, FAMILY

BASE = SNAPSHOT.parent / "portability"
MODES = ("local", "both", "local_pause", "shared_pause")
POINTS = ("start", "read", "compute", "before", "after")
OFFSETS = (100000, 180000, 1210000, 1400000, 1440000)
# Around clock skew, checked/unchecked cutoffs, age and commit thresholds.
EDGES = (20000, 140000, 150000, 1700000, 1720000, 1980000, 1990000, 2050000,
         2060000, 2100000)


def durations():
    receipts = read(SNAPSHOT/"partitions.csv")
    for tag, path, peak, count in (("E", SNAPSHOT/"elapsed.csv", 546600, 0),
                                   ("F", BASE/"repeat.csv", 48241300, 722)):
        samples = read(path)
        verify_host(receipts, samples)
        require(len(samples) == 60 and max(int(s["peak_ns"]) for s in samples) == peak
                and sum(int(s["at_least_3500us"]) for s in samples) == count, tag)
        for row in samples:
            key = "-".join((row["family"], row["case"], row["repeat"]))
            yield tag, key, int(row["peak_ns"])
    values = {b+delta for b in EDGES for delta in (-1000, -999, -1, 0, 1, 999, 1000)}
    for ns in sorted({0, 1, 1000000000, *values}):
        yield "edge", str(ns), ns


def predict(family, mode, at, ns):
    """Integer oracle, independent of the C callback order and clock source."""
    tick = 1 if family == "vxworks653" else 1000
    guarded = mode != 0
    true = [t + (ns if i >= at else 0) for i, t in enumerate(OFFSETS)]
    local = [t//tick*tick for t in (true if mode < 2 else OFFSETS)]
    watched = OFFSETS if mode == 3 else true
    breach = sum(1 << bit for bit, bad in enumerate((
        true[0] > 250000, true[1]+100000 > 2000000, true[2] >= 3200000, true[4] >= 3500000)) if bad)

    def result(status, cause, step, checks):
        # Step 2 has a speculative application image. Step 3 has also sent
        # a PREPARED message. Only step 4 includes the second commit.
        post = step == 4
        return (FAMILY[family], status, cause, (checks-1) % 5 if guarded else 0, 1+int(post),
                int(step in (2, 3)), 1+int(step >= 3), int(post and status != 17),
                breach if post else 0, int(status != 17), 5+checks if guarded else 0)

    early = ((local[0] > 250000, 10, 0), (local[1]+100000 > 2000000, 11, 0),
             (local[2] >= 3200000, 13, 2), (local[3] >= 3500000, 13, 3))
    bounds = ((watched[0] > 240000, 5), (watched[1]+100000 > 1980000, 6),
              (watched[2] >= 3190000, 5), (watched[3] >= 3390000, 5))
    for i, (blocked, number, detail) in enumerate(early):
        if blocked:
            return result(number, detail, i, i)
        if not guarded:
            continue
        if abs(watched[i]-local[i]) > 20000:
            return result(19, 4, i, i+1)
        if bounds[i][0]:
            return result(19, bounds[i][1], i, i+1)
    if guarded and watched[4] >= 3490000:
        return result(19, 7, 4, 5)
    return result(17, 0, 4, 5)


def rows():
    for tag, key, ns in durations():
        for family in FAMILY:
            for code, mode in enumerate(MODES):
                for index, when in enumerate(POINTS):
                    expected = predict(family, code, index, ns)
                    row = dict(origin=tag, sample=key, delay_ns=ns, family=family, mode=mode, point_name=when)
                    row.update(zip(COLUMNS, expected, strict=True))
                    yield {k: str(v) for k, v in row.items()}, (code, index, ns)


def verdict(row):
    if row["committed"] == "1":
        return "blocked"
    if row["after_commit"] == "1":
        return "reported_after"
    return "undetected" if row["breach"] != "0" else "on_time"


def audit(records):
    expected = [r for r, _ in rows()]
    require(len(records) == len(expected), "delay grid size")
    for observed, item in zip(records, expected, strict=True):
        require(item == observed, ("delay result", observed, item))
    for origin in ("E", "F", "edge"):
        for mode in MODES:
            counts = Counter(verdict(r) for r in records if r["origin"] == origin and r["mode"] == mode)
            if mode in ("both", "local_pause"):
                require(not counts["undetected"], (mode, counts))
            if origin == "F":
                print(origin, mode, dict(counts))
    for at, ns, bit in (("start", "150001", "1"), ("read", "1720001", "2")):
        unexpected = [r for r in records if r["origin"] == "edge" and r["delay_ns"] == ns
                      and r["mode"] == "local" and r["point_name"] == at and verdict(r) == "undetected"]
        require(len(unexpected) == 1 and unexpected[0]["fixture"] == "178"
                and unexpected[0]["breach"] == bit, "lost tick counterexample")
    print("PASS dual-fixture delay grid", len(records), "cases. Synthetic delay locations only.")


def run(build, out, jobs):
    def execute(item):
        row, args = item
        exe = build/("window_"+row["family"]+(".exe" if os.name == "nt" else ""))
        raw = subprocess.check_output([exe, "--delay", *map(str, args)], text=True, timeout=30)
        actual = dict(zip(COLUMNS, raw.strip().split(","), strict=True))
        require(all(value == row[k] for k, value in actual.items()), (row, actual))
        return {**row, **actual}

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        records = list(pool.map(execute, rows()))
    audit(records)
    if out:
        with out.open("x", encoding="ascii", newline="") as f:
            writer = csv.DictWriter(f, list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, default=4, choices=range(1, 9))
    a = p.parse_args()
    run(a.build.resolve(strict=True), a.out, a.jobs)
