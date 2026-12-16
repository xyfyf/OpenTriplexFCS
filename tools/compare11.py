"""Compare independently extracted v0.11 studies. Timing is never a golden value."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import defaultdict
import csv
from decimal import Decimal
from pathlib import Path

import evidence11 as ev

# Only printed continuous measurements may differ. Check times, flags, phase decisions,
# diagnostic signatures, sample identities, exact certificates and case definitions exactly.
MEASURED = {
    "tilt.csv": set(("hover_need max_h_error max_v_error bank pitch alpha max_tilt cruise_min "
                     "max_kw kwh final_h final_v north coast_dh coast_h bus_peak bus_kwh zone_error "
                     "east max_cross yaw_error course hold_h withheld_mps").split()),
    "height.csv": set("peak_up peak_down final_down".split()),
    "pad.csv": set("peak_m max_error_m final_error_m tail400_m".split())
}


def compare(a, b, strict=False, out=None):
    changes = []
    diffs = defaultdict(list)
    ev.verify(a)
    if b.resolve() != a.resolve():
        ev.verify(b)
    for table in (*ev.FILES, "series.json"):
        if table == "elapsed.csv":
            for tag, folder in (("base", a), ("other", b)):
                rows = ev.read(folder/table)
                print(tag, "host observations", len(rows), "peak_ns", max(int(r["peak_ns"]) for r in rows))
            continue
        if ev.digest(a/table) == ev.digest(b/table):
            print(table, "byte-identical")
            continue
        if table == "paired.csv" and not strict:
            streams = []
            for x, y in zip(ev.read(a/table), ev.read(b/table), strict=True):
                ev.require(list(x) == list(y) and all(x[k] == y[k] for k in x if not k.endswith("_sha256")),
                           ("paired cases", x["case"]))
                if x["direct_prefix_sha256"] != y["direct_prefix_sha256"]:
                    streams.append(x["case"])
            print("Within each build all three streams match. Different hashes across builds:", streams)
            continue
        if strict or table not in MEASURED:
            raise ValueError((table, "non-identical file, inspect before accepting"))
        for left, right in zip(ev.read(a/table), ev.read(b/table), strict=True):
            ev.require(list(left) == list(right), table+" columns")
            for column, before in left.items():
                after = right[column]
                if before != after:
                    ev.require(column in MEASURED[table], (table, left["id"], column, before, after))
                    delta = abs(Decimal(after)-Decimal(before))
                    diffs[table, column].append((delta, left["id"]))
                    changes.append((table, left["id"], column, before, after, str(delta)))
        ev.require(any(k[0] == table for k in diffs), (table, "unexplained encoding difference"))
    for (table, name), deviations in sorted(diffs.items()):
        delta, case = max(deviations)
        print(table, name, "cells", len(deviations), "max_abs", delta, "case", case)
    print("Summary categories agree. Changed continuous cells:", sum(map(len, diffs.values())))
    if diffs:
        print("Review printed deltas. No physical tolerance, processor equivalence or approval is inferred.")
    if out:
        with out.open("x", encoding="ascii", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(("table", "id", "column", "base", "other", "abs_difference"))
            writer.writerows(changes)
    return diffs


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("other", type=Path, help="Second extracted snapshot")
    p.add_argument("--base", type=Path, default=ev.SNAPSHOT)
    p.add_argument("--strict", action="store_true", help="Require equal bytes except elapsed time and its hash")
    p.add_argument("--out", type=Path, help="New CSV for printed continuous differences only")
    opts = p.parse_args()
    compare(opts.base, opts.other, opts.strict, opts.out)
