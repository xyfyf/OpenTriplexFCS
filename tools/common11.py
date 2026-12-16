"""Repeat paired closed-loop CCF trials. Keep adverse results and raw series."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
import io
import itertools
import math
from pathlib import Path
import subprocess


def check(ok, detail):
    if not ok:
        raise ValueError(detail)


def trial(binary, out, mode, case, *params):
    name = "_".join(map(str, [mode, case, *params]))
    proc = subprocess.run([binary, mode, case, *map(str, params)],
                          capture_output=True, timeout=40, text=True)
    check(proc.stderr.startswith("CCF "), (name, proc.stderr))
    meta = dict(field.split("=") for field in proc.stderr.split()[1:])
    rows = list(csv.DictReader(io.StringIO(proc.stdout)))
    n, reason, first = (int(meta[k]) for k in ("frames", "reason", "first_alert"))
    check(n == len(rows) and 0 < n <= 3000, name)
    check(proc.returncode == (3 if reason else 0), (name, proc.returncode, meta))
    check(int(meta["status"]) == (10 if reason else 0), name)
    for i, row in enumerate(rows):
        check(int(row["frame"]) == i and abs(float(row["time_s"]) - (i+1)*.005) < 1e-8, name)
        check(int(row["authority"]) in {3, 5, 6, 7, 24}, name)
        check(all(math.isfinite(float(v)) for k, v in row.items() if k != "action"), name)
        if int(row["shared_down_mask"]):
            check(row["action"] == "SHARED_HEIGHT", (name, i))
    z = [float(row["down_m"]) for row in rows]
    check(abs(float(meta["peak_up"]) - max(0, -min(z))) < 1e-7 and
          abs(float(meta["peak_down"]) - max(0, max(z))) < 1e-7 and
          abs(float(meta["final_down"]) - z[-1]) < 1e-7, name)
    check(int(meta["shared"]) == sum(int(row["shared_down_mask"]) != 0 for row in rows), name)
    check(int(meta["backup"]) == sum(row["authority"] == "24" for row in rows), name)
    expected = {"replay": 1, "stale": 3, "frozen": 5, "alias": 2, "witness": 5,
                "no-anchor": 7, "coherent": 9, "blind": 9}
    if mode == "legacy":
        check(first == -1 and n == 3000 and 1.07 < -min(z) < 1.09, name)
    elif case in expected:
        check(first == n and expected[case] == reason and 200 <= n < 500, (name, meta))
        if case not in ("frozen", "coherent", "blind"):
            check(n == 200, name)
    else:
        check(n == 3000 and reason == 0, (name, meta))
        if case in ("step", "slow"):
            onset = params[2] if params else 200
            check(onset <= first and 0 < int(meta["shared"]) <= n-onset, (name, meta))
            if case == "step":
                check(first == onset and int(meta["shared"]) == n-onset, name)
            check(max(map(abs, z)) < (.015 if case == "step" else .09), (name, meta))
        if case == "backups":
            check(first == 200 and int(meta["backup"]) == 2800 and min(z) > -.01, name)
        if case == "range":
            check(first == 200 and min(z) > -.01 and not int(meta["shared"]), name)
        if case in ("nominal", "move", "datum", "small"):
            check(first == -1, name)
        if case == "move":
            check(min(z) < -.9 and .4 < z[-1] < .5, name)
        if case == "datum":
            check(min(z) < -.95 and z[-1] < -.9, "retain the coherent common-reference counterexample")
        if case == "small":
            check(-.06 < min(z) < -.02, "subthreshold trial")
    if out and not params:
        (out / (name + ".csv")).write_text(proc.stdout, encoding="ascii", newline="\n")
    return {"id": name, **meta}


def run(binary, out=None, full=False):
    binary = binary.resolve(strict=True)
    if out:
        out.mkdir(exist_ok=False, parents=True)
    records = [trial(binary, out, "legacy", "step")]
    for case in ("nominal move step slow backups range replay frozen stale alias witness "
                 "no-anchor coherent blind datum small").split():
        records.append(trial(binary, out, "guarded", case))
    if full:
        for case, pair, amp, onset in itertools.product(
                ("step", "slow"), (3, 5, 6), (-2., -.5, -.2, .2, .5, 2.), (50, 401, 1000)):
            records.append(trial(binary, out, "guarded", case, pair, amp, onset))
    for args in ([], ["other", "step"], ["guarded", "step", "7", ".4", "50"],
                 ["guarded", "slow", "3", "nan", "50"], ["guarded", "move", "3", "1", "200"]):
        bad = subprocess.run([binary, *args], capture_output=True, timeout=10)
        check(bad.returncode == 2 and not bad.stdout, args)
    if out:
        with (out / "summary.csv").open("w", encoding="ascii", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(records)
    print(f"Verified {len(records)} CCF trials including retained counterexamples and "
          f"{sum(int(r['reason']) > 0 for r in records)} intentional stops. SIL only.")
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--out", type=Path, help="New directory for traces and summary")
    parser.add_argument("--full", action="store_true", help="Add 108 pair, offset and onset permutations")
    a = parser.parse_args()
    run(a.binary, a.out, a.full)
