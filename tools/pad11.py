"""Exercise the bounded local reference experiment. Preserve shared-reference failures."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import csv
import io
from itertools import product
import math
from pathlib import Path
import subprocess

MODES = ("baseline", "monitor", "locked")
EXAMPLES = ("still", "move", "datum", "datum-move", "coupled", "pad-only")
NEGATIVE = dict(range=5, pressure=5, floor=5, density=5, flow=5, stale=1, missing=2, alias=2,
                broken=2, crc=3, edge=10, rate=9)
TRACES = {mode+"_"+case for mode in MODES for case in EXAMPLES}


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def suite(full):
    for mode, case in product(MODES, EXAMPLES):
        yield mode, case
    for mode, case in product(MODES[1:], NEGATIVE):
        yield mode, case
    if full:
        for args in product(MODES, ("datum", "coupled", "pad-only"), (-1.2, -.25, -.03, .03, .25, 1.2),
                            (5, 10), (150, 451)):
            yield tuple(map(str, args))


def trial(exe, args, out):
    name = "_".join(args)
    p = subprocess.run([exe, *args], capture_output=True, timeout=30, text=True)
    require(p.stderr.startswith("PAD "), (args, p.stderr))
    fields = dict(kv.split("=") for kv in p.stderr.split()[1:])
    require(p.returncode == (3 if int(fields["status"]) else 0), (name, fields))
    n = int(fields["frames"])
    points = csv.DictReader(io.StringIO(p.stdout))
    z, errors = [], []
    for k, row in enumerate(points):
        require(int(row["frame"]) == k and
                int(row["locked"]) == int(args[0] == "locked"), (name, row))
        require(int(row["conflict"]) == int(0 <= int(fields["flag"]) <= k), (name, row))
        require(all(math.isfinite(float(v)) for key, v in row.items() if key != "action"), name)
        require(int(row["pairs"]) == (0 if args[0] == "baseline" else (k+5)//8), (name, row))
        z.append(float(row["down_m"]))
        errors.append(z[-1]-float(row["target_down_m"]))
    require(len(z) == n, name)
    for key, value in (("peak_m", max(map(abs, z))), ("max_error_m", max(map(abs, errors))),
                       ("final_error_m", errors[-1]),
                       ("tail400_m", max(map(abs, errors[-400:])) if n == 3000 else -1.)):
        require(abs(float(fields[key])-value) < 2e-8, (name, key, value))
    if out and len(args) == 2:
        (out/(name+".csv")).write_text(p.stdout, encoding="ascii", newline="\n")
    return dict(id=name, **fields)


def audit(records, full=True):
    for row, args in zip(records, suite(full), strict=True):
        name = "_".join(args)
        mode, case = args[:2]
        require((row["id"], row["mode"], row["case"]) == (name, mode, case), name)
        amp, duration, onset = map(float, args[2:] or (1., 10., 200))
        require((float(row["amplitude"]), float(row["duration"]), float(row["onset"])) ==
                (amp, duration, onset), name)
        cause = NEGATIVE.get(case, 0)
        mismatch = mode != "baseline" and case in ("datum", "datum-move", "pad-only") and abs(amp) > .06
        if mismatch and mode == "monitor":
            cause = 7
        n, flag = int(row["frames"]), int(row["flag"])
        require(int(row["cause"]) == cause and (flag >= 0) == mismatch, row)
        if mismatch:
            require(onset < flag < onset+duration*200 and flag % 8 == 3, row)
        require(int(row["status"]) == (11 if cause else 0), row)
        if cause:
            require(200 <= n < 3000 and float(row["tail400_m"]) == -1., row)
            if cause == 7:
                require(flag == n, row)
            continue
        require(n == 3000 and int(row["pairs"]) == (0 if mode == "baseline" else 375), row)
        if case in ("move", "datum-move"):
            if mode == "locked" or case == "move":
                require(float(row["tail400_m"]) < .04, row)
            continue
        # Intentionally preserve the two adverse cases of a wrong local
        # reference or the same drift on both reference families.
        follows = ((case in ("datum", "coupled") and mode != "locked") or
                   (case in ("coupled", "pad-only") and mode == "locked"))
        require(abs(float(row["final_error_m"])+(amp if follows else 0.)) < .06, row)
        if case == "datum" and mode == "locked":
            require(float(row["peak_m"]) < .001, row)
    print("PASS pad reference", len(records), "cases, terminal causes",
          dict(Counter(r["cause"] for r in records)))


def run(binary, out, jobs, full):
    if out:
        out.mkdir(exist_ok=False, parents=True)
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        records = list(pool.map(lambda args: trial(binary, args, out), suite(full)))
    audit(records, full)
    for args in ([], ["locked", "datum", "nan", "8", "100"], ["auto", "move"],
                 ["locked", "datum", "0", "10", "100"], ["monitor", "range", "1", "5", "300"],
                 ["monitor", "datum", "1", "2", "100"], ["monitor", "datum", "1", "5", "100.5"]):
        p = subprocess.run([binary, *args], capture_output=True, timeout=10)
        require(p.returncode == 2 and not p.stdout, args)
    if out:
        with (out/"summary.csv").open("x", newline="", encoding="ascii") as fp:
            writer = csv.DictWriter(fp, list(records[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(records)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--jobs", type=int, choices=range(1, 9), default=4)
    p.add_argument("--full", action="store_true")
    a = p.parse_args()
    run(a.binary.resolve(strict=True), a.out, a.jobs, a.full)
