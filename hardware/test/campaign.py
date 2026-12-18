# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare every committed bench state against two checked APEX host images."""
import argparse
import csv
import hashlib
import io
import math
import os
import struct
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

FAMILY = {"vxworks653": "653", "integrity178": "178"}
STATE = struct.Struct(">8I45d")
FRAMES = 27600
# Fixed expected disposition. No case is reclassified from an observed exit.
STOPS = {
    **{k: (200, "NO_PAIR", "DELIVERY") for k in
       ["replay-both", "old-epoch", "gap", "node-clock", "late-link", "blackout"]},
    "freeze-all": (201, "NO_PAIR", "DELIVERY"), "slip-twice": (201, "NO_PAIR", "DELIVERY"),
    "split": (200, "SPLIT", "DELIVERY"), "coherent": (200, "CHECKBACK", "DELIVERY"),
    "i2c-common": (7696, "FLIGHT", "SENSORS"), "height": (7600, "FLIGHT", "VERTICAL"),
    "loss0": (1003, "FLIGHT", "NO_EXIT"),
    "branch-baro": (7697, "FLIGHT", "SENSORS"),
    "branch-mag": (7696, "FLIGHT", "SENSORS"),
}
# APEX status, cause, committed, discarded, prepared, sent, clock checks, after, HM calls
INJECT = {
    "none": (17, 0, 12, 0, 12, 12, 60, 0, 0),
    "pre": (19, 4, 3, 1, 4, 4, 19, 0, 1),
    "post": (19, 7, 4, 0, 4, 4, 20, 1, 1),
    "flip": (15, 0, 3, 1, 4, 4, 19, 0, 1),
    "payload": (12, 1, 3, 1, 3, 3, 17, 0, 1),
    "epoch": (11, 5, 3, 0, 3, 3, 16, 0, 1),
    "output": (14, 0, 3, 1, 4, 3, 18, 0, 1),
    "no-tap": (19, 1, 3, 1, 4, 3, 17, 0, 1),
    "budget": (13, 2, 3, 1, 4, 3, 17, 0, 1),
    # PERIODIC_WAIT follows the fourth successful commit. It cannot undo it.
    "wait": (16, 0, 4, 0, 4, 4, 20, 1, 1),
}


def require(ok, info):
    if not ok:
        raise ValueError(info)


def execute(root, name, *args, code=0):
    exe = root / (name + (".exe" if os.name == "nt" else ""))
    p = subprocess.run([exe, *args], capture_output=True, timeout=150)
    require(p.returncode == code, (name, args, p.returncode, code, p.stderr[:800]))
    return p.stdout


def rows(data):
    return list(csv.DictReader(io.StringIO(data.decode("ascii"))))


def save(folder, filename, table):
    with (folder / filename).open("x", encoding="ascii", newline="") as f:
        writer = csv.DictWriter(f, list(table[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(table)


def state_checks(name, data, commits):
    require(len(data) == commits * STATE.size, (name, len(data), commits))
    for i, values in enumerate(STATE.iter_unpack(data)):
        frame, phase, mask, chosen = values[:4]
        require(frame == i and phase <= 12 and mask in (3, 5, 6, 7) and
                chosen < 3 and (1 << chosen) & mask, (name, i, values[:4]))
        require(all(map(math.isfinite, values[8:])), (name, i, "nonfinite"))
        require(abs(sum(q*q for q in values[14:18]) - 1.) < 1e-6, (name, i, "quaternion"))
        # 8 header words + 13 rigid-body scalars, then actual and demanded 6+6+4 groups.
        for j in (21, 37):
            thrust = values[j:j+6]
            angle = values[j+6:j+12]
            surface = values[j+12:j+16]
            require(min(thrust) >= 0. and max(thrust) <= 7000. and
                    min(angle) >= 0. and max(angle) <= math.pi/2 and
                    min(surface) >= -.6 and max(surface) <= .6, (name, i, j))


def one(case, opts):
    name = case["case"]
    n = min(FRAMES, int(case["onset"])+120) if opts.quick else FRAMES
    commits, stage, cause = STOPS.get(name, (n, "OK", "OK"))
    rc = 3 if stage != "OK" else 0
    args = [name, "--frames", str(n)]
    row, = rows(execute(opts.build, "triplex_bench", *args, "--summary", code=rc))
    require((int(row["committed"]), row["stage"], row["flight"]) == (commits, stage, cause), row)
    require(all(row[key] == val for key, val in case.items()), (row, case))
    if name == "branch-air":
        require(row["phase"] == "abort" and int(row["abort_frames"]) == n-7600, row)
    if name in ("branch-baro", "branch-mag"):
        require(row["phase"] == "outbound" and int(row["abort_frames"]) == 0, row)
    if name == "i2c-common":
        require(int(row["abort_frames"]) == 96, row)
    direct = execute(opts.build, "triplex_bench", *args, "--states", code=rc)
    state_checks(name, direct, commits)
    if opts.states:
        (opts.out / (name + ".bin")).write_bytes(direct)
    signature = hashlib.sha256(direct).hexdigest()
    detail = []
    for family, ident in FAMILY.items():
        exe = "bench_" + family
        log, = rows(execute(opts.build, exe, *args, code=rc))
        require((log["family"], log["last_stage"], log["last_flight"], log["epoch"]) ==
                (ident, stage, cause, "1"), log)
        require(int(log["apex"]) == (12 if rc else 17) and int(log["cause"]) == int(bool(rc)) and
                int(log["discarded"]) == int(log["hm"]) == int(bool(rc)) and
                int(log["prepared"]) == int(log["diagnostics"]) == int(log["committed"]) == commits and
                int(log["clock_checks"]) == 5*commits + (2 if rc else 0) and int(log["after"]) == 0, log)
        via = execute(opts.build, exe, *args, "--states", code=rc)
        if via != direct:
            first = next((i for i, pair in enumerate(zip(via, direct)) if pair[0] != pair[1]),
                         min(len(via), len(direct)))
            raise ValueError((family, name, "first different byte at frame, offset", divmod(first, STATE.size)))
        detail.append(log | {"state_bytes": len(via), "state_sha256": hashlib.sha256(via).hexdigest()})
        if name in {"nominal", "alternate", "old-epoch", "branch-air", "i2c-common", "split"}:
            warm, = rows(execute(opts.build, exe, *args, "--warm", code=rc))
            require(warm.pop("epoch") == "2" and warm == {k: v for k, v in log.items() if k != "epoch"}, warm)
            require(execute(opts.build, exe, *args, "--warm", "--states", code=rc) == direct,
                    (name, family, "warm restart trajectory"))
    if name in ("nominal", "alternate", "path-a", "path-b", "reverse", "duplicate", "crc-a", "replay-a") and not opts.quick:
        legacy = execute(opts.build, "triplex_tilt", "nominal", "--states")
        require(direct == legacy, (name, "differs from the direct 53-field tilt path"))
    return row | {"state_bytes": len(direct), "state_sha256": signature}, detail

def negatives(opts):
    table = []
    direct = execute(opts.build, "triplex_bench", "nominal", "--frames", "12", "--states")
    state_checks("nominal", direct, 12)
    for family, ident in FAMILY.items():
        for key, expect in INJECT.items():
            args = ("nominal", "--frames", "12", "--inject", key)
            rc = 0 if key == "none" else 3
            row, = rows(execute(opts.build, "bench_" + family, *args, code=rc))
            actual = tuple(int(row[c]) for c in ["apex", "cause", "committed", "discarded", "prepared",
                                                 "diagnostics", "clock_checks", "after", "hm"])
            require(row["family"] == ident and actual == expect, (key, actual, expect))
            # Verify the committed prefix independently of the status counters.
            prefix = direct[:expect[2]*STATE.size]
            for warm in ((), ("--warm",)):
                states = execute(opts.build, "bench_" + family, *args, *warm, "--states", code=rc)
                require(states == prefix, (family, key, warm, "committed state prefix"))
            table.append(row)
        for argv in (["unknown"], ["nominal", "--inject", "fake"], ["split", "--frames", "1"],
                     ["nominal", "--frames", "0"], ["nominal", "--states", "--states"],
                     ["power", "--inject", "pre"]):
            execute(opts.build, "bench_" + family, *argv, code=2)
        execute(opts.build, "bench_" + family, "nominal", "--warm", "--warm", code=2)
        stale, = rows(execute(opts.build, "bench_" + family, "nominal", "--frames", "12",
                              "--warm", "--inject", "epoch", code=3))
        require((stale["epoch"], stale["committed"], stale["apex"], stale["cause"]) ==
                ("2", "3", "11", "5"), stale)
    for argv in ([], ["bad"], ["nominal", "--node", "1"], ["split", "--node", "10"],
                 ["nominal", "--stride", "0"], ["power", "--lanes", "8"], ["monitor", "--lanes", "0"],
                 ["power", "--at", "008"], ["split", "--frames", "2"], ["gap", "--at", "-1"],
                 ["nominal", "--frames", "27601"], ["nominal", "--states", "--summary"],
                 ["nominal", "--frames", "1", "--frames", "2"], ["power", "--at"],
                 ["blind", "--span", "0"], ["nominal", "--summary", "--stride", "2"],
                 ["nominal", "--details", "--summary"], ["nominal", "--details", "--states"],
                 ["nominal", "--details", "--details"]):
        execute(opts.build, "triplex_bench", *argv, code=2)
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("out", nargs="?", type=Path, help="new external directory for results")
    parser.add_argument("--injections-only", action="store_true",
                        help="check both partition layouts and committed prefixes without writing results")
    parser.add_argument("--jobs", type=int, choices=range(1, 17), default=2)
    parser.add_argument("--quick", action="store_true", help="stop 120 frames after each default onset")
    parser.add_argument("--states", action="store_true", help="retain the canonical direct bytes")
    opts = parser.parse_args()
    opts.build = opts.build.resolve()
    if opts.injections_only:
        if opts.out is not None or opts.quick or opts.states:
            parser.error("--injections-only takes no output directory, --quick or --states")
        checks = negatives(opts)
        require(len(checks) == 20, "incomplete injection matrix")
        print("Checked 20 partition records and 40 cold/warm state prefixes")
        return
    if opts.out is None:
        parser.error("provide an output directory or use --injections-only")
    require(not opts.out.resolve().is_relative_to(Path(__file__).resolve().parents[2]), "output inside checkout")
    opts.out.mkdir(parents=True, exist_ok=False)
    cases = rows(execute(opts.build, "triplex_bench", "--list"))
    names = {r["case"] for r in cases}
    require(len(cases) == len(names) == 42 and set(STOPS) <= names, names)
    save(opts.out, "injections.csv", negatives(opts))
    missions, profiles = [], []
    with ThreadPoolExecutor(max_workers=opts.jobs) as pool:
        for record, pair in pool.map(lambda c: one(c, opts), cases):
            missions.append(record)
            profiles.extend(pair)
            print(record["case"], record["stage"], record["committed"], record["state_sha256"][:14], flush=True)
    save(opts.out, "missions.csv", missions)
    save(opts.out, "partitions.csv", profiles)
    total = sum(int(r["committed"]) for r in missions)
    print(f"{len(cases)} missions, {len(STOPS)} retained stops, {total} committed frames per interface")
    print("53 fields, 392 bytes per frame. Shared model and voter. No target timing or isolation credit.")


if __name__ == "__main__":
    main()
