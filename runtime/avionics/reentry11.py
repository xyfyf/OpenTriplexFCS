# SPDX-License-Identifier: GPL-3.0-or-later
"""Run a fixed transition table against trusted host fixtures, one process per row."""
import argparse
from collections import Counter
from dataclasses import dataclass
from hashlib import sha256
from itertools import product
import os
from pathlib import Path
import subprocess

FAMILIES = {"vxworks653": 653, "integrity178": 178}
COMMIT, WAIT, DONE, REENTRY = 15, 16, 17, 18
FIELDS = ("family hits status cause frame prepared diagnostics live discards "
          "after_commit reports hm_failures clocks taps checked").split()


@dataclass(frozen=True)
class Transition:
    clocks: int           # In the affected frame, excluding previous complete frames
    taps: int             # Number of callbacks entered on a dual-clock run
    prepared: int         # Accepted by the driver
    diagnostic: int       # Successful writes, even if a later commit fails
    live: int             # Actual change to the active image
    discard: int          # Cleanups after the application returned
    status: int = REENTRY


# The expected states are independent of the fixture's reported values.
#                      clocks taps prepared sent live discard [first fault]
TABLE = {
    "start":          Transition(1, 0, 0, 0, 0, 0),
    "read":           Transition(1, 1, 0, 0, 0, 0),
    "received":       Transition(2, 1, 0, 0, 0, 0),
    "prepare-before": Transition(2, 2, 0, 0, 0, 1),
    "prepare-after":  Transition(2, 2, 0, 0, 0, 1),
    "prepare-fail":   Transition(2, 2, 0, 0, 0, 1),
    "repeat":         Transition(2, 2, 0, 0, 0, 1),
    "computed":       Transition(3, 2, 1, 0, 0, 1),
    "write":          Transition(3, 3, 1, 1, 0, 1),
    "write-fail":     Transition(3, 3, 1, 0, 0, 1),
    "finish":         Transition(4, 3, 1, 1, 0, 1),
    "commit-before":  Transition(4, 4, 1, 1, 1, 0),
    "commit-after":   Transition(4, 4, 1, 1, 1, 0),
    "commit-fail":    Transition(4, 4, 1, 1, 0, 1),
    "discard":        Transition(4, 4, 1, 1, 0, 1, COMMIT),
    "report":         Transition(4, 4, 1, 1, 0, 1, COMMIT),
    "report-fail":    Transition(4, 4, 1, 1, 0, 1, COMMIT),
    "wait":           Transition(4, 5, 1, 1, 1, 0),
    "wait-fail":      Transition(4, 5, 1, 1, 1, 0),
    "timeout":        Transition(4, 5, 1, 1, 1, 0, WAIT),
    "tap-start":      Transition(1, 1, 0, 0, 0, 0),
    "tap-read":       Transition(2, 2, 0, 0, 0, 0),
    "tap-computed":   Transition(3, 3, 1, 0, 0, 1),
    "tap-before":     Transition(4, 4, 1, 1, 0, 1),
    "tap-after":      Transition(4, 5, 1, 1, 1, 0),
}
CONTROLS = ("normal", "install")
WAITS = ("wait", "wait-fail", "timeout")


def plan():
    for family, model, boot, clock in product(FAMILIES, ("hover", "tilt"), ("cold", "warm"),
                                               ("single", "checked")):
        for site in (*CONTROLS, *TABLE):
            if site.startswith("tap-") and clock == "single":
                continue
            for frame in range(1 if site in CONTROLS else 2 if site in WAITS else 3):
                yield family, model, boot, clock, frame, site


def expected(family, model, boot, clock, frame, site):
    code = FAMILIES[family]
    checked = clock == "checked"
    if site in CONTROLS:
        stamps = 15 if checked else 0
        return (code, int(site == "install"), DONE, 0, 2, 3, 3, 3, 0, 0, 0, 0, 12, stamps, stamps)
    row = TABLE[site]
    hits = 3 if site == "repeat" else 0 if site == "timeout" else 1
    stamps = 5*frame+row.taps if checked else 0
    return (code, hits, row.status, 0, frame, frame+row.prepared, frame+row.diagnostic,
            frame+row.live, row.discard, row.live, 1, int(site == "report-fail"),
            4*frame+row.clocks, stamps, stamps-int(site.startswith("tap-")))


def verify(case, data):
    line = ",".join(map(str, expected(*case)))
    if data != line+"\n":
        cells = data.rstrip("\n").split(",")
        if len(cells) == len(FIELDS):
            for field, actual, want in zip(FIELDS, cells, line.split(","), strict=True):
                if actual != want:
                    raise ValueError(f"{case} unexpected {field}, expected {want}")
        raise ValueError(f"{case} malformed record")
    return line


def run(build, event=None):
    cases = list(plan())
    totals = Counter((item[0], item[3]) for item in cases)
    if len(set(cases)) != 1064 or totals != {(f, clock): size for f in FAMILIES
                                             for clock, size in (("single", 236), ("checked", 296))}:
        raise ValueError("incomplete reentry plan")
    digest = sha256()
    count = 0
    for case in cases:
        family, model, boot, clock, frame, site = case
        if event and site != event:
            continue
        path = build/("reentry_"+family+(".exe" if os.name == "nt" else ""))
        result = subprocess.run([str(path), model, boot, clock, str(frame), site],
                                capture_output=True, encoding="ascii", timeout=10)
        if result.returncode or result.stderr:
            raise ValueError(f"{case} fixture failed, exit {result.returncode}")
        line = verify(case, result.stdout)
        digest.update((",".join(map(str, case))+","+line+"\n").encode("ascii"))
        count += 1
    if not count:
        raise ValueError("no transitions selected")
    print(f"Checked {count} host transitions, {len(FIELDS)} fields, SHA-256 {digest.hexdigest()}")


if __name__ == "__main__":
    options = argparse.ArgumentParser(description=__doc__)
    options.add_argument("--build", required=True, type=Path, help="trusted CMake build")
    options.add_argument("--event", choices=(*CONTROLS, *TABLE))
    args = options.parse_args()
    run(args.build.resolve(), args.event)
