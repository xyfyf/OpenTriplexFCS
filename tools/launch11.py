"""Audit a checked host partition startup against a normalized release table."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
import csv
import os
from pathlib import Path
import subprocess
import sys

from evidence11 import SNAPSHOT, require, read

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"runtime"/"avionics"))
import contracts11
from windows11 import FAMILY

FIELDS = ("fixture boot reserve epoch counter advances starts status cause committed diagnostics "
          "checked reports after_commit due_ns").split()
INVALID = ("zero_frames too_long profile no_owner no_witness no_storage no_advance wrong_start "
           "end_counter null_request null_images no_bank").split()
TIMING = "overflow wrong_release early_release misaligned".split()
STORE = {"journal_bad": (2, 1, 0), "other_owner": (2, 1, 0), "other_profile": (2, 1, 0),
         "ambiguous": (6, 2, 1), "counter_offline": (4, 1, 1), "power_cut": (4, 2, 1),
         "readback": (5, 2, 1)}
SETUP = {"os_mode": (2, 0, 0), "port": (3, 1, 0), "set_mode": (6, 0, 1)}
RUNTIME = {"late_dispatch": (10, 0, 0, 0), "witness_old": (19, 2, 0, 0),
           "stale_input": (11, 5, 0, 1), "post": (19, 7, 2, 10)}
NORMAL = ["warm", "cold", "tilt", "mission"]
UNUSED = 2**32-1


def rows():
    for family, fixture in FAMILY.items():
        records = contracts11.synthetic(family)
        schedule = records["module_schedule"]["body"]
        schedule["phase_ns"] = 500000
        cfg = dict(target=family, board="test", review_id="test")
        contract = contracts11.validate(records, cfg)
        slots = [w for w in schedule["windows"] if w["partition"] == "T11_SIL"]
        require(len(slots) == contract["releases"] == 20, family)
        samples = [f"slot{i:02d}" for i in range(21)]
        for key in [*samples, *NORMAL, *INVALID, *TIMING, *STORE, *SETUP, *RUNTIME]:
            index = int(key[4:]) if key.startswith("slot") else 19
            due = -1
            if index < 20 and key not in INVALID and key != "overflow":
                end = slots[index]["start_ns"]+slots[index]["duration_ns"]
                due = 7000000000+end-contracts11.FINISH
                if key == "misaligned":
                    # 1 ns is aligned only on the 653 host fixture. The independent
                    # release timestamp still disagrees, so both reject the start.
                    due = due+1 if schedule["tick_ns"] == 1 else -1
            status = cause = committed = checked = reports = starts = 0
            boot, reserve, epoch, counter, advances = 1, UNUSED, 0, 1, 0
            if key in INVALID:
                pass
            elif index == 20 or key in TIMING:
                boot = 2
            elif key in STORE:
                boot = 3
                reserve, counter, advances = STORE[key]
            else:
                reserve, advances = 0, 1
                counter = epoch = 1 if key == "cold" else 2
                if key in SETUP:
                    boot = 4
                    status, cause, starts = SETUP[key]
                else:
                    boot, starts = 5, 1
                    if key in RUNTIME:
                        status, cause, committed, checked = RUNTIME[key]
                        reports = 1
                    else:
                        status = 17
                        committed = 27600 if key == "mission" else 3
                        checked = 5*committed
            values = (fixture, boot, reserve, epoch, counter, advances, starts, status, cause,
                      committed, committed, checked, reports, int(key == "post"), due)
            yield dict(family=family, case=key, **dict(zip(FIELDS, map(str, values), strict=True)))


def audit(records):
    expected = list(rows())
    require(len(records) == len(expected) == 110, "checked launch coverage")
    for a, b in zip(records, expected, strict=True):
        require(a == b, (a, b))
    print("PASS", len(records), "checked launch cases, initializations by boot code",
          dict(Counter(r["boot"] for r in records)))
    print("The first release is simulated. The journal and counter are host memory.")


def run(build, out):
    results = []
    for row in rows():
        exe = build/("launch_"+row["family"]+(".exe" if os.name == "nt" else ""))
        output = subprocess.check_output([exe, row["case"]], text=True, timeout=120)
        observed = dict(zip(FIELDS, output.strip().split(","), strict=True))
        results.append(dict(family=row["family"], case=row["case"], **observed))
    audit(results)
    if out:
        with out.open("x", newline="", encoding="ascii") as stream:
            writer = csv.DictWriter(stream, list(results[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(results)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path, nargs="?", help="Omit to check archived observations only")
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    if args.build:
        run(args.build.resolve(strict=True), args.out)
    elif args.out:
        p.error("--out needs an executable build")
    else:
        audit(read(SNAPSHOT.parent/"portability"/"launch.csv"))
