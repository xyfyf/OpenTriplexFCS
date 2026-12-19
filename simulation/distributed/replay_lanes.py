# SPDX-License-Identifier: GPL-3.0-or-later
"""Re-execute the three lanes with a trusted local build. Read-only on the run.

Use alongside run.py --verify. This checks deterministic reproduction with the
same C++ engine and scenario generator. It shares their assumptions and defects.
Recorded actuator requests drive the plant. The offline ballot and independent
motion checks remain necessary.
"""
import argparse
import base64
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import stat
import struct
import subprocess
import sys

from execute import ACT, COAST, EVIDENCE, HELLO, LANE, LOCAL, PLANT, RATE, SAMPLE, Worker
from profile13 import LANES, Stimulus, lane_index, load, unique
from run import HERE, RECEIPT, digest, file_hash, records

FIELDS = ("status", "height_source", "nav_down", "primary_down", "inertial", "allocation", "wire")
TERMINAL = {"GROUND": 2, "NUMERIC": 3, "HORIZON": 4}


class ReplayError(ValueError):
    """Only fixed diagnostics and validated frame and lane indices reach stdout."""


def check(condition, message):
    if not condition:
        raise ReplayError(message)


def identical(value, expected):
    """Match native telemetry types and exact binary64 values, including signed zero."""
    if type(value) is not type(expected):
        return False
    if type(expected) is list:
        return len(value) == len(expected) and all(identical(a, b) for a, b in zip(value, expected))
    if type(expected) is float:
        return (math.isfinite(value) and value == expected and
                (value != 0. or math.copysign(1., value) == math.copysign(1., expected)))
    return value == expected


def telemetry(worker):
    if worker is None:  # suspended, no sample or reply
        return 5, 0, [0., 0.], 0., [0, 0.], None, ""
    code, source, limited, quality, raw, p, v, accel, *effort, a, b = LANE.unpack(worker.read(LANE))
    # The trace omits stale filter state on a failed sensor read. An inhibited
    # or failed controller still reports the measured position and speed.
    nav = [0., 0.] if code == 1 else [p, v]
    inertial = [0, 0.] if code == 1 else [quality, accel]
    allocation = [limited, *effort] if code == 0 else None
    wire = base64.b64encode(a + b).decode("ascii") if code == 0 else ""
    return code, source, nav, raw, inertial, allocation, wire


def replay(binary, case, stream):
    """Check an ordered trace in constant storage. Only the build supplies code."""
    clock = Stimulus(case)
    options = (8 * case["height_check"] + 32 * case["climb_feedforward"] +
               64 * case["rate_guard"] + 128 * case["inertial_guard"] +
               256 * case.get("dual_window", False))
    attempts = case["expect"]["attempts"]
    terminal = TERMINAL[case["expect"]["status"]]
    trace = hashlib.sha256()
    with ExitStack() as stack:
        plant = Worker(stack, binary, "plant", case["frames"], case.get("latch_us", 0),
                       case.get("thrust_tau_ms", 0))
        state = plant.read(PLANT)
        generation = [1] * 3
        lanes = [Worker(stack, binary, "lane", lane_index(case, i), 1, 0) for i in LANES]
        for k in range(attempts):
            raw = stream.readline(32769)
            check(0 < len(raw) <= 32768, f"frame {k} missing or oversized")
            trace.update(raw)
            row = json.loads(raw, object_pairs_hook=unique)
            check(type(row) is dict and identical(row.get("frame"), k), f"frame {k} order")
            check(all(type(row.get(key)) is list and len(row[key]) == 3 for key in FIELDS),
                  f"frame {k} lane count")
            stimulus = clock.frame(k)
            # Use the verified preceding body, actuator feedback and pressure.
            # No endpoint, offer, recorded sensor or status selects a lane input.
            sensors = state[HELLO.size:HELLO.size + 33 * 8]
            for i in LANES:
                bit = 1 << i
                if stimulus["start"] & bit:
                    lanes[i].close()
                    generation[i] += 1
                    lanes[i] = Worker(stack, binary, "lane", lane_index(case, i), generation[i], k)
                if not stimulus["paused"] & bit:
                    flags = options | stimulus["flags"][i]
                    lanes[i].send(SAMPLE.pack(k, flags, *stimulus["bias"][i]) + sensors)
            check(("descent" in case) == ("descent" in row) and
                  ("coast_ms" in case) == ("coast" in row) and
                  case.get("coast_control", False) == ("coast_control" in row) and
                  case.get("rate_backup", False) == ("rate_backup" in row), f"frame {k} descent policy")
            for i in LANES:
                worker = None if stimulus["paused"] & (1 << i) else lanes[i]
                for field, expected in zip(FIELDS, telemetry(worker), strict=True):
                    check(identical(row[field][i], expected), f"frame {k} lane {i} {field}")
                if "descent" in case:
                    check(type(row["descent"]) is list and len(row["descent"]) == 3,
                          f"frame {k} descent lane count")
                    report = list(EVIDENCE.unpack(worker.read(EVIDENCE))) if worker else None
                    if row["status"][i] != 0:
                        report = None
                    check(identical(row["descent"][i], report), f"frame {k} lane {i} descent")
                if "coast_ms" in case:
                    check(type(row["coast"]) is list and len(row["coast"]) == 3,
                          f"frame {k} extrapolation lane count")
                    coast = list(COAST.unpack(worker.read(COAST))) if worker else [0, 0, 0, 0., 0.]
                    check(identical(row["coast"][i], coast), f"frame {k} lane {i} extrapolation")
                if case.get("coast_control"):
                    used, value = LOCAL.unpack(worker.read(LOCAL)) if worker else (0, 0.)
                    check(type(row["coast_control"]) is list and len(row["coast_control"]) == 3
                          and used in (0, 1) and (used or value == 0.)
                          and identical(row["coast_control"][i], value if used else None),
                          f"frame {k} lane {i} selected height")
                if case.get("rate_backup"):
                    values = list(RATE.unpack(worker.read(RATE))) if worker else [0]*7+[0., 0.]
                    check(type(row["rate_backup"]) is list and len(row["rate_backup"]) == 3
                          and identical(row["rate_backup"][i], values), f"frame {k} lane {i} rate backup")

            command = row.get("command")
            check(type(command) is list and len(command) == 16 and
                  all(type(x) is float and math.isfinite(x) for x in command), f"frame {k} command")
            plant.send(ACT.pack(k, stimulus["failed"], *stimulus["caps"], *command))
            state = plant.read(PLANT)
            actual = list(PLANT.unpack(state))
            check(identical(row.get("plant"), actual), f"frame {k} plant")
            check(actual[1] == (terminal if k + 1 == attempts else 1), f"frame {k} terminal status")
        check(not stream.read(1), "extra records after terminal frame")
    return trace.hexdigest()


def verify(binary, root, source, case):
    name = case["id"]
    folder = root / name
    files = ("scenario.json", "receipt.json", "trace.jsonl")
    before = records.validate_case(folder, files)
    # The engine is an explicit local input. A matching receipt cannot
    # authorize an executable shipped inside the untrusted record tree.
    info = binary.lstat()
    check(stat.S_ISREG(info.st_mode) and
          not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT and
          not binary.resolve(strict=True).is_relative_to(root.resolve(strict=True)),
          "use a separate trusted local engine")
    with (folder / "scenario.json").open("rb") as f:
        check(f.read(131073) == source, "scenario differs from selected input")
    with (folder / "receipt.json").open("rb") as f:
        raw = f.read(1048577)
    check(len(raw) <= 1048576, "oversized receipt")
    report = json.loads(raw, object_pairs_hook=unique)
    check(type(report) is dict and report.get("schema") == RECEIPT and
          report.get("id") == name and report.get("layer") == "host-process-sil" and
          report.get("passed") is True and report.get("scenario_sha256") == digest(source),
          "invalid case receipt")
    # An unsigned digest binds a local build to the record. It confers no trust.
    # Never obtain a path, command or worker role from the report.
    engine = file_hash(binary)
    check(report.get("engine_sha256") == engine, "engine mismatch")
    with (folder / "trace.jsonl").open("rb") as stream:
        actual = replay(binary, case, stream)
    check(actual == report.get("trace_sha256"), "trace digest mismatch")
    check(file_hash(binary) == engine, "engine changed during replay")
    check(records.validate_case(folder, files) == before, "record changed during replay")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path,
                        help="trusted local CMake directory containing triplex_node")
    parser.add_argument("--run", required=True, type=Path, help="existing distributed run")
    select = parser.add_mutually_exclusive_group()
    select.add_argument("--case", action="append", type=Path, help="repeat to select scenario files")
    select.add_argument("--full", action="store_true", help="include all conversion missions")
    args = parser.parse_args()
    try:
        binary = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
        check(binary.is_file(), "missing local engine")
        paths = args.case or sorted((HERE / "cases").glob("*.json"))
        if args.full:
            paths.extend(sorted((HERE / "missions").glob("*.json")))
        inputs = []
        for path in paths:
            with path.open("rb") as f:
                source = f.read(131073)
            inputs.append((source, load(source)))
        check(inputs and len({c["id"] for _, c in inputs}) == len(inputs), "missing or duplicate case")
    except (OSError, ValueError, RecursionError) as error:
        print("Invalid setup", str(error) if isinstance(error, ReplayError) else type(error).__name__,
              file=sys.stderr)
        return 2
    for source, case in inputs:
        try:
            verify(binary, args.run, source, case)
        except (OSError, ValueError, ArithmeticError, RecursionError, struct.error,
                subprocess.SubprocessError) as error:
            print(case["id"], "FAIL", str(error) if isinstance(error, ReplayError) else type(error).__name__,
                  file=sys.stderr)
            return 1
        print(case["id"], "PASS", case["expect"]["attempts"], "frames, three lanes replayed", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
