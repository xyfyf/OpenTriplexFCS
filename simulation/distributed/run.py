# SPDX-License-Identifier: GPL-3.0-or-later
"""Run or independently recheck distributed SIL scenarios. Use a new output directory."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

from audit import audit
from profile13 import load, require

HERE = Path(__file__).resolve().parent
# The direct CLI starts in the distributed/ import directory. Do not leave a
# new import search path behind for callers that embed the verifier.
sys.path.insert(0, str(HERE.parent))
try:
    import records
finally:
    sys.path.pop(0)

TOOLS = ("profile13.py", "execute.py", "ballot.py", "descent_check.py", "rate_check.py", "audit.py", "run.py")
REFERENCE = HERE.parent / "reference"
RECEIPT = "opentriplex-distributed-receipt-1"


def digest(data):
    return hashlib.sha256(data).hexdigest()


def file_hash(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(131072), b""):
            h.update(block)
    return h.hexdigest()


class HashedCSV:
    """Support csv.DictWriter without writing a second CSV during replay."""
    def __init__(self):
        self.hash = hashlib.sha256()

    def write(self, text):
        self.hash.update(text.encode("ascii"))
        return len(text)


def encode(result):
    return (json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n").encode("ascii")


def review(folder, case, receipt, replay):
    trace = folder / "trace.jsonl"
    summary = folder / "summary.csv"
    receipt["trace_sha256"] = file_hash(trace)
    with trace.open("rb") as records:
        if replay:
            mirror = HashedCSV()
            findings = audit(case, records, mirror)
            require(file_hash(summary) == mirror.hash.hexdigest(), "summary differs from observations")
        else:
            with summary.open("x", encoding="ascii", newline="") as output:
                findings = audit(case, records, output)
    # The separate reference integrator uses the actual command, without
    # the C++ voter or C++ plant. Keep stderr private if the numerical checks fail.
    proc = subprocess.run([sys.executable, "-B", REFERENCE / "check.py",
                           folder / "scenario.json", trace],
                          stdin=subprocess.DEVNULL, capture_output=True, timeout=180)
    if proc.returncode != 0:
        if not replay:
            with (folder / "stderr.txt").open("ab") as f:
                f.write(proc.stderr)
        raise ValueError("motion reference failed, run simulation/reference/check.py locally")
    reference = json.loads(proc.stdout)
    require(isinstance(reference, dict) and reference.get("id") == case["id"] and
            reference.get("schema") == "opentriplex-motion-reference-1" and
            reference.get("attempts") == findings["attempts"] and
            reference.get("status") == findings["status"], "motion reference disagrees")
    require(file_hash(trace) == receipt["trace_sha256"], "trace changed during verification")
    receipt.update(observed=findings, summary_sha256=file_hash(summary),
                   motion_reference=reference, passed=True)
    return findings


def run(binary, base, raw, case, destination, replay):
    name = case["id"]
    folder = destination / name
    source, trace, report = (folder / s for s in ("scenario.json", "trace.jsonl", "receipt.json"))
    receipt = dict(base, id=name, scenario_sha256=digest(raw))
    if replay:
        before = records.validate_case(folder)
        require(source.read_bytes() == raw, "scenario differs from selected input")
        result = review(folder, case, receipt, True)
        require(report.read_bytes() == encode(receipt), "receipt, simulation tools or binary mismatch")
        require(before == records.validate_case(folder), "record changed during verification")
        return result
    folder.mkdir()
    source.write_bytes(raw)
    try:
        # Keeping the simulation in a separate process bounds a stalled run.
        # Empty pipes on coordinator exit cause the workers to leave their read loops.
        with trace.open("xb") as f, (folder / "stderr.txt").open("xb") as errors:
            completed = subprocess.run([sys.executable, "-B", "-u", HERE / "execute.py", binary, source],
                                       stdin=subprocess.DEVNULL, stdout=f, stderr=errors, timeout=300,
                                       env=dict(os.environ, PYTHONIOENCODING="utf-8"))
        require(completed.returncode == 0, f"simulation process returned {completed.returncode}")
        return review(folder, case, receipt, False)
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        receipt["passed"] = False
        receipt["error_type"] = type(error).__name__
        if trace.is_file():
            receipt["trace_sha256"] = file_hash(trace)
        raise
    finally:
        report.write_bytes(encode(receipt))


def unmodified(binary, tools, base):
    try:
        return (file_hash(binary) == base["engine_sha256"] and
                all(file_hash(path) == base["tools_sha256"][key] for key, path in tools.items()))
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path, help="CMake directory with triplex_node")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--out", type=Path, help="new output folder")
    mode.add_argument("--verify", type=Path, help="recheck an existing run without launching the simulator")
    select = parser.add_mutually_exclusive_group()
    select.add_argument("--case", action="append", type=Path, help="repeat to select individual cases")
    select.add_argument("--full", action="store_true", help="add all 138 s conversion missions")
    args = parser.parse_args()
    try:
        binary = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
        require(binary.is_file(), "build the triplex_node target first")
        paths = args.case or sorted((HERE / "cases").glob("*.json"))
        if args.full:
            paths.extend(sorted((HERE / "missions").glob("*.json")))
        inputs = []
        for path in paths:
            with path.open("rb") as f:
                raw = f.read(131073)
            inputs.append((raw, load(raw)))
        require(inputs and len({case["id"] for _, case in inputs}) == len(inputs), "missing or duplicate case")
        destination = args.verify or args.out
        if args.out:
            require(not destination.resolve().is_relative_to(HERE.parents[1]),
                    "keep generated records outside the repository")
            destination.mkdir(exist_ok=False, parents=True)
        else:
            ids = tuple(case["id"] for _, case in inputs)
            before = records.validate_run(destination, ids)
        tools = {file: HERE / file for file in TOOLS}
        tools["simulation/records.py"] = HERE.parent / "records.py"
        tools.update({f"reference/{f}": REFERENCE / f for f in ("check.py", "dynamics.py")})
        base = dict(schema=RECEIPT, layer="host-process-sil", engine_sha256=file_hash(binary),
                    tools_sha256={key: file_hash(path) for key, path in tools.items()})
    except (ValueError, OSError, RecursionError) as error:
        print("Invalid setup:", str(error) if isinstance(error, ValueError) else type(error).__name__,
              file=sys.stderr)
        return 2

    failures = 0
    for raw, case in inputs:
        if not unmodified(binary, tools, base):
            print("Engine or verification scripts changed between cases", file=sys.stderr)
            return 1
        try:
            r = run(binary, base, raw, case, destination, bool(args.verify))
            print(case["id"], "PASS", r["status"], r["attempts"],
                  "held frames", r["frames"]["held"], "off-vector frames", r["frames"]["off_vector"],
                  flush=True)
        except (OSError, ValueError, subprocess.TimeoutExpired) as error:
            failures += 1
            print(case["id"], "FAIL", str(error) if isinstance(error, ValueError) else type(error).__name__,
                  file=sys.stderr)
    if not unmodified(binary, tools, base):
        print("Engine or verification scripts changed during the run", file=sys.stderr)
        return 1
    if args.verify:
        try:
            require(before == records.validate_run(destination, ids), "record set changed")
        except (OSError, ValueError):
            print("Record set changed during verification", file=sys.stderr)
            return 1
    return int(failures != 0)


if __name__ == "__main__":
    sys.exit(main())
