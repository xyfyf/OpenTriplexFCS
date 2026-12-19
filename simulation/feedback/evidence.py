# SPDX-License-Identifier: GPL-3.0-or-later
"""Read fixed distributed cases. No executable or import path comes from a record."""
import base64
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import re
import sys

if __package__:
    from .monitor import Proposal, Sample
else:
    from monitor import Proposal, Sample

SIM = Path(__file__).resolve().parents[1]
DISTRIBUTED = SIM / "distributed"
sys.path[:0] = [str(DISTRIBUTED), str(SIM.parent)]
try:
    from audit import audit
    from ballot import decode
    from profile13 import LANES, PERIOD, load, require, unique
    from simulation import records
    from simulation.reference.check import verify as motion
finally:
    del sys.path[:2]

CASES = ("loss-during-climb", "loss-feedforward", "gap-strict", "gap-revalidate",
         "station-split", "isolated-view", "late-task")


@dataclass(frozen=True)
class Trace:
    proposals: tuple  # one chronological sequence per lane
    samples: tuple
    winners: tuple  # post hoc scoring only
    applied: tuple
    losses: tuple


def extract(item, proposals, samples, winners, applied):
    k = item["frame"]
    for lane in LANES:
        encoded = item["wire"][lane]
        proposal = None
        if encoded:
            generation = int.from_bytes(base64.b64decode(encoded, validate=True)[8:12], "big")
            offer = decode(encoded, lane, generation, k)
            proposal = Proposal(k, generation, tuple(offer[15:21]))
        proposals[lane].append(proposal)
    # Recreate lane.cpp's readback of the *preceding* successful plant step.
    # Rounding nonnegative thrust ties upward matches C round().
    plant = item["plant"]
    require(plant[0] == k+1 and plant[1] != 3, "missing physical sample")
    samples.append(Sample(k+1, tuple(math.floor(2*t+.5) for t in plant[19:25])))
    winners.append(tuple(end[3] if end[2] else None for end in item["end"][:6]))
    applied.append(tuple(item["command"][:6]))


class SummaryHash:
    def __init__(self):
        self.digest = hashlib.sha256()

    def write(self, text):
        self.digest.update(text.encode("ascii"))
        return len(text)


def tools():
    paths = {name: DISTRIBUTED / name for name in
             ("audit.py", "ballot.py", "descent_check.py", "rate_check.py", "profile13.py", "execute.py", "run.py")}
    paths.update({"reference/check.py": SIM / "reference/check.py",
                  "reference/dynamics.py": SIM / "reference/dynamics.py",
                  "simulation/records.py": SIM / "records.py"})
    return {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in paths.items()}


def bounded(folder, name):
    with (folder / name).open("rb") as f:
        raw = f.read(records.LIMITS[name]+1)
    require(len(raw) <= records.LIMITS[name], "oversized record")
    return raw


def read_case(root, name, hashes):
    require(name in CASES and PERIOD == 5000, "unsupported scenario or frame period")
    folder = root / name
    before = records.validate_case(folder)
    raw = bounded(folder, "scenario.json")
    require(raw == (DISTRIBUTED / "cases" / (name+".json")).read_bytes(), "scenario mismatch")
    case = load(raw)
    require(case["id"] == name, "scenario ID mismatch")
    receipt = json.loads(bounded(folder, "receipt.json"), object_pairs_hook=unique)
    engine = receipt["engine_sha256"]
    require(type(engine) is str and re.fullmatch("[a-f0-9]{64}", engine) and
            receipt["schema"] == "opentriplex-distributed-receipt-1" and
            receipt["layer"] == "host-process-sil" and receipt["passed"] is True and
            receipt["id"] == name and receipt["tools_sha256"] == hashes and
            receipt["scenario_sha256"] == hashlib.sha256(raw).hexdigest(), "invalid receipt")
    summary = hashlib.sha256(bounded(folder, "summary.csv")).hexdigest()
    require(summary == receipt["summary_sha256"], "summary digest mismatch")
    commands, samples, winners, applied = ([], [], []), [], [], []
    trace = hashlib.sha256()

    def frames(stream):
        for _ in range(case["expect"]["attempts"]):
            line = stream.readline(32769)
            require(0 < len(line) <= 32768, "missing or oversized frame")
            trace.update(line)
            yield line  # the distributed auditor validates this record before extraction
            extract(json.loads(line, object_pairs_hook=unique), commands, samples, winners, applied)
        require(not stream.read(1), "extra records")

    mirror = SummaryHash()
    with (folder / "trace.jsonl").open("rb") as f:
        findings = audit(case, frames(f), mirror)
        require(trace.hexdigest() == receipt["trace_sha256"] and mirror.digest.hexdigest() == summary,
                "trace or reconstructed summary mismatch")
        f.seek(0)
        reference = motion(case, f)
    for key, computed in (("observed", findings), ("motion_reference", reference)):
        require(json.dumps(receipt[key], sort_keys=True, allow_nan=False) ==
                json.dumps(computed, sort_keys=True, allow_nan=False), "receipt differs from replay")
    require(reference["compared"] == len(samples) == findings["attempts"] and
            reference["status"] == findings["status"], "incomplete motion check")
    require(all(e["kind"] != "station-cap" for e in case["events"]),
            "derating is outside this binary-loss diagnostic")
    losses = tuple(e for e in case["events"] if e["kind"] == "station-loss")
    require(records.validate_case(folder) == before, "record changed during analysis")
    return engine, Trace(commands, tuple(samples), tuple(winners), tuple(applied), losses)


def verified(root):
    before = records.validate_run(root, CASES)
    hashes = tools()
    engine = None
    for name in CASES:
        current, trace = read_case(root, name, hashes)
        require(engine is None or engine == current, "mixed engines")
        engine = current
        yield name, trace
    require(records.validate_run(root, CASES) == before and tools() == hashes,
            "record set or analysis tools changed")
