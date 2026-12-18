# SPDX-License-Identifier: GPL-3.0-or-later
"""Read a bounded distributed run. No path or executable comes from its receipt."""

import base64
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
import struct
import sys

from receiver_cases import COPY, Frame

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM / "distributed"))
try:
    from audit import audit
    from profile13 import load, unique
    from run import HashedCSV, RECEIPT, file_hash, records
finally:
    del sys.path[0]


class TraceError(Exception):
    pass


def check(ok, reason):
    if not ok:
        raise TraceError(reason)


def source(folder):
    before = records.validate_case(folder)
    case = load((folder / "scenario.json").read_bytes())
    check(case["id"] == folder.name and case.get("descent") == "endpoint"
          and case["gap_policy"] == "strict" and "latch_us" not in case
          and all(e["kind"] in ("station-loss", "restart") for e in case["events"]),
          "unsupported trace directory, descent policy or event")
    raw = (folder / "receipt.json").read_bytes()
    receipt = json.loads(raw, object_pairs_hook=unique)
    check(receipt["schema"] == RECEIPT and receipt["layer"] == "host-process-sil"
          and receipt["passed"] is True and receipt["id"] == case["id"]
          and re.fullmatch("[0-9a-f]{64}", receipt["engine_sha256"]), "invalid trace receipt")
    hashes = {name: file_hash(folder / name) for name in ("scenario.json", "trace.jsonl", "summary.csv")}
    hashes["receipt.json"] = hashlib.sha256(raw).hexdigest()
    for field, name in (("scenario", "scenario.json"), ("trace", "trace.jsonl"), ("summary", "summary.csv")):
        check(receipt[field + "_sha256"] == hashes[name], "distributed file digest mismatch")
    for name in ("audit.py", "ballot.py", "profile13.py", "descent_check.py", "rate_check.py",
                 "simulation/records.py"):
        local = SIM / "records.py" if name == "simulation/records.py" else SIM / "distributed" / name
        check(receipt["tools_sha256"].get(name) == file_hash(local), "distributed verifier digest mismatch")
    return before, case, receipt, hashes


def lines(stream, count):
    for _ in range(count):
        line = stream.readline(32769)
        check(0 < len(line) <= 32768, "missing or oversized trace frame")
        yield line
    check(not stream.read(1), "unexpected trailing trace data")


def batch(k, wires):
    # Supported runs have no drop, drift, delay or early latch. All endpoints
    # receive the same copies at release + 100 and + 200 microseconds.
    packets = [base64.b64decode(w, validate=True) for w in wires]
    check(len(packets) == 3 and all(len(p) in (0, 544) for p in packets), "invalid OT12 pair")
    return b"".join(COPY.pack(i, path, k * 5000 + 3300 + path * 100, p[path*272:(path+1)*272])
                    for path in range(2) for i, p in enumerate(packets) if p)


def replay_trace(folder, new_receiver):
    before, case, receipt, hashes = source(folder)
    count = case["expect"]["attempts"]
    path = folder / "trace.jsonl"
    mirror = HashedCSV()
    with path.open("rb") as stream:
        findings = audit(case, lines(stream, count), mirror)
    check(mirror.hash.hexdigest() == hashes["summary.csv"] and findings == receipt["observed"],
          "distributed audit mismatch")
    receivers = [new_receiver() for _ in range(10)]
    calls = Counter()
    trace = hashlib.sha256()
    clips = 0
    with path.open("rb") as stream:
        for k, line in enumerate(lines(stream, count)):
            trace.update(line)
            row = json.loads(line, object_pairs_hook=unique)
            data = batch(k, row["wire"])
            for i, cpu in enumerate(receivers):
                # The independent audit has already reconstructed all 15 fields.
                frame = Frame(k, data, tuple(row["end"][i]))
                d = cpu.decide(frame, i, True, "strict")
                calls.update(d["calls"])
                if i < 6 and d["selected"] < 3:
                    pair = base64.b64decode(row["wire"][d["selected"]], validate=True)
                    request = struct.unpack_from(">d", pair, 140 + i * 8)[0]
                    clips += request != d["primary"]
    check(trace.hexdigest() == hashes["trace.jsonl"] and records.validate_case(folder) == before,
          "trace changed during replay")
    return dict(id=case["id"], frames=count, endpoints=10, calls=dict(calls), limited_commands=clips,
                max_thrust_step_n=findings["max_thrust_step_n"], input_sha256=hashes)
