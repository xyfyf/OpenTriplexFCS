# SPDX-License-Identifier: GPL-3.0-or-later
"""Validate a distributed case against the local tools before instruction replay."""

import hashlib
import json
import re
import sys

from receiver_trace import SIM, HashedCSV, RECEIPT, audit, check, file_hash, lines, load, records, unique

sys.path.insert(0, str(SIM / "distributed"))
try:
    from run import REFERENCE, TOOLS
finally:
    del sys.path[0]


# Only these knobs leave the required local observations reconstructible.
FIELDS = {"schema", "id", "frames", "events", "expect", "descent", "gap_policy",
          "height_check", "rate_guard", "inertial_guard", "dual_window", "climb_feedforward",
          "thrust_tau_ms", "feedback_noise_n", "evidence_policy", "confirm_frames",
          "coast_ms", "coast_control", "rate_backup"}


def tool_hashes():
    # The receipt may only supply digests. Choose all local paths here.
    paths = {name: SIM / "distributed" / name for name in TOOLS}
    paths["simulation/records.py"] = SIM / "records.py"
    paths.update({"reference/" + n: REFERENCE / n for n in ("check.py", "dynamics.py")})
    return {name: file_hash(path) for name, path in paths.items()}


def source(folder, supported):
    before = records.validate_case(folder)
    with (folder / "scenario.json").open("rb") as stream:
        scenario = stream.read(131073)
    check(len(scenario) <= 131072, "oversized trace scenario")
    supplied = json.loads(scenario, object_pairs_hook=unique)
    check(type(supplied) is dict and set(supplied) <= FIELDS, "unsupported trace options")
    case = load(scenario)
    supported(case, folder.name)
    with (folder / "receipt.json").open("rb") as stream:
        raw = stream.read(1048577)
    check(len(raw) <= 1048576, "oversized trace receipt")
    receipt = json.loads(raw, object_pairs_hook=unique)
    check(receipt["schema"] == RECEIPT and receipt["layer"] == "host-process-sil"
          and receipt["passed"] is True and receipt["id"] == case["id"]
          and re.fullmatch("[0-9a-f]{64}", receipt["engine_sha256"]), "invalid trace receipt")
    check(receipt["tools_sha256"] == tool_hashes(), "distributed tool digest mismatch")
    hashes = {"scenario.json": hashlib.sha256(scenario).hexdigest(),
              "receipt.json": hashlib.sha256(raw).hexdigest(),
              "trace.jsonl": file_hash(folder / "trace.jsonl"),
              "summary.csv": file_hash(folder / "summary.csv")}
    for n, suffix in (("scenario", ".json"), ("trace", ".jsonl"), ("summary", ".csv")):
        check(hashes[n + suffix] == receipt[n + "_sha256"], "trace input digest mismatch")
    return before, case, receipt, hashes


def audited(folder, supported):
    before, case, receipt, hashes = source(folder, supported)
    count = case["expect"]["attempts"]
    path = folder / "trace.jsonl"
    mirror = HashedCSV()
    with path.open("rb") as stream:
        findings = audit(case, lines(stream, count), mirror)
    check(mirror.hash.hexdigest() == hashes["summary.csv"] and findings == receipt["observed"],
          "distributed audit mismatch")
    return before, case, hashes, count, path
