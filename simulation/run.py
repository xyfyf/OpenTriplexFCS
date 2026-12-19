# SPDX-License-Identifier: GPL-3.0-or-later
"""Run public synthetic fault scenarios and independently audit receiver traces."""

import argparse
import csv
from dataclasses import dataclass
import hashlib
import io
import json
import os
from pathlib import Path
import re
import subprocess
import sys

HERE = Path(__file__).resolve().parent
SCHEMA = "opentriplex-scenario-1"
TRACE_SCHEMA = "opentriplex-receiver-trace-1"
FRAMES = 27600
EVENTS = 128
LANES = 7
ENDPOINTS = 10
ALL_ENDS = (1 << ENDPOINTS) - 1
STAGES = {"OK", "FLIGHT", "NO_PAIR", "SPLIT", "CHECKBACK", "ENCODING"}
FLIGHT = set("OK INPUT SEQUENCE SENSORS VERTICAL AIRDATA CONTROL QUORUM EFFECTOR POWER "
             "LIMIT NUMERIC ENVELOPE ENERGY NO_EXIT DELIVERY".split())
PHASES = set("hover climb level outbound cruise inbound stabilize descent final abort forward fixed retain".split())
KINDS = {"imu-drop", "path-drop", "receiver-cut", "monitor-veto", "station-loss"}
FIXED_FIELDS = ("frame", "committed", "commit_count", "stage", "flight", "phase", "proposals",
                "permit_a", "permit_b", "ready", "no_pair", "split", "accepted", "lost",
                "vote", "selected")
TRACE_FIELDS = FIXED_FIELDS + tuple(f"{kind}{i}" for kind in ("seen", "votes", "winner")
                                   for i in range(ENDPOINTS))
TEXT_FIELDS = {"stage", "flight", "phase"}
DECIMAL = re.compile(r"0|[1-9][0-9]{0,4}")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def object_pairs(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def keys(value, required, label):
    require(isinstance(value, dict) and set(value) == set(required),
            f"{label} must contain exactly {', '.join(required)}")


def integer(value, low, high, label):
    require(type(value) is int and low <= value <= high, f"{label} must be an integer in [{low}, {high}]")
    return value


def valid_result(committed, stage, flight):
    if committed:
        return stage == flight == "OK"
    if stage == "FLIGHT":
        return flight in FLIGHT - {"OK", "DELIVERY"}
    return stage in STAGES - {"OK", "FLIGHT"} and flight == "DELIVERY"


@dataclass(frozen=True)
class Event:
    kind: str
    start: int
    end: int
    mask: int
    path: int = 0
    receiver: int = 0

    def argv(self):
        return [self.kind, *map(str, (self.start, self.end, self.mask, self.path, self.receiver))]


def parse_event(value, frames):
    require(isinstance(value, dict) and isinstance(value.get("kind"), str) and value["kind"] in KINDS,
            "unknown event kind")
    kind = value["kind"]
    mask_key = "stations" if kind == "station-loss" else "lanes"
    uses_path = kind in {"path-drop", "receiver-cut"}
    uses_receiver = kind == "receiver-cut"
    fields = ["kind", "start", "end", mask_key]
    if uses_path:
        fields.append("path")
    if uses_receiver:
        fields.append("receiver")
    keys(value, fields, kind)
    start = integer(value["start"], 0, frames - 1, "start")
    end = integer(value["end"], start + 1, frames, "end")
    mask = integer(value[mask_key], 1, 63 if mask_key == "stations" else LANES, mask_key)
    path = value["path"] if uses_path else "a"
    require(path in ("a", "b"), "path must be a or b")
    receiver = integer(value["receiver"], 0, ENDPOINTS - 1, "receiver") if uses_receiver else 0
    return Event(kind, start, end, mask, int(path == "b"), receiver)


@dataclass(frozen=True)
class Scenario:
    name: str
    frames: int
    events: tuple
    expected: dict
    raw: bytes

    def argv(self):
        return [str(self.frames), *(arg for event in self.events for arg in event.argv())]


def load_scenario(path):
    limit = 128 * 1024
    with path.open("rb") as stream:
        raw = stream.read(limit + 1)
    require(len(raw) <= limit, "scenario exceeds 128 KiB")
    root = json.loads(raw.decode("utf-8"), object_pairs_hook=object_pairs)
    keys(root, ("schema", "id", "frames", "events", "expect"), "scenario")
    require(root["schema"] == SCHEMA, "unsupported scenario schema")
    name = root["id"]
    require(isinstance(name, str) and re.fullmatch(r"[a-z0-9][a-z0-9-]{0,47}", name),
            "scenario id must be 1–48 lowercase letters, digits or hyphens, beginning with a letter or digit")
    require(not re.fullmatch(r"(?:con|prn|aux|nul|com[1-9]|lpt[1-9])", name),
            "scenario id is a reserved Windows device name")
    frames = integer(root["frames"], 1, FRAMES, "frames")
    require(isinstance(root["events"], list) and len(root["events"]) <= EVENTS, "invalid events list")
    events = tuple(parse_event(v, frames) for v in root["events"])

    expected = root["expect"]
    keys(expected, ("commits", "stage", "flight", "checkpoints"), "expect")
    commits = integer(expected["commits"], 0, frames, "expected commits")
    stage, flight = expected["stage"], expected["flight"]
    require(isinstance(stage, str) and stage in STAGES and isinstance(flight, str) and flight in FLIGHT,
            "unknown expected stage or flight result")
    require(valid_result(commits == frames, stage, flight), "inconsistent expected result")
    checkpoints = expected["checkpoints"]
    require(isinstance(checkpoints, list) and len(checkpoints) <= EVENTS, "invalid checkpoints list")
    seen = set()
    for point in checkpoints:
        keys(point, ("frame", "equals"), "checkpoint")
        frame = integer(point["frame"], 0, min(commits, frames - 1), "checkpoint frame")
        require(frame not in seen, f"duplicate checkpoint at frame {frame}")
        seen.add(frame)
        fields = point["equals"]
        require(isinstance(fields, dict) and fields and set(fields) <= set(TRACE_FIELDS) - {"frame"},
                "checkpoint fields must be named columns of the trace")
        for field, value in fields.items():
            if field in TEXT_FIELDS:
                require(isinstance(value, str) and re.fullmatch(r"[A-Za-z_]+", value),
                        f"invalid checkpoint value for {field}")
            else:
                integer(value, 0, FRAMES, f"checkpoint {field}")
    return Scenario(name, frames, events, expected, raw)


def topology(events, frame):
    """Derive the configured network drops without calling the C++ transport."""
    paths = [0, 0]
    cuts = [[0, 0] for _ in range(ENDPOINTS)]
    veto = imu_drop = 0
    for e in events:
        if not e.start <= frame < e.end:
            continue
        if e.kind == "path-drop":
            paths[e.path] |= e.mask
        elif e.kind == "receiver-cut":
            cuts[e.receiver][e.path] |= e.mask
        elif e.kind == "monitor-veto":
            veto |= e.mask
        elif e.kind == "imu-drop":
            imu_drop |= e.mask
    return paths, cuts, veto, imu_drop


def audit_receivers(values, events):
    frame = values["frame"]
    paths, cuts, veto, imu_drop = topology(events, frame)
    grants = [values["permit_a"], values["permit_b"]]
    proposals = integer(values["proposals"], 0, LANES, f"frame {frame} proposals")
    require(not (proposals & imu_drop), f"frame {frame}: proposal from a lane with a dropped IMU read")
    for grant in grants:
        require(0 <= grant <= LANES and not (grant & (~proposals | veto)),
                f"frame {frame}: source granted outside proposals or under veto")

    # These fault kinds can suppress copies, but cannot alter their contents.
    # The same visible sources must therefore give the same decision, even a refusal.
    decisions = {}
    first = None
    visible_split = 0
    ready = 0
    accepted = 0
    for node, cut in enumerate(cuts):
        arrived = [grants[path] & ~(paths[path] | cut[path]) for path in range(2)]
        accepted += sum(mask.bit_count() for mask in arrived)
        observed = values[f"seen{node}"]
        votes, selected = values[f"votes{node}"], values[f"winner{node}"]
        require(observed == (arrived[0] | arrived[1]), f"frame {frame}: receiver {node} source mask")
        if votes:
            require(0 <= votes <= LANES and votes.bit_count() >= 2 and not (votes & ~observed)
                    and 0 <= selected < 3 and votes & (1 << selected),
                    f"frame {frame}: receiver {node} invalid ballot")
            # With exactly two sources, m11_pick selects the lower lane in the sole pair.
            if observed.bit_count() == 2:
                require((1 << selected) == (observed & -observed),
                        f"frame {frame}: receiver {node} wrong winner for sole pair")
            ready |= 1 << node
            decision = (observed, votes, selected)
            if first is None:
                first = decision
            elif decision != first:
                visible_split |= 1 << node
        else:
            require(selected == 3, f"frame {frame}: receiver {node} selected without a vote")
        require(decisions.setdefault(observed, (votes, selected)) == (votes, selected),
                f"frame {frame}: invalid endpoint status for identical sources")
    require(values["accepted"] == accepted and
            values["lost"] == ENDPOINTS * sum(g.bit_count() for g in grants) - accepted,
            f"frame {frame}: packet accounting")
    no_pair, split = values["no_pair"], values["split"]
    require(values["ready"] == ready and (ready | no_pair) in (0, ALL_ENDS)
            and (not proposals or (ready | no_pair) == ALL_ENDS)
            and not (ready & no_pair) and split == visible_split,
            f"frame {frame}: invalid endpoint status masks")
    # A missing pair takes precedence over a simultaneous disagreement.
    require((values["stage"] == "NO_PAIR") == bool(no_pair)
            and (values["stage"] == "SPLIT") == bool(split and not no_pair),
            f"frame {frame}: refusal stage disagrees with endpoint status")
    if values["committed"]:
        require(ready == ALL_ENDS and first[1:] == (values["vote"], values["selected"]),
                f"frame {frame}: commit without consistent receiver decisions")
    else:
        require((values["vote"], values["selected"]) == (0, 3),
                f"frame {frame}: refused frame has a published decision")


def audit(data, returncode, scenario):
    reader = csv.reader(io.StringIO(data.decode("ascii"), newline=""), strict=True)
    require(next(reader, None) == list(TRACE_FIELDS), "unexpected receiver trace schema")
    checkpoints = {p["frame"]: p["equals"] for p in scenario.expected["checkpoints"]}
    commits = 0
    last = None
    for frame, record in enumerate(reader):
        require(frame < scenario.frames and (last is None or last["committed"]),
                "extra frame after requested limit or refusal")
        require(len(record) == len(TRACE_FIELDS), "incomplete trace row")
        row = dict(zip(TRACE_FIELDS, record))
        for field, value in row.items():
            if field not in TEXT_FIELDS:
                require(DECIMAL.fullmatch(value), f"frame {frame}: invalid decimal in {field}")
                row[field] = int(value)
        require(row["phase"] in PHASES, f"frame {frame}: unknown flight phase")
        require(row["frame"] == frame, f"expected contiguous frame {frame}")
        committed = integer(row["committed"], 0, 1, "committed")
        commits += committed
        require(row["commit_count"] == commits and valid_result(committed, row["stage"], row["flight"]),
                f"frame {frame}: inconsistent commit or result")
        audit_receivers(row, scenario.events)
        for field, expected in checkpoints.pop(frame, {}).items():
            require(row[field] == expected, f"frame {frame}: {field}={row[field]}, expected {expected}")
        last = row
    require(last is not None, "empty trace")
    require(not checkpoints, f"checkpoints not reached: {sorted(checkpoints)}")
    require(returncode == (0 if last["committed"] else 3), "process status disagrees with trace")
    got = (commits, last["stage"], last["flight"])
    want = tuple(scenario.expected[k] for k in ("commits", "stage", "flight"))
    require(got == want, f"observed {got}, expected {want}")
    return {"attempted": last["frame"] + 1, "commits": commits, "stage": got[1], "flight": got[2]}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def run_scenario(binary, binary_hash, destination, scenario):
    folder = destination / scenario.name
    folder.mkdir()
    (folder / "scenario.json").write_bytes(scenario.raw)
    receipt = {"id": scenario.name, "scenario_sha256": digest(scenario.raw), "engine_sha256": binary_hash,
               "trace_schema": TRACE_SCHEMA, "layer": "host-sil", "argv": scenario.argv()}
    stdout = stderr = b""
    try:
        proc = subprocess.run([binary, *scenario.argv()], capture_output=True, timeout=180, check=False)
        stdout, stderr = proc.stdout, proc.stderr
        receipt["exit_code"] = proc.returncode
        receipt["observed"] = audit(stdout, proc.returncode, scenario)
        receipt["passed"] = True
    except subprocess.TimeoutExpired as error:
        stdout, stderr = error.output or b"", error.stderr or b""
        receipt.update(passed=False, error="simulation exceeded the host process timeout")
    except OSError as error:
        # OSError text can include the user's absolute executable path.
        receipt.update(passed=False, error=f"simulation process error (errno {error.errno})")
    except (ValueError, csv.Error) as error:
        receipt.update(passed=False, error=str(error))
    receipt["trace_sha256"] = digest(stdout)
    receipt["trace_lf_sha256"] = digest(stdout.replace(b"\r\n", b"\n"))
    (folder / "trace.csv").write_bytes(stdout)
    (folder / "stderr.txt").write_bytes(stderr)
    with (folder / "receipt.json").open("w", encoding="utf-8", newline="\n") as f:
        json.dump(receipt, f, indent=2, ensure_ascii=False)
        f.write("\n")
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path, help="CMake build directory")
    parser.add_argument("--out", required=True, type=Path, help="new directory for trace and receipt files")
    parser.add_argument("--case", action="append", type=Path, help="JSON file; repeat to select multiple cases")
    opts = parser.parse_args()
    try:
        binary = opts.build.resolve() / ("triplex_scenario.exe" if os.name == "nt" else "triplex_scenario")
        require(binary.is_file(), f"build the triplex_scenario target first: {binary}")
        binary_hash = digest(binary.read_bytes())
        paths = opts.case if opts.case else sorted((HERE / "scenarios").glob("*.json"))
        require(bool(paths), "no scenarios selected")
        scenarios = [load_scenario(path) for path in paths]
        require(len({s.name for s in scenarios}) == len(scenarios), "duplicate scenario id")
        opts.out.mkdir(parents=True, exist_ok=False)
        results = [run_scenario(binary, binary_hash, opts.out, s) for s in scenarios]
        for result in results:
            print(result["id"], "PASS" if result["passed"] else "FAIL", result.get("observed", result.get("error")))
        return 0 if all(r["passed"] for r in results) else 1
    except (OSError, ValueError) as error:
        print(error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
