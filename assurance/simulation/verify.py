# SPDX-License-Identifier: GPL-3.0-or-later
"""Check the six reviewed host scenarios without importing or running the producer."""

import argparse
import csv
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sys

import cutsets

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PUBLIC = ROOT / "simulation/scenarios"
CASE_HAZARDS = {
    "nominal": {"F04"},
    "both-paths-one-source": {"F04"},
    "combined-split": {"F04"},
    "low-altitude-station-loss": {"F01"},
    "reentry-second-fault": {"F03", "F04"},
    "veto-on-backup-path": {"F04"},
}
CASES = set(CASE_HAZARDS)
DOMAINS = "propulsion control navigation authority dependencies configuration crew".split()
NODES = range(10)
LANES = (1, 2, 4)
FIELDS = ("frame committed commit_count stage flight phase proposals permit_a permit_b ready "
          "no_pair split accepted lost vote selected").split()
FIELDS += [f"{key}{n}" for key in ("seen", "votes", "winner") for n in NODES]
FILES = {"scenario.json", "receipt.json", "trace.csv", "stderr.txt"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(data):
    return sha256(data).hexdigest()


def table(path, key, expected):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream, strict=True)
        names = reader.fieldnames
        require(names and key in names and len(names) == len(set(names)), f"{path.name} header")
        rows = list(reader)
    require(all(None not in row and None not in row.values() for row in rows), f"{path.name} fields")
    result = {row[key]: row for row in rows}
    require(len(rows) == len(result) and result.keys() == expected, f"{path.name} identifiers")
    return result


def numbered(prefix, count):
    return {f"{prefix}{i:02d}" for i in range(1, count + 1)}


def registers(root=ROOT, here=HERE):
    assurance = root / "assurance"
    parents = table(root / "runtime/trace.csv", "id",
                    numbered("HW-", 16) | numbered("SW-", 28) | numbered("SYS-", 9))
    gates = table(assurance / "gates.csv", "id", numbered("A", 12))
    plans = table(assurance / "hil_cases.csv", "id", numbered("H", 13))
    links = table(here / "allocation.csv", "hazard", numbered("F", 7))
    require(all(row["status"] == "OPEN" for group in (parents, gates, links)
                for row in group.values()), "review changed an OPEN status")
    require(all(row["execution"] == "NOT_RUN" for row in plans.values()), "physical plan status")
    basis = (assurance / "Basis.md").read_text(encoding="utf-8-sig")
    require(set(re.findall(r"^\| (F\d\d) \|", basis, re.M)) == links.keys(), "hazard identifiers")
    covered = set()
    for index, domain in enumerate(DOMAINS, 1):
        key = f"F{index:02d}"
        row = links[key]
        require(row["domain"] == domain, f"{key} domain")
        for field, group in (("gates", gates), ("plans", plans)):
            refs = {ref for ref, item in group.items() if key in item["hazards"].split()}
            require(sorted(row[field].split()) == sorted(refs), f"{key} {field}")
        refs = row["parents"].split()
        require(refs and len(set(refs)) == len(refs) and set(refs) <= parents.keys(), f"{key} parents")
        covered.update(refs)
        cases = [] if row["cases"] == "-" else row["cases"].split()
        expected = [name for name, hazards in CASE_HAZARDS.items() if key in hazards]
        require(sorted(cases) == sorted(expected), f"{key} cases")
    require(covered == parents.keys(), "incomplete review allocation")
    return table(here / "cases.csv", "id", CASES)


def unique(pairs):
    result = dict(pairs)
    require(len(result) == len(pairs), "duplicate JSON key")
    return result


def command(scenario):
    args = [str(scenario["frames"])]
    for e in scenario["events"]:
        args.extend([e["kind"], str(e["start"]), str(e["end"]), str(e.get("lanes", e.get("stations"))),
                     "1" if e.get("path") == "b" else "0", str(e.get("receiver", 0))])
    return args


def mask(events, kind, path=None, node=None):
    bits = 0
    for e in events:
        if e["kind"] == kind and e.get("path") == path and e.get("receiver") == node:
            bits |= e["lanes"]
    return bits


def check_trace(raw, case, scenario):
    """Projection for the reviewed short cases with mutually compatible offers."""
    commits = int(case["commits"])
    attempts = commits + (case["stage"] != "OK")
    lines = raw.decode("ascii").replace("\r\n", "\n").split("\n")
    require(lines[0] == ",".join(FIELDS), "receiver trace schema")
    require(lines[-1] == "" and len(lines) == attempts + 2, "attempt count or incomplete trace")
    checkpoints = {p["frame"]: p["equals"] for p in scenario["expect"]["checkpoints"]}
    allowed_at = {bit: 0 for bit in LANES}
    locked = 0
    for k, line in enumerate(lines[1:-1]):
        cells = line.split(",")
        require(len(cells) == len(FIELDS), f"frame {k} width")
        row = dict(zip(FIELDS, cells))
        active = [e for e in scenario["events"] if e["start"] <= k < e["end"]]
        locked |= mask(active, "monitor-veto")
        missed = mask(active, "imu-drop")
        for bit in LANES:
            if bit & missed:
                allowed_at[bit] = k + 20
        # NO_EXIT is a retained adverse observation, before any network exchange.
        stopped = case["stage"] == "FLIGHT" and k == commits
        offers = 0 if stopped else sum(bit for bit in LANES if k >= allowed_at[bit])
        grants = offers & ~locked
        expected = dict(frame=k, phase="hover" if k < 400 else "climb",
                        proposals=offers, permit_a=grants, permit_b=grants)
        copies = ready = missing = split = 0
        first = None
        for node in NODES:
            seen = 0
            for path in ("a", "b"):
                removed = mask(active, "path-drop", path) | mask(active, "receiver-cut", path, node)
                received = grants & ~removed
                copies += received.bit_count()
                seen |= received
            votes, winner = 0, 3
            if seen.bit_count() >= 2:
                ready |= 1 << node
                votes = seen
                if first is None:
                    first = seen
                elif seen != first:
                    split |= 1 << node
                if votes == 7:
                    # No command vectors are exported to recompute the three-way medoid.
                    require(row["winner0"] in {"0", "1", "2"}, f"frame {k} winner")
                    winner = int(row["winner0"])
                else:
                    winner = (votes & -votes).bit_length() - 1
            elif not stopped:
                missing |= 1 << node
            expected[f"seen{node}"] = seen
            expected[f"votes{node}"] = votes
            expected[f"winner{node}"] = winner
        if stopped:
            stage, flight = "FLIGHT", "NO_EXIT"
        elif missing or split:
            stage, flight = ("NO_PAIR" if missing else "SPLIT"), "DELIVERY"
        else:
            stage = flight = "OK"
        committed = int(stage == "OK")
        expected.update(ready=ready, no_pair=missing, split=split, accepted=copies,
                        lost=2 * len(NODES) * grants.bit_count() - copies, stage=stage, flight=flight,
                        committed=committed, commit_count=k + committed,
                        vote=expected["votes0"] if committed else 0,
                        selected=expected["winner0"] if committed else 3)
        require(committed == (k < commits), f"frame {k} unexpected refusal boundary")
        for field, value in expected.items():
            require(row[field] == str(value), f"frame {k} {field}")
        for field, value in checkpoints.pop(k, {}).items():
            require(row[field] == str(value), f"frame {k} checkpoint {field}")
        # A single surviving pair also quarantines an otherwise eligible non-voter.
        for bit in LANES:
            if committed and offers & bit and not expected["vote"] & bit:
                allowed_at[bit] = k + 20
    require(not checkpoints, "unreached checkpoints")
    require((stage, flight) == (case["stage"], case["flight"]), "unexpected terminal result")
    return dict(attempted=attempts, commits=commits, stage=stage, flight=flight)


def check_case(case, files, engine):
    name = case["id"]
    require(files.keys() == FILES, "incomplete evidence bundle")
    require(not files["stderr.txt"], "unexpected simulator diagnostics")
    source = (PUBLIC / (name + ".json")).read_bytes()
    require(files["scenario.json"] == source, "scenario copy")
    require(digest(source) == case["scenario_sha256"], "reviewed scenario hash")
    scenario = json.loads(source, object_pairs_hook=unique)
    require(scenario["schema"] == "opentriplex-scenario-1" and scenario["id"] == name and
            str(scenario["frames"]) == case["frames"] and
            all(str(scenario["expect"][k]) == case[k] for k in ("commits", "stage", "flight")),
            "reviewed expectations")
    raw = files["trace.csv"]
    observed = check_trace(raw, case, scenario)
    lf = digest(raw.replace(b"\r\n", b"\n"))
    require(lf == case["trace_lf_sha256"], "reviewed LF trace hash")
    receipt = json.loads(files["receipt.json"].decode("utf-8"), object_pairs_hook=unique)
    expected = dict(id=name, layer="host-sil", trace_schema="opentriplex-receiver-trace-1",
                    argv=command(scenario), passed=True, exit_code=0 if observed["stage"] == "OK" else 3,
                    observed=observed, engine_sha256=engine, scenario_sha256=digest(source),
                    trace_sha256=digest(raw), trace_lf_sha256=lf)
    require(isinstance(receipt, dict) and receipt.keys() == expected.keys(), "receipt schema")
    for key, value in expected.items():
        # Python equality alone treats True, 1 and 1.0 as interchangeable.
        require(json.dumps(receipt[key], sort_keys=True, allow_nan=False) == json.dumps(value, sort_keys=True),
                f"receipt {key}")
    return observed


def load_files(folder):
    require(folder.is_dir() and not folder.is_symlink(), "missing case directory")
    require({p.name for p in folder.iterdir()} == FILES, "unexpected case files")
    require(all((folder / f).is_file() and not (folder / f).is_symlink() for f in FILES),
            "expected regular evidence files")
    return {f: (folder / f).read_bytes() for f in FILES}


def engine_hash(build):
    binary = build / ("triplex_scenario.exe" if os.name == "nt" else "triplex_scenario")
    require(binary.is_file(), "missing scenario executable")
    return digest(binary.read_bytes())


def review(build, run):
    cases = registers()
    engine = engine_hash(build)
    require(run.is_dir() and {p.name for p in run.iterdir()} == CASES, "expected six case directories")
    trees = cutsets.verify()
    print("Minimal cuts", {name: len(terms) for name, terms in trees.items()})
    for name, case in cases.items():
        try:
            result = check_case(case, load_files(run / name), engine)
        except ValueError as error:
            raise ValueError(f"{name} {error}") from error
        print(name, f"{result['commits']}/{result['attempted']}", result["stage"], result["flight"])
    print("Host evidence consistent. 53 requirements and 12 gates OPEN. 13 trials NOT_RUN.")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path, help="CMake build used for this run")
    parser.add_argument("--run", required=True, type=Path, help="six public scenario output directories")
    return parser.parse_args()


if __name__ == "__main__":
    args = arguments()
    try:
        review(args.build, args.run)
    except (ValueError, OSError, KeyError, csv.Error) as exc:
        print("FAIL", type(exc).__name__ if isinstance(exc, OSError) else exc, file=sys.stderr)
        sys.exit(1)
