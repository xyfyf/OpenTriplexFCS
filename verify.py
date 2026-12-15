"""Read-only checks for the T6 V0.9 research archive. Python standard library only."""
import csv
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent
EVIDENCE = ROOT / "engineering" / "evidence"


def require(value, message):
    if not value:
        raise ValueError(str(message))


def table(path):
    with (ROOT / path).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def check_archive():
    folders = ("engineering/evidence", "engineering/config", "assurance/baseline",
               "bench/examples", "bench/templates", "bench/evidence")
    expected = {p.relative_to(ROOT).as_posix() for folder in folders
                for p in (ROOT / folder).rglob("*") if p.is_file() and "__pycache__" not in p.parts}
    expected.update({"bench/check.py", "DecisionSummary.csv", "assurance/sources.csv",
                     "assurance/gates.csv", "assurance/gates.zh-CN.csv",
                     "assurance/hil_cases.csv", "assurance/hil_cases.zh-CN.csv"})
    seen = set()
    for line in (ROOT / "EVIDENCE.sha256").read_text(encoding="utf8").splitlines():
        expected_hash, rel = line.split("  ", 1)
        path = (ROOT / rel).resolve()
        require(rel in expected and rel not in seen and path.is_relative_to(ROOT), rel)
        require(path.is_file() and digest(path) == expected_hash, rel)
        seen.add(rel)
    require(seen == expected, "Unlisted evidence: " + str(expected - seen))
    print(f"Evidence archive: {len(seen)} hashes verified.")


def check_docs():
    count = 0
    for path in ROOT.rglob("*.md"):
        if any(p in {".git", ".venv", "venv", "node_modules"} for p in path.relative_to(ROOT).parts):
            continue
        data = path.read_text(encoding="utf-8-sig")
        for label in re.findall(r"\]\(([^)]+)\)", data):
            if label.startswith(("https://", "http://")):
                continue
            file, _, anchor = label.partition("#")
            target = (path.parent / file).resolve() if file else path
            require(target.is_relative_to(ROOT) and target.exists(), (path.name, label))
            if anchor:
                require(f'id="{anchor}"' in target.read_text(encoding="utf-8-sig"), (path.name, anchor))
            count += 1
    for basename, keys in [("gates", ("id", "source_ids", "hazards", "status")),
                           ("hil_cases", ("id", "gate_ids", "hazards", "interfaces", "execution"))]:
        def identifiers(suffix):
            rows = table(f"assurance/{basename}{suffix}.csv")
            for row in rows:
                if "current_reference" in row:
                    require((ROOT / "assurance" / row["current_reference"]).is_file(), row["id"])
            return [tuple(r[k] for k in keys) for r in rows]
        require(identifiers("") == identifiers(".zh-CN"), basename + " translation mismatch")
    for name in ("Architecture", "Commercial-FCC", "Regional-Review"):
        def urls(suffix):
            text = (ROOT / "docs" / "references" / (name + suffix + ".md")).read_text(encoding="utf8")
            return re.findall(r"\]\((https?://[^\n]*?)\)", text)
        require(urls("") == urls(".zh-CN"), name + " reference mismatch")
    print(f"Documentation: {count} local links, translated matrices and report URL lists verified.")


def check_trials():
    require((ROOT / "DecisionSummary.csv").read_bytes() == (EVIDENCE / "decisions_summary.csv").read_bytes(),
            "Summary copy changed")
    rows = table(EVIDENCE / "decisions.csv")
    require(len(rows) == len({(r["event"], r["seed"], r["warmup_frames"]) for r in rows}) == 810, "Trial IDs")
    completed = [r for r in rows if r["decision"] == "0"]
    stopped = [r for r in rows if r["decision"] != "0"]
    require(len(completed) == 540 and all(r["frames_after_failure"] == "1000" and
            r["stop_absolute"] == "-1" for r in completed), "Completed trials")
    require(len(stopped) == 270 and all(r["stop_absolute"] == "60" and
            r["frames_after_failure"] == "60" for r in stopped), "Early stops")
    require(Counter(r["event"] for r in completed if float(r["peak_up_m"]) > .95)
            == {"common": 54, "bias_shared": 54, "press_common": 54}, "Shared bias counterexamples")
    require(Counter(r["decision"] for r in stopped) == {"1": 216, "2": 54}, "Quorum outcomes")
    require(len(table(EVIDENCE / "negative_tests.csv")) == 161, "Mutation count")
    replay = table(EVIDENCE / "target9.csv")
    require(len(replay) == 2 and {r["cpu"] for r in replay} == {"e500mc", "cortex_r5"} and
            all((r["evaluated"], r["committed"], r["terminal_status"]) == ("301", "300", "1")
                for r in replay), "CPU replay")
    summary = table("DecisionSummary.csv")
    require(len(summary) == 15, "Scenario count")
    return summary


def check_demos(summary):
    def load_page(name):
        page = (ROOT / name).read_text(encoding="utf8")
        data = json.JSONDecoder().raw_decode(page.split("const data=", 1)[1])[0]
        for event in data["stats"]:
            require(re.search(r"\b" + re.escape(event) + r"\s*:\s*\[", page), (name, event))
        return data

    data = load_page("Demo.html")
    require(data == load_page("Demo.zh-CN.html"), "Demo language mismatch")
    require(len(data["groups"]) == 8 and len(data["stats"]) == 13, "Demo groups")
    for name, values in data["stats"].items():
        require(values in summary and values["event"] == name, "Scenario " + name)
        rows = table(EVIDENCE / ("demo_" + name + ".csv"))
        points = [[0., 0.]] + [[int(r["frame"]) * .005, round(-float(r["down_m"]), 6)]
                              for r in rows if int(r["frame"]) % 4 == 0]
        require(data["lines"][name] == points, "Trace " + name)
    truth = table(EVIDENCE / "closed_loop.csv")
    require(len(truth) == 432, "Truth-input trial count")
    for index, group in enumerate(data["groups"]):
        rows = [r for r in truth if [int(r[n]) for n in ("profile", "cap_N", "delay_ms")] == group]
        cells = [[float(r["x"]), float(r["y"]), r["lost"], float(r["down_peak_m"]),
                  float(r["vdown_end_mps"]), int(r["unmet_frames"])] for r in rows]
        require(len(rows) == 54 and data["rows"][index] == cells, "Matrix " + str(index))
    require(data["cells"] == table("bench/evidence/valid/cells.csv"), "Bench cells")


def check_bench():
    base = ROOT / "bench"
    for group, code in [("valid", "QUALITY_OK"), ("stale", "AGE"), ("incomplete", "COVERAGE")]:
        folder = base / "evidence" / group
        audit = json.loads((folder / "audit.json").read_text(encoding="utf-8-sig"))
        result = "REVIEW_ONLY" if group == "valid" else "REJECT"
        require((audit["result"], audit["code"], audit["source"]) == (result, code, "synthetic"), group)
        require(audit["tool_sha256"] == digest(base / "check.py"), "Bench audit tool digest")
        for role, name in (("plan", "plan.json"), ("samples", group + ".csv")):
            entry = audit["inputs"][role]
            path = base / "examples" / name
            require(entry["file"] == name and entry["sha256"] == digest(path) and
                    entry["bytes"] == path.stat().st_size, name)
        for name, value in audit["outputs"].items():
            require(name in ("runs.csv", "cells.csv") and digest(folder / name) == value, name)



def check_runtime():
    rows = table("runtime/trace.csv")
    ids = {f"{k}-{i:02}" for k,n in (("SW",28),("HW",16),("SYS",9)) for i in range(1,n+1)}
    require(len(rows) == 53 and {r["id"] for r in rows} == ids, "Requirements IDs")
    require(all(r["status"] == "OPEN" for r in rows), "Unexpected claim of compliance")
    require(Counter(r["evidence_class"] for r in rows) ==
            {"PARTIAL_SIL":24,"RELATED_ONLY":18,"NO_IMPLEMENTATION":11}, "Research status")
    for r in rows:
        for column in ("source", "test"):
            if r[column]:
                for part in r[column].split("|"):
                    target = (ROOT / "runtime" / part.strip()).resolve()
                    require(target.is_relative_to(ROOT) and target.is_file(), (r["id"],part))
    config = json.loads((ROOT / "engineering/config/jas_reference.json").read_text(encoding="utf-8-sig"))
    layout = config["synthetic_only"]["feeds"]
    require(layout == [[0,1],[0,2],[0,3],[2,3],[1,3],[1,2]], "Supply topology")
    print("Runtime trace: 53 OPEN proposals, 24 partial SIL, 18 related and 11 unimplemented.")


def main():
    check_runtime()
    check_archive()
    check_docs()
    check_demos(check_trials())
    check_bench()
    print("Verified 810 trials, 162 bias cases, 432 chart cells, 13 paired traces and synthetic bench audits.")
    print("Research consistency only. No hardware or airworthiness approval.")


if __name__ == "__main__":
    main()
