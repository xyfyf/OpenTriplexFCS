"""T6 bench archive checker. Local files in, quality review only. Python 3.12."""
import argparse
import csv
from datetime import datetime, timedelta, timezone
from decimal import Decimal, InvalidOperation, getcontext
from hashlib import sha256
import io
import json
from pathlib import Path
import re
import sys

VERSION = "T6-BENCH-0.9.0"
FIELDS = ("source plan_id article_id run_id start_utc cell winding "
          "sample_us received_us bus_V current_A soc_pct ambient_C winding_C "
          "rpm thrust_N reaction_Nm quality").split()
METRICS = FIELDS[9:17]
RANGES = dict(zip(METRICS, [(0, 10000), (0, 100000), (0, 100), (-100, 150),
                            (-100, 500), (0, 1000000), (0, 1000000), (-1000000, 1000000)]))
CELL_FIELDS = ["id", "winding", "ranges"]
PLAN_FIELDS = ("schema source plan_id article_id instrument_id calibration_id "
               "calibration_sha256 calibrated_utc expires_utc uncertainty_N "
               "min_runs min_duration_us max_gap_us max_age_us cells").split()
RUN_FIELDS = ("source plan_id run_id cell start_utc first_row last_row samples duration_us "
              "max_gap_us max_age_us min_thrust_N min_sample_row max_power_W "
              "min_reaction_Nm max_reaction_Nm waveform_sha256").split()
CELL_OUT = ("source plan_id cell winding runs min_duration_us observed_min_N "
            "uncertainty_N screened_N limiting_run limiting_row observed_peak_power_W").split()
getcontext().prec = 40
D = Decimal


class Reject(ValueError):
    def __init__(self, code, text):
        self.code = code
        super().__init__(text)


def require(test, code, text):
    if not test:
        raise Reject(code, text)


def digest(data):
    return sha256(data).hexdigest()


def identifier(s, where):
    require(isinstance(s, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", s)
            and s.upper() not in {"TBD", "UNKNOWN", "PENDING"},
            "ID", f"{where} requires a valid identifier")


def stamp(s, where):
    require(isinstance(s, str) and re.fullmatch(r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}Z", s),
            "UTC", f"{where} must be a UTC timestamp with whole seconds")
    try:
        return datetime.strptime(s, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except ValueError as ex:
        raise Reject("UTC", f"{where} contains an invalid date") from ex


def number(s, where):
    # <= 15 significant decimal places overall keeps all products exact with precision 40.
    require(isinstance(s, (str, int, Decimal)) and
            re.fullmatch(r"-?[0-9]{1,9}(?:\.[0-9]{1,6})?", str(s)),
            "NUMERIC", f"{where} must be a finite decimal with at most 9 integer and 6 fractional digits")
    return D(str(s))


def micros(s, where):
    require(re.fullmatch(r"[0-9]{1,12}", s), "TIME", f"{where} must be a nonnegative integer in microseconds")
    return int(s)


def strict_json(items):
    obj = {}
    for key, val in items:
        require(key not in obj, "JSON_DUPLICATE", f"Duplicate plan key {key}")
        obj[key] = val
    return obj


def decode_plan(data, source, cert):
    p = json.loads(data.decode("utf-8-sig"), parse_float=D, object_pairs_hook=strict_json)
    require(isinstance(p, dict) and set(p) == set(PLAN_FIELDS) and p["schema"] == VERSION,
            "PLAN", "Plan version or fields do not match the schema")
    require(source in ("synthetic", "measured") and p["source"] == source,
            "SOURCE", "The source type in the command differs from the plan")
    for key in ["plan_id", "article_id", "instrument_id", "calibration_id"]:
        identifier(p[key], key)
    if source == "measured":
        require(cert and p["calibration_sha256"] == digest(cert),
                "CERT", "Measured data require a calibration file that matches the digest in the plan")
        require(not any(p[k].upper().startswith("SYN-") for k in PLAN_FIELDS[2:6]),
                "SOURCE", "SYN- identifiers cannot be used for measured data")
    else:
        require(cert is None and p["calibration_sha256"] is None,
                "CERT", "Do not attach a calibration certificate to synthetic data")
    start = stamp(p["calibrated_utc"], "calibrated_utc")
    expiry = stamp(p["expires_utc"], "expires_utc")
    require(start < expiry, "CAL_INTERVAL", "Invalid calibration interval")
    for key in ("min_runs", "min_duration_us", "max_gap_us", "max_age_us"):
        require(type(p[key]) is int and 1 <= p[key] <= 999999999999, "PLAN", f"{key} must be a positive integer")
    require(p["min_runs"] >= 2 and p["min_duration_us"] >= p["max_gap_us"],
            "PLAN", "At least two runs per cell and a duration of at least one sampling interval are required")
    unc = number(p["uncertainty_N"], "uncertainty_N")
    require(0 < unc < 1000000, "PLAN", "Provide a valid absolute thrust measurement uncertainty")
    require(isinstance(p["cells"], list) and p["cells"], "PLAN", "No test cells were specified in the plan")
    cells = {}
    for c in p["cells"]:
        require(isinstance(c, dict) and set(c) == set(CELL_FIELDS), "PLAN", "Unexpected test cell fields")
        identifier(c["id"], "cell.id")
        require(c["id"] not in cells and c["winding"] in ("dual", "single_A", "single_B"),
                "PLAN", "Duplicate cell ID or invalid winding mode")
        ranges = c["ranges"]
        require(isinstance(ranges, dict) and set(ranges) == set(METRICS),
                "PLAN", "Each test cell requires ranges and units for all physical quantities")
        for field, (low, high) in RANGES.items():
            pair = ranges[field]
            require(isinstance(pair, list) and len(pair) == 2, "PLAN", f"{field} is missing a range")
            a, b = (number(n, field) for n in pair)
            require(low <= a < b <= high, "PLAN", f"Invalid {field} range or suspected unit mismatch")
            ranges[field] = (a, b)
        cells[c["id"]] = c
    return p, cells, start, expiry, unc


def check_rows(data, p, cells, calibrated, expires):
    """Stop on first defect, never retain partial statistics for a failed batch."""
    stream = io.StringIO(data.decode("utf-8-sig"), newline="")
    rows = csv.reader(stream, strict=True)
    require(next(rows, []) == FIELDS and rows.line_num == 1, "HEADER",
            "Column names, units or order differ from the template")
    completed, ids, waveforms = [], set(), set()
    prev_run_end = None
    active = None

    def finish():
        nonlocal prev_run_end
        dur = run["duration_us"]
        rid = run["run_id"]
        require(dur >= p["min_duration_us"], "DURATION", f"{rid} does not meet the minimum duration")
        sig = wave.hexdigest()
        require(sig not in waveforms, "DUPLICATE", f"{rid} duplicates the observation sequence of another run")
        waveforms.add(sig)
        run["waveform_sha256"] = sig
        prev_run_end = t0 + timedelta(microseconds=last_arrival)
        completed.append(run)

    for n, row in enumerate(rows, start=2):
        tag = f"CSV line {n}"
        require(len(row) == len(FIELDS) and rows.line_num == n, "SHAPE", f"{tag} has an invalid field count or line break")
        r = dict(zip(FIELDS, row))
        for key in ("source", "plan_id", "article_id"):
            require(r[key] == p[key], "SOURCE", f"{tag} field {key} differs from the plan")
        require(r["quality"] == "OK", "QUALITY", f"{tag} lacks the OK flag from the source device")
        cell = cells.get(r["cell"])
        require(cell and r["winding"] == cell["winding"], "CELL", f"{tag} has an unexpected cell or winding state")
        s = micros(r["sample_us"], tag)
        received = micros(r["received_us"], tag)
        age = received - s
        require(0 <= age <= p["max_age_us"], "AGE", f"{tag} has a negative age or exceeds the age limit")
        if r["run_id"] != active:
            if active is not None:
                finish()
            active = r["run_id"]
            identifier(active, tag)
            require(active not in ids, "RUN_ID", f"{tag} reuses an earlier run ID")
            ids.add(active)
            require(s == 0, "START", f"{tag} must start the run at zero sample offset")
            t0 = stamp(r["start_utc"], tag)
            require(prev_run_end is None or t0 > prev_run_end, "OVERLAP", f"{tag} overlaps a previous run or is out of sequence")
            run = {k: r[k] for k in ("source", "plan_id", "run_id", "cell", "start_utc")}
            run.update(first_row=n, samples=0, max_gap_us=0, max_age_us=0, max_power_W=D(0))
            wave = sha256()
        require(r["cell"] == run["cell"] and r["start_utc"] == run["start_utc"],
                "RUN_META", f"{tag} changes the cell or start time within a run")
        require(calibrated <= t0 and t0 + timedelta(microseconds=received) < expires,
                "CAL_EXPIRED", f"{tag} falls outside the calibration interval")
        if run["samples"]:
            gap = s - run["duration_us"]
            require(0 < gap <= p["max_gap_us"] and received > last_arrival,
                    "CADENCE", f"{tag} has a timestamp discontinuity, duplicate, excessive gap or invalid arrival order")
            run["max_gap_us"] = max(gap, run["max_gap_us"])
        last_arrival = received
        run["max_age_us"] = max(run["max_age_us"], age)
        run["duration_us"], run["last_row"] = s, n
        run["samples"] += 1
        v = {}
        for key in METRICS:
            val = number(r[key], f"{tag} {key}")
            low, high = cell["ranges"][key]
            require(low <= val <= high, "RANGE", f"{tag} field {key} is outside the planned range")
            v[key] = val
        wave.update((",".join(format(x.normalize(), "f") if x else "0" for x in v.values())+"\n").encode())
        if "min_thrust_N" not in run or v["thrust_N"] < run["min_thrust_N"]:
            run["min_thrust_N"], run["min_sample_row"] = v["thrust_N"], n
        run["max_power_W"] = max(run["max_power_W"], v["bus_V"] * v["current_A"])
        q = v["reaction_Nm"]
        run["min_reaction_Nm"] = min(q, run.get("min_reaction_Nm", q))
        run["max_reaction_Nm"] = max(q, run.get("max_reaction_Nm", q))
    require(active is not None, "EMPTY", "The CSV contains no samples")
    finish()
    return completed

def summarize(runs, p, cells, uncertainty):
    stats = []
    for key, c in cells.items():
        matched = [r for r in runs if r["cell"] == key]
        require(len(matched) >= p["min_runs"], "COVERAGE",
                f"{key} received {len(matched)} runs. The plan requires at least {p['min_runs']}")
        worst = min(matched, key=lambda r: r["min_thrust_N"])
        low = worst["min_thrust_N"]
        stats.append(dict(source=p["source"], plan_id=p["plan_id"], cell=key,
                          winding=c["winding"], runs=len(matched),
                          min_duration_us=min(r["duration_us"] for r in matched),
                          observed_min_N=low, uncertainty_N=uncertainty,
                          screened_N=max(D(0), low-uncertainty), limiting_run=worst["run_id"],
                          limiting_row=worst["min_sample_row"],
                          observed_peak_power_W=max(r["max_power_W"] for r in matched)))
    return stats


def table(path, names, rows):
    buf = io.StringIO(newline="")
    w = csv.DictWriter(buf, fieldnames=names, lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
    data = buf.getvalue().encode("utf-8")
    path.write_bytes(data)
    return digest(data)


def process(plan, samples, source, target, certificate=None):
    target.mkdir(parents=True, exist_ok=False)
    log = dict(tool=VERSION, tool_sha256=digest(Path(__file__).read_bytes()),
               python=sys.version.split()[0], source=source, inputs={}, outputs={},
               result="REJECT", code="UNREADABLE",
               scope="Offline quality review only. Source authenticity is unverified. No flight control or release authority.")
    try:
        def read(file, role):
            data = file.read_bytes()
            log["inputs"][role] = {"file": file.name, "bytes": len(data), "sha256": digest(data)}
            return data
        plan_data = read(plan, "plan")
        raw = read(samples, "samples")
        cert = read(certificate, "calibration") if certificate else None
        p, cells, start, expiry, unc = decode_plan(plan_data, source, cert)
        log["identity"] = {k: p[k] for k in PLAN_FIELDS[2:6]}
        runs = check_rows(raw, p, cells, start, expiry)
        stats = summarize(runs, p, cells, unc)
        log["outputs"]["runs.csv"] = table(target/"runs.csv", RUN_FIELDS, runs)
        log["outputs"]["cells.csv"] = table(target/"cells.csv", CELL_OUT, stats)
        log.update(result="REVIEW_ONLY", code="QUALITY_OK", records=len(runs), cells=len(stats),
                   rows=sum(r["samples"] for r in runs),
                   message="Format, timing, ranges and coverage meet the screening rules. Engineering review is required.")
    except Reject as ex:
        log.update(code=ex.code, message=str(ex))
    except (OSError, ValueError, UnicodeError, OverflowError, csv.Error, InvalidOperation, RecursionError) as ex:
        log.update(message=f"Input or output error of type {type(ex).__name__}")
    # The log is the last file written and serves as the completion marker.
    with (target/"audit.json").open("w", encoding="utf-8", newline="\n") as f:
        json.dump(log, f, indent=2, ensure_ascii=False)
        f.write("\n")
    return log


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--plan", required=True, type=Path)
    cli.add_argument("--csv", required=True, type=Path)
    cli.add_argument("--cert", type=Path)
    cli.add_argument("--source", required=True, choices=("synthetic", "measured"))
    cli.add_argument("--out", required=True, type=Path)
    a = cli.parse_args()
    try:
        report = process(a.plan, a.csv, a.source, a.out, a.cert)
    except OSError as ex:
        print("IO_ERROR", type(ex).__name__, "Use a new, writable output directory", file=sys.stderr)
        return 3
    print(report["result"], report["source"], report["code"], report["message"])
    return 0 if report["result"] == "REVIEW_ONLY" else 2


if __name__ == "__main__":
    raise SystemExit(main())
