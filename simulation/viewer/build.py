# SPDX-License-Identifier: GPL-3.0-or-later
"""Build one self-contained, read-only distributed SIL report."""
import argparse
import base64
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
if __package__:
    from .. import records
    from ..distributed.profile13 import load, unique
else:
    sys.path[:0] = [str(HERE.parent / "distributed"), str(HERE.parent)]
    try:
        import records
        from profile13 import load, unique
    finally:
        del sys.path[:2]

TERMINALS = ("HORIZON", "GROUND", "NUMERIC")
EVENTS = ("different_view", "different_source", "off_vector", "held", "limits", "tracking_alert")
DIAGNOSTICS = ("allocation_limited", "thrust_bound")
RESIDUALS = ("peak_force_residual_n", "peak_moment_residual_nm")
EXTRA = DIAGNOSTICS + RESIDUALS
INERTIAL = ("primary_step", "doppler_step", "pair_used")
VERTICAL = ("primary_step", "doppler_step", "reference", "pair_used", "unavailable", "measured",
            "raw_error_m", "peak_down_error_m", "height_error_m")
ANGLES = ("roll_rad", "pitch_rad", "tilt_rad")
REAL = ("height_error_m", "height_m", "down_mps", *ANGLES, "peak_down_error_m", "raw_error_m")
FIXED = ("frame", "sent", "paused", "reboot", "inhibited", "applied", *EVENTS,
         "rejected", "late", "pending", "revalidated", "reference", "unavailable", *REAL)
NODES = ("seen", "eligible", "votes", "winner", "blocked", "holds", "new_boot")
FIELDS = set(FIXED) | {f"{field}{i}" for i in range(10) for field in NODES}
PUBLIC = ("station-split", "isolated-view", "gap-strict", "gap-revalidate", "gap-reboot",
          "gap-small-common-error", "receiver-drift", "sender-drift", "loss-during-climb",
          "conversion", "conversion-feedforward", "common-bias", "common-bias-reference",
          "common-bias-tracker-lost", "single-bias", "in-flight-copy", "late-task", "pause-reboot",
          "loss-feedforward", "clean-inertial", "reference-drift", "reference-guarded",
          "reference-inertial", "primary-drift", "primary-guarded", "primary-inertial",
          "abrupt-then-gap-inertial", "shared-inertial", "gradual-inertial", "gradual-dual",
          "slow-inertial", "conversion-monitor", "stepped-reference", "successive-faults",
          "latch-edge", "latch-miss", "latch-recover", "latch-reboot", "latch-common",
          "loss-latched", "loss-latched-feedforward", "conversion-latched")


def require(condition):
    if not condition:
        raise ValueError("inconsistent input")


def read(folder, name, limit):
    records.validate_case(folder, (name,))
    with (folder / name).open("rb") as stream:
        data = stream.read(limit + 1)
    require(0 < len(data) <= limit)
    return data


def number(text):
    require(text.isascii() and text.isdecimal() and len(text) <= 5)
    value = int(text)
    require(value <= 27600)
    return value


def finite(text):
    value = float(text)
    require(math.isfinite(value) and abs(value) <= 1e6)
    return value


def project(row, previous):
    """Check local masks, then pack only endpoint display fields as integers."""
    packed, decisions, winners = [], [], []
    held = view = sources = 0
    for i in range(10):
        seen, eligible, votes, winner, blocked, holds, boot = (row[f"{key}{i}"] for key in NODES)
        require(max(seen, eligible, votes, blocked, boot) <= 7 and winner <= 3)
        require(not (seen & ~row["sent"] or eligible & ~seen or votes & ~eligible))
        if votes:
            require(votes.bit_count() >= 2 and votes & (1 << winner) and holds == 0)
            if winners and winner != winners[0]:
                sources |= 1 << i
            winners.append(winner)
        else:
            require(winner == 3 and holds == previous[i] + 1)
            held |= 1 << i
        previous[i] = holds
        decision = (seen, eligible, votes, winner)
        if decisions and decision != decisions[0]:
            view |= 1 << i
        decisions.append(decision)
        packed.append(seen | eligible << 3 | votes << 6 | winner << 9 | blocked << 11 | holds << 14)
    require(row["applied"] == (1023 ^ held) and row["held"] == held)
    require(row["different_view"] == view and row["different_source"] == sources)
    require(all(row.get(key, 0) <= 7 for key in
                ("sent", "paused", "reboot", "inhibited", "reference", "unavailable", "measured")))
    require(row["limits"] <= 31 and row["off_vector"] <= int(bool(row["sent"])))
    for field, flag, limit in (("roll_rad", 1, .40), ("pitch_rad", 2, .40), ("down_mps", 16, 5.)):
        require(bool(row["limits"] & flag) == (abs(row[field]) > limit))
    require(row["revalidated"] <= 1023 and row["pending"] <= 180)
    require(row["rejected"] <= 240 and row["late"] <= 240)
    require(row["tracking_alert"] == int(abs(row["height_error_m"]) > .2))
    require(abs(row["height_m"]) <= 5000 and abs(row["down_mps"]) <= 120 and
            0. <= row["tilt_rad"] <= math.pi/2 + 1e-12)
    display = [row["height_m"], row["down_mps"], row["tilt_rad"],
               *(row[key] for key in EVENTS), row["sent"], *packed]
    if EXTRA[0] in row:
        limited, bound, force, moment = (row[key] for key in EXTRA)
        require(not limited & ~row["sent"] and bound <= 63)
        require(0 <= force <= 42000 and moment >= 0 and (row["sent"] or force == moment == 0))
        # The maximum moment alone cannot identify the axis. Yaw has the
        # lower threshold, so 50 < peak <= 150 may or may not exceed a limit.
        if limited:
            require(force > 150 or moment > 50)
        else:
            require(force <= 150 and moment <= 150)
        display.extend((limited, bound, force, moment))
    if "primary_step" in row:
        m = row["measured"]
        require(not (row["sent"] & ~m or row["reference"] & row["unavailable"]))
        for key in (*INERTIAL, "reference"):
            require(not row[key] & ~m)
        require(not (row["pair_used"] & ~row["reference"] or
                     row["doppler_step"] & ~row["unavailable"]))
        for key, samples in (("raw_error_m", m), ("peak_down_error_m", row["sent"])):
            require(row[key] >= 0. and (samples or row[key] == 0))
        display.extend(row[key] for key in VERTICAL)
    return display


def summary(raw, case, observed):
    reader = csv.reader(io.StringIO(raw.decode("ascii"), newline=""), strict=True)
    fields = next(reader, [])
    columns = set(fields)
    require(len(columns) == len(fields) and
            FIELDS <= columns <= FIELDS | {"measured"} | set(EXTRA) | set(INERTIAL))
    diagnostics = set(EXTRA) <= columns
    require(diagnostics or not columns.intersection(EXTRA))
    vertical = set(INERTIAL) <= columns and "measured" in columns and diagnostics
    require(vertical or not columns.intersection(INERTIAL))
    for section in ("first", "frames"):
        require(all((key in observed[section]) == diagnostics for key in DIAGNOSTICS))
        require(all((key in observed[section]) == vertical for key in INERTIAL))
    events = EVENTS + DIAGNOSTICS if diagnostics else EVENTS
    if vertical:
        events += VERTICAL[:5]
    attempts = case["expect"]["attempts"]
    checkpoints = {c["frame"]: c["check"] for c in case["expect"]["checkpoints"]}
    frames = []
    previous = [0] * 10
    first = dict.fromkeys(events)
    counts = dict.fromkeys(events, 0)
    longest = 0
    previous_bound = 0
    for k, values in enumerate(reader):
        require(len(values) == len(fields) and k < attempts)
        row = {key: (finite(value) if key in REAL or key in RESIDUALS else number(value))
               for key, value in zip(fields, values)}
        require(row["frame"] == k)
        if vertical:
            require(case["inertial_guard"] or not any(row[key] for key in INERTIAL))
            require(case["height_check"] or not (row["reference"] or row["unavailable"]))
        for key, expected in checkpoints.pop(k, {}).items():
            if isinstance(expected, list):
                require(expected[0] <= row[key] <= expected[1])
            else:
                require(expected == row[key])
        frames.append(project(row, previous))
        if diagnostics:
            # A held station keeps its request. Initial hover trim is interior.
            require(not ((previous_bound ^ row["thrust_bound"]) & row["held"]))
            previous_bound = row["thrust_bound"]
        longest = max(longest, *previous)
        for key in events:
            if row[key]:
                if first[key] is None:
                    first[key] = k
                counts[key] += 1
        require((row["height_m"] <= -.75) == (k == attempts-1 and observed["status"] == "GROUND"))
    require(not checkpoints and len(frames) == attempts)
    require(type(observed["max_hold_frames"]) is int and observed["max_hold_frames"] == longest)
    for key in events:
        require(type(observed["frames"][key]) is int and observed["frames"][key] == counts[key])
        value = observed["first"][key]
        require(type(value) is type(first[key]) and value == first[key])
    if observed["status"] == "NUMERIC" and attempts > 1:
        require(frames[-1][:3] == frames[-2][:3])
    return frames


def public_title(name, scenario):
    # A custom run can choose a public ID. Only the reviewed scenario bytes
    # qualify for a curated title, even with a self-consistent local receipt.
    if name in PUBLIC:
        group = "missions" if name.startswith("conversion") else "cases"
        source = HERE.parent / "distributed" / group / (name + ".json")
        if scenario == source.read_bytes():
            return PUBLIC.index(name)
    return -1


def extract(folder):
    files = ("scenario.json", "summary.csv", "receipt.json")
    before = records.validate_case(folder, files)
    scenario = read(folder, "scenario.json", 131072)
    raw = read(folder, "summary.csv", 32 * 1024 * 1024)
    receipt = json.loads(read(folder, "receipt.json", 131072).decode("utf-8"), object_pairs_hook=unique)
    require(before == records.validate_case(folder, files))
    require(receipt["schema"] == "opentriplex-distributed-receipt-1" and
            receipt["layer"] == "host-process-sil" and receipt["passed"] is True)
    require(receipt["scenario_sha256"] == hashlib.sha256(scenario).hexdigest() and
            receipt["summary_sha256"] == hashlib.sha256(raw).hexdigest())
    case = load(scenario)
    observed = receipt["observed"]
    reference = receipt["motion_reference"]
    require(reference["schema"] == "opentriplex-motion-reference-1")
    require(case["id"] == receipt["id"] == reference["id"])
    require(case["expect"]["status"] == observed["status"] == reference["status"])
    require(type(observed["attempts"]) is int and type(reference["attempts"]) is int and
            case["expect"]["attempts"] == observed["attempts"] == reference["attempts"])
    require(type(reference["compared"]) is int and
            reference["compared"] == observed["attempts"] - int(observed["status"] == "NUMERIC"))
    title = public_title(case["id"], scenario)
    return [title, TERMINALS.index(observed["status"]), summary(raw, case, observed)]


def digest(text):
    return base64.b64encode(hashlib.sha256(text.encode("utf-8")).digest()).decode("ascii")


def render(data, lang):
    # No scenario text, metadata, filenames, packet bytes or configuration
    # enter the document. Pin the exact static style and generated script.
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False)
    require(re.fullmatch(r"[0-9e+.,\[\]-]+", payload) and lang in ("zh-CN", "en"))
    html = (HERE / "page.html.in").read_text(encoding="utf-8")
    css = (HERE / "style.css").read_text(encoding="utf-8")
    js = (HERE / "app.js").read_text(encoding="utf-8").replace("/*DATA*/", payload)
    return (html.replace("@LANG@", lang).replace("@CSSHASH@", digest(css))
            .replace("@JSHASH@", digest(js)).replace("@CSS@", css).replace("@JS@", js))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path, help="one distributed SIL result folder")
    parser.add_argument("--out", type=Path, required=True, help="new .html file outside the result")
    parser.add_argument("--lang", choices=("zh-CN", "en"), default="zh-CN")
    args = parser.parse_args()
    try:
        require(args.out.suffix.lower() == ".html" and
                not args.out.resolve().is_relative_to(args.result.resolve()))
        data = extract(args.result)
        html = render(data, args.lang)
        with args.out.open("xb") as stream:
            stream.write(html.encode("utf-8"))
    except (ValueError, TypeError, KeyError, IndexError, OverflowError, RecursionError, csv.Error):
        print("Invalid result, digest, summary or output location. No report created.", file=sys.stderr)
        return 1
    except OSError:
        print("Check input files and choose a new .html file in an existing folder.", file=sys.stderr)
        return 2
    print(f"Offline report written for {len(data[2])} frames")
    return 0


if __name__ == "__main__":
    sys.exit(main())
