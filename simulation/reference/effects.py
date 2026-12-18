# SPDX-License-Identifier: GPL-3.0-or-later
"""Measure one-step changes from assembling local effector decisions, offline."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

if __package__:
    from . import dynamics as model, check
else:
    import dynamics as model
    import check

# The command decoder belongs to the data protocol, separate from dynamics.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
from audit import Observer
from ballot import decode
from profile13 import LANES, load, unique, require
sys.path.pop(0)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from records import validate_case
finally:
    sys.path.pop(0)


def step(start, request, failed, *, latch_us=0, previous_command=None,
         thrust_tau_ms=model.DEFAULT_THRUST_TAU_MS, caps=None):
    state = model.predict(start, request, failed, latch_us=latch_us,
                          previous_command=previous_command, thrust_tau_ms=thrust_tau_ms, caps=caps)
    require(state is not None, "one-step alternative outside numerical domain")
    _, torque, _ = model.loads(state[:13], state[16:32], model.rotation(state[6:10]))
    return torque, state[10:13]


def difference(before, command, proposals, failed, *, latch_us=0, previous_command=None,
               thrust_tau_ms=model.DEFAULT_THRUST_TAU_MS, caps=None):
    """Closest transmitted alternative for each metric separately.
    Every alternative shares the recorded initial state and old request.
    Only the current request varies, starting at the same latch time."""
    require(bool(proposals), "no proposed alternative")
    timing = dict(latch_us=latch_us, previous_command=previous_command,
                  thrust_tau_ms=thrust_tau_ms, caps=caps)
    torque, rate = step(before, command, failed, **timing)
    candidates = []
    for alternative in proposals.values():
        other, omega = ((torque, rate) if command == alternative else
                        step(before, alternative, failed, **timing))
        candidates.append((math.dist(command[:6], alternative[:6]),
                           math.dist(torque, other), math.dist(rate, omega)))
    return tuple(min(col) for col in zip(*candidates))


def report(case, records):
    previous = model.initial()
    previous_command = model.HOVER_REQUEST
    latch_us = case.get("latch_us", 0)
    plant = {}
    if "thrust_tau_ms" in case:
        model.thrust_tau_seconds(case["thrust_tau_ms"])  # Also validate a run with no proposals.
        plant["thrust_tau_ms"] = case["thrust_tau_ms"]
    observer = Observer(case)
    losses = [e for e in case["events"] if e["kind"] == "station-loss"]
    deratings = [e for e in case["events"] if e["kind"] == "station-cap"]
    peaks = {name: None for name in ("thrust_request_norm_n", "moment_norm_nm", "rate_norm_radps")}
    scanned = off = compared = held = split = 0
    expect = case["expect"]
    for k in range(expect["attempts"]):
        line = records.readline(32769)
        require(0 < len(line) <= 32768, "missing or oversized frame")
        item = json.loads(line, object_pairs_hook=unique)
        row = observer.frame(k, item)
        mixed, state, code, _ = check.parse(item, k)
        require(code != 3, "numeric termination cannot support this comparison")
        scanned += 1
        if row["sent"]:
            offers = {i: decode(item["wire"][i], i, observer.network.epoch[i], k)[15:]
                      for i in LANES if row["sent"] & (1 << i)}
            if deratings:
                plant["caps"] = check.thrust_caps(deratings, k)
            delta = difference(previous, mixed, offers, check.failure_mask(losses, k),
                               latch_us=latch_us, previous_command=previous_command, **plant)
            compared += 1
            off += row["off_vector"]
            held += int(bool(row["held"]))
            split += int(bool(row["different_source"]))
            for name, value in zip(peaks, delta):
                require(math.isfinite(value), "non-finite effect")
                if peaks[name] is None or value > peaks[name]["value"]:
                    peaks[name] = {"frame": k, "value": value}
        # Even a no-offer frame delivers an assembled hold request.
        previous, previous_command = state, mixed
    require(not records.read(1) and observer.status == expect["status"], "unexpected termination")
    return dict(id=case["id"], frames=scanned, compared=compared, no_offers=scanned-compared,
                off_vector=off, held_with_offers=held, different_source=split, peak_minima=peaks)


def review(folder):
    files = ("scenario.json", "receipt.json", "trace.jsonl")
    before = validate_case(folder, files)
    with (folder / "scenario.json").open("rb") as source:
        raw = source.read(131073)
    case = load(raw)
    with (folder / "receipt.json").open("rb") as stream:
        receipt = json.loads(stream.read(131073), object_pairs_hook=unique)
    require(receipt["schema"] == "opentriplex-distributed-receipt-1" and
            receipt["layer"] == "host-process-sil" and receipt["passed"] is True and
            receipt["id"] == case["id"] and
            receipt["scenario_sha256"] == hashlib.sha256(raw).hexdigest(), "inconsistent receipt")
    with (folder / "trace.jsonl").open("rb") as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(131072), b""):
            h.update(chunk)
        require(receipt["trace_sha256"] == h.hexdigest(), "trace digest mismatch")
        stream.seek(0)
        result = report(case, stream)
    fact = receipt["observed"]
    require((result["frames"], result["off_vector"], result["different_source"]) ==
            (fact["attempts"], fact["frames"]["off_vector"], fact["frames"]["different_source"]),
            "receipt count mismatch")
    require(before == validate_case(folder, files), "record changed during review")
    return result


def four_cases(root):
    # Bounds are local numerical regression checks, with no safety meaning.
    controls = {"station-split": (17, 200, 5.16, 5.17),
                "isolated-view": (0, 0, 0., 0.),
                "gap-strict": (600, 797, 120.79, 120.80),
                "gap-revalidate": (1, 200, 2.22, 2.23)}
    for name, (off, k, low, high) in controls.items():
        result = review(root / name)
        peak = result["peak_minima"]["moment_norm_nm"]
        require(result["id"] == name and result["off_vector"] == off and
                result["no_offers"] == 0 and peak is not None and
                peak["frame"] == k and low <= peak["value"] <= high,
                "unexpected mixed-command effect")
        yield result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="*", type=Path, help="verified distributed run subdirectories")
    parser.add_argument("--review", type=Path, help="check four published contrasts in a run directory")
    args = parser.parse_args()
    if bool(args.review) == bool(args.cases):
        parser.error("select case directories or a single --review directory")
    try:
        results = four_cases(args.review) if args.review else map(review, args.cases)
        for result in results:
            print(json.dumps(result, sort_keys=True, allow_nan=False))
        return 0
    except (ArithmeticError, IndexError, KeyError, OSError, RecursionError, ValueError, TypeError) as exc:
        print("Incomplete comparison. Check the selected runs with --verify.", type(exc).__name__,
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
