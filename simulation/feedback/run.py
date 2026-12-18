# SPDX-License-Identifier: GPL-3.0-or-later
"""Replay lane-local station loss diagnostics on seven existing distributed records."""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path
import sys

if __package__:
    from . import evidence
    from .monitor import Shadow
else:
    import evidence
    from monitor import Shadow

COMMON = ("fresh", "lag3", "lag5")
STRESS = ("swap3", "frozen_stamp", "frozen_value", "untrusted", "misstamped3", "expired6")
SCHEMA = "opentriplex-feedback-shadow-1"


def delivery(samples, mode, now):
    """Synthetic readback transport. Only data already available at now can arrive."""
    if mode not in COMMON+STRESS+("false_decay",) or not 1 <= now <= len(samples):
        raise ValueError("invalid trial or boundary")
    lag = {"lag3": 3, "lag5": 5, "swap3": 3, "misstamped3": 3, "expired6": 6}.get(mode, 0)
    stamp = now-lag
    if stamp < 1:
        return None
    if mode == "swap3" and stamp in (1001, 1002):
        stamp = 2003-stamp
    sample = samples[stamp-1]
    if mode == "misstamped3":
        return replace(sample, stamp=now)
    if stamp > 1000:
        if mode == "frozen_stamp":
            return samples[999]
        if mode == "frozen_value":
            return replace(sample, counts=(samples[999].counts[0], *sample.counts[1:]))
        if mode == "untrusted":
            return replace(sample, trusted_time=False)
    if mode == "false_decay" and stamp > 400:
        # A corrupt readback alone can mimic the assumed force decay.
        value = math.floor(samples[399].counts[0]*math.exp(-(stamp-400)/9)+.5)
        return replace(sample, counts=(value, *sample.counts[1:]))
    return sample


def diagnose(local, feedback, aligned):
    shadow = Shadow(aligned)
    # The final plant state has no subsequent lane tick in the record.
    return [shadow.tick(now, local[now-1], sample) for now, sample in enumerate(feedback, 1)]


def score(outputs, losses):
    """Use physical failure intervals only after all diagnostic outputs exist."""
    wanted = {(i, j) for i in range(3) for j in range(6)
              if any(e["stations"] & (1 << j) for e in losses)}
    hits, false = {}, {}
    comparisons = 0
    for lane, series in enumerate(outputs):
        for now, mask in enumerate(series, 1):
            if mask is None:
                continue
            comparisons += 1
            for station in range(6):
                if mask & (1 << station):
                    # A loss applied in interval k first affects boundary k+1.
                    actual = any(e["start"] < now <= e["end"] and e["stations"] & (1 << station)
                                 for e in losses)
                    (hits if actual else false).setdefault((lane, station), now)
    return dict(hits=[[i, j, k] for (i, j), k in sorted(hits.items())],
                false=[[i, j, k] for (i, j), k in sorted(false.items())],
                missed=[list(pair) for pair in sorted(wanted-hits.keys())],
                comparisons=comparisons, unassessed=sum(map(len, outputs))-comparisons)


def adoption(trace):
    """Separate scoring of physical receiver choices. No effect on diagnosis."""
    total = not_selected = changed = holds = split = 0
    peak = 0.
    for frame, winners in enumerate(trace.winners):
        holds += winners.count(None)
        split += int(len(set(winners)-{None}) > 1)
        for lane, series in enumerate(trace.proposals):
            offer = series[frame]
            if offer is None:
                continue
            for j, thrust in enumerate(offer.thrust):
                total += 1
                not_selected += int(winners[j] != lane)
                delta = abs(thrust-trace.applied[frame][j])
                changed += int(delta != 0)
                peak = max(peak, delta)
    return dict(held_station_frames=holds, split_thrust_frames=split,
                proposal_components=total, not_selected=not_selected,
                different_thrust=changed, peak_request_difference_N=peak)


def analyze(name, trace):
    modes = COMMON
    if name in ("loss-during-climb", "loss-feedforward"):
        modes += STRESS
    if name == "gap-strict":
        modes += ("false_decay",)
    trials = {}
    for mode in modes:
        samples = [delivery(trace.samples, mode, k) for k in range(1, len(trace.samples))]
        trials[mode] = {}
        for key, aligned in (("recent", False), ("aligned", True)):
            outputs = [diagnose(local, samples, aligned) for local in trace.proposals]
            trials[mode][key] = score(outputs, trace.losses)
    return dict(intervals=len(trace.samples), adoption=adoption(trace), trials=trials)


def regression(cases):
    """Retain adverse outcomes as regression tests. Never insert expected observations."""
    require = evidence.require
    require(tuple(cases) == evidence.CASES, "wrong study selection")
    for name, case in cases.items():
        loss = name in ("loss-during-climb", "loss-feedforward")
        for key, delay in zip(COMMON, (0, 3, 5)):
            aligned = case["trials"][key]["aligned"]
            expected = [[i, 0, 1003+delay] for i in range(3)] if loss else []
            require(aligned["hits"] == expected and not aligned["false"] and
                    not aligned["missed"], "aligned comparison changed")
        require(case["trials"]["fresh"]["recent"] == case["trials"]["fresh"]["aligned"],
                "fresh comparison disagrees")
        if loss:
            trials = case["trials"]
            for key in ("frozen_stamp", "frozen_value", "untrusted", "expired6"):
                require(trials[key]["aligned"]["missed"] == [[i, 0] for i in range(3)],
                        "expected missed loss")
            require(trials["swap3"]["aligned"]["hits"] == [[i, 0, 1009] for i in range(3)]
                    and not trials["swap3"]["aligned"]["false"], "unexpected reordering result")
            require(trials["expired6"]["aligned"]["comparisons"] == 0 and
                    trials["frozen_value"]["aligned"]["comparisons"] ==
                    trials["fresh"]["aligned"]["comparisons"] and
                    trials["frozen_stamp"]["aligned"]["comparisons"] ==
                    trials["untrusted"]["aligned"]["comparisons"] == 3*999, "quality gate changed")
            require(trials["misstamped3"]["aligned"] == trials["lag3"]["recent"],
                    "unreported timestamp error changed")
    baseline = cases["loss-during-climb"]["trials"]
    for name in ("lag3", "lag5"):
        require({(i, j) for i, j, k in baseline[name]["recent"]["false"]} ==
                {(i, j) for i in range(3) for j in (2, 4, 5)}, "missing false alarms")
    ff = cases["loss-feedforward"]["trials"]
    require([len(ff[name]["recent"]["false"]) for name in ("lag3", "lag5")] == [8, 9],
            "feedforward false alarms changed")
    require(cases["gap-strict"]["trials"]["false_decay"]["aligned"]["false"] ==
            [[i, 0, 403] for i in range(3)], "missing readback counterexample")
    require(cases["gap-strict"]["adoption"]["held_station_frames"] == 600 and
            cases["gap-revalidate"]["adoption"]["held_station_frames"] == 1 and
            cases["station-split"]["adoption"]["split_thrust_frames"] == 17 and
            cases["isolated-view"]["adoption"]["split_thrust_frames"] == 0,
            "receiver controls changed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path, help="existing D306 distributed results")
    parser.add_argument("--json", action="store_true", help="print all observations as JSON")
    args = parser.parse_args()
    try:
        cases = {name: analyze(name, trace) for name, trace in evidence.verified(args.run)}
        regression(cases)
        if args.json:
            print(json.dumps(dict(schema=SCHEMA, cases=cases), allow_nan=False, sort_keys=True))
        else:
            print("Verified seven distributed cases. Counts are lane-station pairs.")
            print("case  trial  recent(hit/false/miss)  aligned(hit/false/miss)  aligned comparisons")
            for name, case in cases.items():
                for mode, pair in case["trials"].items():
                    print(name, mode, *("/".join(str(len(row[k])) for k in ("hits", "false", "missed"))
                                        for row in pair.values()), pair["aligned"]["comparisons"])
    except (OSError, ValueError, TypeError, KeyError, IndexError, ArithmeticError, RecursionError) as error:
        # User-supplied record contents and paths must stay out of diagnostics.
        print("Feedback review failed. Check input records and tool versions.",
              type(error).__name__, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
