"""Enumerate minimal cut sets of a 25-frame, fail-silent source-loss experiment.
A cut means the synthetic program stops. No aircraft-level probability or severity follows.
"""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
from collections import Counter
import io
from pathlib import Path
import subprocess

SOURCES = ("P0", "P1", "P2", "B0", "B1", "Z", "V")
PHASES = {"hover": [240], "backup": [240], "tilt": [1200, 8400, 12000, 15100, 24500]}
# Alternative outage projection for reviewing common dependencies only.
# It is not the wiring of a particular installation. These are effects
# applied to logical source availability, not injections into OS hardware.
SHARED = {
    "shared_image": 0b1111111,
    "shared_clock": 0b1111111,
    "witness_bus": 0b1100000,     # Z and V on the same interface
    "primary_driver": 0b0000111,  # all three primary inputs
    "standby_bus": 0b0011000,     # both hot standbys
    "route_A": 0b0100011,         # Z plus P0 and P1
    "route_B": 0b1010100,         # V plus P2 and B1
}


def require(ok, why):
    if not ok:
        raise ValueError(why)


def prediction(policy, graph, mask):
    primary = (mask & 7).bit_count() <= 1
    reserve = not (mask & 24)
    witnesses = (mask >> 5).bit_count()
    observation = witnesses == 0 or (policy == "single" and witnesses == 1 and primary)
    can_use = {"hover": primary or reserve, "tilt": primary, "backup": reserve}
    return observation and can_use[graph]


def write(path, rows):
    with path.open("x", encoding="ascii", newline="") as fp:
        out = csv.DictWriter(fp, list(rows[0]), lineterminator="\n")
        out.writeheader()
        out.writerows(rows)


def minimal(rejected):
    for mask in sorted(rejected, key=lambda x: (x.bit_count(), x)):
        if all(mask ^ (1 << i) not in rejected for i in range(mask.bit_length()) if mask & (1 << i)):
            yield mask


def sets(policy, graph, truth, shared):
    available = 103 if graph == "tilt" else 127
    causes = {s: 1 << i for i, s in enumerate(SOURCES) if (1 << i) & available}
    if shared:
        causes.update({k: v & available for k, v in SHARED.items() if v & available})
    # Precompute the union of source effects for every cause mask.
    effects = [0]
    for group in causes.values():
        effects += [v | group for v in effects]
    failed = {k for k, impact in enumerate(effects) if not truth[impact]}
    roots = list(minimal(failed))
    # Check both directions, including all nonminimal supersets.
    for mask in range(len(effects)):
        require(any((mask & cut) == cut for cut in roots) == (mask in failed), ("non-monotone", mask))
    output = []
    for cut in roots:
        terms = [name for i, name in enumerate(causes) if (1 << i) & cut]
        lost = [s for i, s in enumerate(SOURCES) if effects[cut] & (1 << i)]
        output.append(dict(policy=policy, graph=graph, basis="projection" if shared else "injected",
                           order=len(terms), causes="+".join(terms), sources="+".join(lost)))
    return output


def check(rows):
    table = {}
    for row in rows:
        policy, graph = row["policy"], row["graph"]
        onset, mask, accepted, status, detail, votes = (int(row[k]) for k in
            ("onset", "mask", "accepted", "status", "detail", "votes"))
        require(policy in ("single", "strict") and onset in PHASES[graph], row)
        require(0 <= mask <= 127 and (graph != "tilt" or not (mask & 24)), row)
        key = (policy, graph, onset)
        results = table.setdefault(key, {})
        require(mask not in results, row)
        success = prediction(policy, graph, mask)
        require(accepted == (25 if success else 0) and success == (status == 0), row)
        if success:
            expected_vote = 24 if graph == "backup" or (mask & 7).bit_count() >= 2 else 7 & ~mask
            require(votes == expected_vote and detail == 0, row)
        else:
            require(status in ((3, 4) if graph == "tilt" else (6, 10)), row)
        results[mask] = success
    require(len(rows) == 832, len(rows))
    cuts = []
    for policy in ("strict", "single"):
        for graph, phases in PHASES.items():
            trial = table[policy, graph, phases[0]]
            require(len(trial) == (32 if graph == "tilt" else 128), graph)
            for t in phases:
                require(table[policy, graph, t] == trial, (graph, t))
            direct = sets(policy, graph, trial, False)
            projected = sets(policy, graph, trial, True)
            require(all(x["order"] > 1 for x in direct) == (graph != "backup" and policy == "single"),
                    (graph, policy))
            require(any(x["causes"] == "witness_bus" for x in projected), graph)
            print(policy, graph, "direct cuts by cardinality", dict(Counter(x["order"] for x in direct)),
                  "projected singleton causes", sum(x["order"] == 1 for x in projected))
            cuts.extend(direct+projected)
    return cuts


def run(binary, out=None):
    data = subprocess.check_output([binary.resolve(strict=True)], text=True, timeout=60)
    rows = list(csv.DictReader(io.StringIO(data)))
    cuts = check(rows)
    if out:
        out.mkdir(exist_ok=False, parents=True)
        write(out/"outages.csv", rows)
        write(out/"cuts.csv", cuts)
    print(f"PASS {len(rows)} source-outage cases, {len(cuts)} minimal cuts with context and basis")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("binary", type=Path)
    p.add_argument("--out", type=Path)
    options = p.parse_args()
    run(options.binary, options.out)
