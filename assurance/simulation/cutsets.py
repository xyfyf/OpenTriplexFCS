# SPDX-License-Identifier: GPL-3.0-or-later
"""One receiver, one frame, omissions only. No rates or independence claims."""

from collections import Counter
from itertools import combinations

LANES = "123"
COPIES = {path + lane for path in "AB" for lane in LANES}
FABRIC = COPIES | {"A", "B", "G1", "G2", "G3"}
MODELS = {
    "copies": (COPIES, {4: 3}),
    "fabric": (FABRIC, {2: 4, 3: 24, 4: 3}),
    "shared": (FABRIC | {"C"}, {1: 1, 2: 4, 3: 24, 4: 3}),
}


def minimal(terms):
    """Absorb duplicates and all strict supersets in a monotone OR of ANDs."""
    return {term for term in terms if not any(other < term for other in terms)}


def cut_sets(events):
    # A source is absent when its grant is lost or both its copies are lost.
    missing = {}
    for lane in LANES:
        causes = {frozenset(["G" + lane])}
        if lane in "12":
            causes.add(frozenset(["C"]))
        for a in ("A", "A" + lane):
            for b in ("B", "B" + lane):
                causes.add(frozenset([a, b]))
        missing[lane] = {term for term in causes if term <= events}
    return minimal({x | y for i, j in combinations(LANES, 2)
                    for x in missing[i] for y in missing[j]})


def delivered(failures):
    """Independent forward model. Duplicate copies have one producer identity."""
    enabled = set(LANES)
    if "C" in failures:
        enabled.difference_update("12")
    enabled.difference_update(lane for lane in LANES if "G" + lane in failures)
    return {lane for path in "AB" if path not in failures for lane in enabled
            if path + lane not in failures}


def verify():
    results = {}
    for name, (events, expected) in MODELS.items():
        cuts = cut_sets(events)
        if Counter(map(len, cuts)) != expected:
            raise ValueError(f"unexpected {name} cut-set orders")
        for size in range(len(events) + 1):
            for active in combinations(sorted(events), size):
                failed = frozenset(active)
                if any(cut <= failed for cut in cuts) != (len(delivered(failed)) < 2):
                    raise ValueError(f"{name} tree disagrees with reception for {active}")
        results[name] = cuts
    residual = minimal({cut - {"A"} for cut in results["fabric"]})
    if {x for x in residual if len(x) == 1} != {frozenset(["B"])}:
        raise ValueError("unexpected single additional failure after latent path A loss")
    return results


if __name__ == "__main__":
    for model, terms in verify().items():
        print(model, len(terms), "minimal cuts")
        for term in sorted(terms, key=lambda x: (len(x), sorted(x))):
            print("  " + " + ".join(sorted(term)))
