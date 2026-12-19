# SPDX-License-Identifier: GPL-3.0-or-later
"""Check the synthetic link study against a separate queue calculation."""
import argparse
from collections import Counter
import csv
from fractions import Fraction
from io import StringIO
from itertools import product
from math import ceil
from pathlib import Path
import subprocess

TABLE = Path(__file__).with_name("delivery.csv")
HEAD = ("fanout paths mbps fixed_us ahead_bytes min_us max_us accepted lost late ready_ends "
        "no_pair_ends split_ends stage vote_mask").split() + [f"end{n}" for n in range(10)]


def check(test, message):
    if not test:
        raise ValueError(message)


def predict(mode, order, rate, delay, blocker):
    """Advance one clock per egress queue in exact rational microseconds."""
    slot = Fraction(2512, rate)
    busy = Fraction(8*blocker, rate)
    masks = [0]*10
    ages = []
    passed = 0
    for path in ("A" if order == "a-only" else "AB"):
        reverse = path == "B" and order == "reverse"
        destinations = sorted(range(10), reverse=reverse)
        sources = sorted(range(3), reverse=reverse)
        elapsed = delay + slot
        for dest in destinations:
            if mode == "parallel":
                elapsed = delay + slot
            if order == "end9":
                if dest == 9:
                    elapsed += busy
            elif mode == "parallel" or dest == destinations[0]:
                elapsed += busy
            for source in sources:
                elapsed += slot
                ages.append(ceil(elapsed))
                if elapsed <= 200:
                    masks[dest] |= 1 << source
                    passed += 1
    ready = {i: m for i, m in enumerate(masks) if m.bit_count() >= 2}
    reference = next(iter(ready.values()), 0)
    present = sum(1 << i for i in ready)
    mismatch = sum(1 << i for i, m in ready.items() if m != reference)
    status = "NO_PAIR" if present != 1023 else "SPLIT" if mismatch else "OK"
    voted = reference if status == "OK" else 0
    return [min(ages), max(ages), passed, 60-len(ages), len(ages)-passed, present, 1023-present,
            mismatch, status, voted, *masks]


def reference():
    out = StringIO(newline="")
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(HEAD)
    count = Counter()
    for case in product(("parallel", "serial"), ("same", "reverse", "a-only", "end9"),
                        (10, 50, 100, 250, 1000), (10, 100, 110), (0, 1200, 1542, 3084)):
        data = predict(*case)
        count[data[8]] += 1
        writer.writerow([*case, *data])
    check(sum(count.values()) == 480 and set(count) == {"OK", "SPLIT", "NO_PAIR"}, count)
    print("Schedules:", dict(count))
    check(predict("parallel", "same", 100, 100, 0)[8:10] == ["OK", 3], "201 us late")
    check(predict("parallel", "reverse", 100, 100, 0)[8:10] == ["OK", 7], "complementary paths")
    check(predict("parallel", "end9", 100, 10, 1200)[7:10] == [512, "SPLIT", 0], "asymmetric queue")
    check(predict("serial", "same", 100, 10, 0)[5:7] == [3, 1020], "two ready receivers")
    return out.getvalue().encode("ascii")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--binary", type=Path, help="triplex_wire built by CMake")
    p.add_argument("--write", action="store_true")
    opt = p.parse_args()
    expected = reference()
    if opt.binary:
        actual = subprocess.run([opt.binary.resolve(strict=True)], check=True, timeout=60,
                                capture_output=True).stdout.replace(b"\r\n", b"\n")
        check(actual == expected, "C++ receiver and independent queue study differ")
        print("All 480 live C++ schedules match.")
    if opt.write:
        if not opt.binary:
            p.error("Regeneration requires comparison with the C++ receiver")
        TABLE.write_bytes(expected)
    check(TABLE.read_bytes() == expected, "published schedule table differs")
