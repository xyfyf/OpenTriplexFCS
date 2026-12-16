"""Replay a retained bank and old mailbox between fresh host partition processes."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import binascii
from collections import Counter
import csv
import os
from pathlib import Path
import struct
import subprocess

FAMILIES = {"vxworks653": 653, "integrity178": 178}
COLUMNS = "reserve observed epoch status cause committed diagnostics reports".split()
EMPTY = bytes(48)
MAX = 2**32-1


def entry(owner, epoch, profile=610):
    body = struct.pack(">5I", 0x45313101, owner, profile, epoch, MAX-epoch)
    return body + struct.pack(">I", binascii.crc32(body))


def wire(epoch):
    header = struct.pack(">5IQ4i", 0x4f544631, 0x10001, epoch, 0, 610,
                         6999900000, 300, -200, -400, 40)
    crc = MAX
    for byte in header:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82f63b78 if crc & 1 else 0)
    return header + struct.pack(">I", crc ^ MAX)


def require(ok, name):
    if not ok:
        raise ValueError(name)


def suite(build=None):
    rows = []
    for family, owner in FAMILIES.items():
        def case(name, old, bank, code=0, written=24, fail=0, cached=None, stale=False):
            observed = old + (code in (0, 5, 6) or code == 4 and fail in (2, 3))
            result = bytearray(bank)
            if code not in (1, 2):
                addr = 24*((old+1) % 2)
                result[addr:addr+written] = entry(owner, old+1)[:written]
                if fail == 4:
                    result[addr+5] ^= 1
            epoch = observed if code == 0 else 0
            if code:
                rest = (0, 0, 0, 0, 0)
            elif stale:
                rest = (11, 5, 0, 0, 1)
            else:
                rest = (17, 0, 1, 1, 0)
            numbers = (code, observed, epoch, *rest)
            output = cached if cached is not None else wire(epoch) if epoch else EMPTY
            if build:
                exe = build/("window_"+family+(".exe" if os.name == "nt" else ""))
                args = [exe, "--restart", str(old), bank.hex(), str(written), str(fail),
                        cached.hex() if cached is not None else "fresh"]
                actual = subprocess.check_output(args, text=True, timeout=10).split()
                require(tuple(map(int, actual[:8])) == numbers, (family, name, actual, numbers))
                require(len(actual) == 10 and bytes.fromhex(actual[8]) == result and
                        bytes.fromhex(actual[9]) == output, (family, name, "retained bytes"))
                result, output = map(bytes.fromhex, actual[8:])
            rows.append(dict(family=family, case=name, before=old, written=written,
                             **dict(zip(COLUMNS, numbers, strict=True))))
            return observed, bytes(result), output

        # A restart always resets the simulated time origin and volatile
        # partition state. Epoch is the only difference in otherwise valid messages.
        _, one, old_msg = case("cold", 0, EMPTY)
        _, two, new_msg = case("warm", 1, one)
        _, three, _ = case("replay", 2, two, cached=old_msg, stale=True)
        case("replay-again", 3, three, cached=new_msg, stale=True)
        case("bank-back", 2, one, code=2)
        case("other-installation", 2, entry(831, 2)+one[24:], code=2)
        case("other-profile", 2, entry(owner, 2, 611)+one[24:], code=2)
        case("counter-zero", 0, one, code=2)
        case("bank-erased", 2, EMPTY, code=2)
        case("counter-ahead", 3, two, code=2)
        case("wrap", MAX, EMPTY, code=1)
        case("last", MAX-1, entry(owner, MAX-1)+entry(owner, MAX-2))
        for i in range(24):
            _, torn, _ = case("write-"+str(i), 2, two, code=3, written=i)
            case("retry-"+str(i), 2, torn)
        for bit in range(192):
            broken = bytearray(two)
            broken[bit//8] ^= 1 << (bit % 8)
            case("current-bit-"+str(bit), 2, bytes(broken), code=2)
        for phase in range(1, 5):
            floor, changed, _ = case("advance-"+str(phase), 2, two,
                                     code=5 if phase == 4 else 4, fail=phase)
            case("recover-"+str(phase), floor, changed, code={1: 6, 2: 0, 3: 0, 4: 2}[phase])
        floor, skipped, _ = case("counter-back", 1, two, code=6, cached=new_msg)
        case("skip-next", floor, skipped, cached=new_msg, stale=True)
        # Both durable sources and the timestamp origin roll back together.
        # This is intentionally indistinguishable from the original warm boot.
        case("shared-rollback", 1, one, cached=new_msg)
        # A logically different producer can use the exact same wire domain.
        case("same-domain", 1, one, cached=wire(2))
    return rows


def audit(rows):
    reference = [{k: str(v) for k, v in r.items()} for r in suite()]
    require(rows == reference, "restart transcript")
    print("PASS restart trials", len(rows), "reservation codes", dict(Counter(r["reserve"] for r in rows)))
    print("Retained counterexample: rolling back both model stores can repeat a valid epoch.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    captured = suite(a.build.resolve(strict=True))
    audit([{k: str(v) for k, v in r.items()} for r in captured])
    if a.out:
        with a.out.open("x", newline="", encoding="ascii") as f:
            writer = csv.DictWriter(f, list(captured[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(captured)
