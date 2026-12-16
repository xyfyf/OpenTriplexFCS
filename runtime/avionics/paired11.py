"""Compare named SIL states at every commit across two fixtures and the direct CLI."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
import hashlib
import math
import os
from pathlib import Path
import struct
import subprocess

from ports11 import FAMILIES, outside

STATE = struct.Struct(">8I45d")
FIELDS = ("frame phase votes selected air_flags supply_lost limited failed "
          "north east down vn ve vd qw qx qy qz p q r").split() + [
              f"{kind}_{name}{i}" for kind in ("actual", "request")
              for name, n in (("thrust", 6), ("tilt", 6), ("surface", 4)) for i in range(n)]
# Each direct invocation is scheduled independently from the process callback.
# Early exits must match the corresponding prefix including the last accepted frame.
GROUPS = [
    ("nominal", 27600, {"tilt": 27600, "tilt_payload": 1, "tilt_late": 9800}),
    ("pitot-high", 27600, {"tilt_air": 27600, "tilt_air_late": 7600}),
    ("nominal --turn -25 --wind-e 4", 27600, {"tilt_turn": 27600}),
    ("loss0 --mass 2100 --onset 5", 27600, {"tilt_retain": 27600}),
    ("loss0 --onset 5", 1003, {"tilt_no_exit": 1003}),
    ("height-pair", 27600, {"tilt_height": 27600}),
    ("height-all", 7600, {"tilt_height_all": 7600}),
    ("jam0", 27600, {"tilt_jam": 27600}),
    ("loss0", 27600, {"tilt_loss": 27600}),
    ("zone-pair", 7600, {"tilt_pair": 7600}),
    ("masked-voltage --alternate-feeds", 27600, {
        "tilt_supply": 27600, "tilt_supply_late": 7608, "tilt_checked": 27600,
        "tilt_checked_pre": 7608, "tilt_checked_post": 7609}),
    ("silent-zone --alternate-feeds", 27600, {"tilt_silent": 27600}),
]


def require(test, detail):
    if not test:
        raise ValueError(detail)


def mismatch(reference, observed):
    if len(reference) != len(observed):
        return "length"
    if reference == observed:
        return None
    pos = next(i for i, (a, b) in enumerate(zip(reference, observed)) if a != b)
    frame, byte = divmod(pos, STATE.size)
    column = byte//4 if byte < 32 else 8+(byte-32)//8
    return f"frame {frame} field {FIELDS[column]}"


def audit(raw, count):
    require(len(raw) == STATE.size*count, "incomplete direct stream")
    for i, r in enumerate(STATE.iter_unpack(raw)):
        require(r[0] == i and r[1] < 13 and r[2] in (3, 5, 6, 7) and r[3] < 3
                and (r[2] >> r[3]) & 1, ("vote", i, r[:8]))
        require(r[4] < 32 and r[5] < 16 and r[7] < 64 and all(map(math.isfinite, r[8:])), i)
        require(abs(sum(x*x for x in r[14:18])-1.) < 1.e-8, ("quaternion", i))
        for start in (21, 37):
            require(all(0 <= x <= 7000 for x in r[start:start+6]) and
                    all(0 <= x <= math.pi/2 for x in r[start+6:start+12]) and
                    all(-.6 <= x <= .6 for x in r[start+12:start+16]), ("actuators", i))


def self_check():
    # Flip the least significant bit of every column in a second synthetic frame.
    require(len(FIELDS) == 53 and len(set(FIELDS)) == 53 and STATE.size == 392, "schema")
    raw = bytes(STATE.size*2)
    for i, name in enumerate(FIELDS):
        altered = bytearray(raw)
        altered[STATE.size+(4*i+3 if i < 8 else 32+8*(i-8)+7)] ^= 1
        require(mismatch(raw, altered) == f"frame 1 field {name}", name)
    require(mismatch(raw, raw[:-1]) == "length" and mismatch(raw, raw) is None, "length")


def run(build, dest=None, streams=None):
    self_check()
    if streams:
        if dest:
            raise ValueError("The stream folder already includes paired.csv")
        streams = outside(streams)
        streams.mkdir(exist_ok=False, parents=True)
        dest = streams/"paired.csv"
    suffix = ".exe" if os.name == "nt" else ""
    direct = build/("triplex_tilt"+suffix)
    fixtures = {f: build/("host_"+f+suffix) for f in FAMILIES}
    names = {k for _, _, group in GROUPS for k in group}
    for binary in fixtures.values():
        listed = subprocess.check_output([binary, "--cases"], text=True, timeout=10).splitlines()
        require({s for s in listed if s.startswith("tilt")} == names, "fixture coverage")
    for binary, argv in [(direct, ["nominal", "--states", "--summary"]),
                         (direct, ["nominal", "--stride", "2", "--states"]),
                         *((bin_path, ["cold", "--states"]) for bin_path in fixtures.values())]:
        rejected = subprocess.run([binary, *argv], capture_output=True, timeout=20)
        require(rejected.returncode == 2 and not rejected.stdout, ("invalid mode", argv))
    rows = []
    for arguments, count, group in GROUPS:
        ref = subprocess.run([direct, *arguments.split(), "--states"], capture_output=True, timeout=120)
        require(ref.returncode == (3 if count < 27600 else 0) and
                f" frames={count} " in ref.stderr.decode("ascii"), (arguments, ref.stderr[:200]))
        audit(ref.stdout, count)
        for case, committed in group.items():
            expected = ref.stdout[:STATE.size*committed]
            record = dict(case=case, direct_args=arguments, direct_frames=count,
                          committed=committed, bytes_per_frame=STATE.size)
            for family, binary in fixtures.items():
                sample = subprocess.run([binary, case, "--states"], check=True, capture_output=True, timeout=120)
                message = sample.stderr.decode("ascii")
                require(message.startswith(f"PASS {case} fixture={FAMILIES[family][1]} committed={committed} "),
                        (case, family, message))
                problem = mismatch(expected, sample.stdout)
                require(problem is None, (case, family, problem))
                record[family+"_sha256"] = hashlib.sha256(sample.stdout).hexdigest()
            record["direct_prefix_sha256"] = hashlib.sha256(expected).hexdigest()
            if streams:
                with (streams/(case+".bin")).open("xb") as stream:
                    stream.write(expected)
            rows.append(record)
    require(len(rows) == len(names) == 19, "coverage")
    if dest:
        with dest.open("x", encoding="ascii", newline="") as stream:
            writer = csv.DictWriter(stream, list(rows[0]), lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    print("PASS paired state streams", len(rows), "cases", len(GROUPS), "direct runs",
          sum(r["committed"] for r in rows), "commits per fixture, 53 fields per frame.")
    print("Same host build, shared SIL physics and computation. No RTOS or independent dynamics oracle.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("build", type=Path)
    p.add_argument("--out", type=Path, help="New CSV for scenario hashes only")
    p.add_argument("--streams", type=Path, help="Retain verified prefixes in a new external directory")
    args = p.parse_args()
    run(args.build.resolve(strict=True), args.out, args.streams)
