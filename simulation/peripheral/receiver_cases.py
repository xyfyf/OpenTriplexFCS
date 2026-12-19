# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthetic OT12 copies and a separate, host-side decision witness."""

import base64
from dataclasses import dataclass
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
try:
    from ballot import Witness, decode, edges
finally:
    del sys.path[0]


COPY = struct.Struct(">3I272s")
REPORT = struct.Struct(">14I2d")
FIELDS = ("seen", "eligible", "votes", "selected", "rejected", "stale", "late",
          "generation_change", "blocked", "holds", "boot0", "boot1", "boot2",
          "primary", "secondary")
POLICIES = ("strict", "one-frame", "two-clean")
NORMAL = (3900., 3930., 3960.)
TILTS = (.02, 0., .04)


def seal(body):
    # Bitwise CRC-32C, independent of both the C++ and Python lookup tables.
    crc = 0xffffffff
    for byte in body:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82f63b78 if crc & 1 else 0)
    return body + struct.pack(">I", crc ^ 0xffffffff)


def packet(k, lane, path, boot, thrust, tilt):
    command = [thrust + 10 * j for j in range(6)]
    command += [tilt + .01 * (j + 1) for j in range(6)]
    command += [tilt + x for x in (-.3, -.1, .1, .3)]
    values = [0.] * 6 + [1.] + [0.] * 6 + [1.225, 0.] + command
    return seal(struct.pack(">4s4BIII31d", b"OT12", 1, lane, path, 0,
                            boot, k, k * 5000 + 3200, *values))


@dataclass(frozen=True)
class Frame:
    k: int
    batch: bytes
    expected: tuple
    reinspected: int = 0


class Scenario:
    """Model the specified surviving sources independently of the damaged bytes."""

    def __init__(self, name, index=0, limited=True, policy="strict"):
        self.name, self.index = name, index
        self.limited, self.policy = limited, policy
        self.frames = []
        self.restart()

    def restart(self):
        self.k = 0
        self.witness = Witness(self.index, self.policy, self.limited)

    def add(self, thrust=NORMAL, tilt=TILTS, *, boots=(1, 1, 1), delivered=7,
            damage=None, seen=None, rejected=0, stale=0, late=0, deferred=()):
        k = self.k
        self.k += 1
        copies, offers = [], {}
        for lane in range(3):
            if not delivered & (1 << lane):
                continue
            pair = [packet(k, lane, p, boots[lane], thrust[lane], tilt[lane]) for p in (0, 1)]
            offers[lane] = decode(base64.b64encode(b"".join(pair)), lane, boots[lane], k)
            for p, wire in enumerate(pair):
                copies.append((lane, p, k * 5000 + 3300 + 100 * p, wire))
        if damage:
            damage(copies)
        copies.sort(key=lambda copy: copy[2])
        batch = b"".join(COPY.pack(*copy) for copy in copies)
        seen = delivered if seen is None else seen
        expected = self.witness.decision(k, seen, late, boots, offers, edges(offers), deferred)
        # Witness handles timing rejects. Strict cases also specify the exact
        # number of non-timing rejects and stale boots injected on the wire.
        expected[4] += rejected
        expected[5] = stale
        self.frames.append(Frame(k, batch, tuple(expected), len(deferred)))


def switch(index, limited=True):
    case = Scenario(f"switch-{index}" if limited else "unlimited", index, limited)
    case.add()
    # Each lane adds exactly 800 N. A tilt change moves the medoid from
    # lane 0 to lane 2, making the selected request jump by 860 N.
    case.add((4700., 4730., 4760.), (0., .04, .02))
    case.add()  # exactly -800 N from the limited latch
    case.add((6500.,) * 3)
    for _ in range(2):
        case.add((1200., 3000., 6000.))  # six valid copies, no compatible pair
    case.add((6500.,) * 3)
    case.add((3100., 3300., 3500.))  # two edges, common vertex
    case.add((3100., 3300., 6000.))  # one pair isolates the outlier
    return case


def integrity():
    case = Scenario("integrity")

    def corrupt(copies):
        # Break path A for lane 0 and path B for lane 1. Duplicate a good
        # path A copy on lane 2. Each lane must still count only once.
        for i in (0, 3):
            *meta, wire = copies[i]
            copies[i] = (*meta, wire[:140] + bytes([wire[140] ^ 1]) + wire[141:])
        copies.append(copies[4])

    def conflict(copies):
        *meta, wire = copies[1]
        copies[1] = (*meta, seal(wire[:267] + bytes([wire[267] ^ 1])))

    def broken_pair(copies):
        for i in (2, 3):
            *meta, wire = copies[i]
            copies[i] = (*meta, wire[:-1] + bytes([wire[-1] ^ 1]))

    case.add(damage=corrupt, rejected=3)
    case.add(damage=conflict, seen=6, rejected=1)
    case.add(damage=broken_pair, seen=5, rejected=2)
    case.add()  # two blocked sources cannot recover each other
    return case


def restart():
    case = Scenario("restart")
    new = (2, 1, 1)

    def invalid_boot(copies):
        for i, value in enumerate((float("nan"), 7001.)):
            *meta, wire = copies[i]
            copies[i] = (*meta, seal(wire[:140] + struct.pack(">d", value) + wire[148:-4]))

    case.add()
    case.add(boots=new, damage=invalid_boot, seen=6, rejected=2)
    case.add(boots=new)
    case.add(seen=6, rejected=2, stale=2)  # old epoch with correct frame and CRC
    for _ in range(20):
        case.add(boots=new)
    case.add((6300.,) * 3, boots=new)
    case.add(boots=new, delivered=0)
    case.restart()  # open again in the same virtual RAM
    case.add((6300.,) * 3)
    return case


def ages():
    case = Scenario("age")

    def delay(copies):
        for i, delta in ((1, 1), (2, -101), (4, 101), (5, 1)):
            lane, path, arrival, wire = copies[i]
            copies[i] = (lane, path, arrival + delta, wire)

    case.add(damage=delay, seen=3, late=4)  # ages -1, 100, 200, 201 us
    for _ in range(20):
        case.add()
    return case


def gap(policy):
    case = Scenario(policy, policy=policy)
    for _ in range(20):
        case.add()
    case.add(delivered=1)
    if policy == "two-clean":
        def drain(copies):
            for lane in (1, 2):
                wire = packet(20, lane, 0, 1, NORMAL[lane], TILTS[lane])
                copies.append((lane, 0, 20 * 5000 + 3300, wire))
        case.add(damage=drain, late=2, deferred=((1, 1), (2, 1)))
    else:
        case.add()
    case.add()
    case.add()
    return case


def scenarios():
    return [*(switch(i) for i in range(10)), switch(0, False),
            integrity(), restart(), ages(), *(gap(p) for p in POLICIES)]
