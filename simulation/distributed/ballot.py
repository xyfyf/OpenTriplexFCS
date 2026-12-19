# SPDX-License-Identifier: GPL-3.0-or-later
"""Read OT12 bytes and recompute ballots and individual effector commands.
No calls to the simulator, C++ voter or event router."""
import base64
from itertools import combinations
import math
import struct

from profile13 import LANES, PERIOD, RELEASE, require


def crc_entry(n):
    for _ in range(8):
        n = (n >> 1) ^ (0x82F63B78 if n & 1 else 0)
    return n


TABLE = tuple(map(crc_entry, range(256)))


def crc32c(data):
    c = 0xffffffff
    for b in data:
        c = (c >> 8) ^ TABLE[(c ^ b) & 255]
    return c ^ 0xffffffff


def decode(text, lane, generation, k):
    data = base64.b64decode(text, validate=True)
    require(len(data) == 544, "expected two OT12 packets")
    for path in (0, 1):
        pkt = data[path * 272:(path + 1) * 272]
        require(struct.unpack(">4s4BIII", pkt[:20]) ==
                (b"OT12", 1, lane, path, 0, generation, k, k * PERIOD + RELEASE),
                "invalid packet origin, generation or time")
        require(int.from_bytes(pkt[-4:], "big") == crc32c(pkt[:-4]), "OT12 CRC mismatch")
    require(data[20:268] == data[292:540], "copies disagree")
    a = struct.unpack(">31d", data[20:268])
    require(all(map(math.isfinite, a)) and
            max(map(abs, a[:3])) <= 20000 and max(map(abs, a[3:6])) <= 300 and
            .999 <= sum(v * v for v in a[6:10]) <= 1.001 and max(map(abs, a[10:13])) <= 20 and
            .7 <= a[13] <= 1.5 and 0 <= a[14] <= 200 and
            all(0 <= t <= 7000 for t in a[15:21]) and
            all(0 <= t <= math.pi / 2 for t in a[21:27]) and
            max(map(abs, a[27:])) <= .6, "invalid OT12 proposal")
    return a


def metric(a, b):
    """No edge between incompatible proposals. Keep binary64 score order
    for close ties. Position and rates constrain edges but do not rank them."""
    q, p = a[6:10], b[6:10]
    # Python 3.12+ sum uses a compensated algorithm for floats. The
    # protocol uses a left fold to keep comparisons at a threshold stable.
    def dot(x, y):
        result = 0.
        for i, j in zip(x, y):
            result += i * j
        return result

    cosine = dot(q, p)
    if cosine * cosine < (.9998 * .9998) * dot(q, q) * dot(p, p):
        return None
    for offset, limit in ((0, .35), (3, .2), (10, .04)):
        if any(abs(a[j] - b[j]) > limit for j in range(offset, offset + 3)):
            return None
    score = 0.
    for j in range(15, 21):
        t, angle = a[j] - b[j], a[j + 6] - b[j + 6]
        if abs(t) > 250 or abs(angle) > .045:
            return None
        score += t * t + 1e7 * angle * angle
    dynamic = max(1., .5 * max(s[13] * s[14] * s[14] for s in (a, b)))
    for i in range(27, 31):
        delta = a[i] - b[i]
        if abs(delta) > .25 or abs(delta) * dynamic > 142:
            return None
        score += 1e7 * delta * delta
    return score


def edges(offers):
    pairs = {}
    for i, j in combinations(sorted(offers), 2):
        distance = metric(offers[i], offers[j])
        if distance is not None:
            pairs[i, j] = distance
    return pairs


def pick(pairs, allowed):
    choices = {pair: dist for pair, dist in pairs.items()
               if all((1 << src) & allowed for src in pair)}
    if not choices:
        return 0, 3, 0
    if len(choices) == 3:
        scores = [sum(d for p, d in choices.items() if i in p) for i in LANES]
        return 7, scores.index(min(scores)), 3
    # Tie break by pair indices. With two edges use the shared vertex.
    best = min(choices, key=lambda p: (choices[p], p))
    winner = min(set.intersection(*(set(p) for p in choices)))
    return sum(1 << s for s in best), winner, len(choices)


class Witness:
    """One reference state machine per destination. No global state repair."""
    def __init__(self, index, policy="strict", limit_step=False):
        self.index = index
        self.limit_step = limit_step
        self.boot = [1, 1, 1]
        self.excluded = set()
        self.since = [None] * 3
        self.output = [2400. * 9.80665 / 6 if index < 6 else 0., 0.]
        self.holds = 0
        self.policy = policy
        self.last = None
        self.complete = 0
        self.gap_at = None
        self.revalidated = False

    def decision(self, k, seen, late, boots, offers, pairs, deferred):
        clean = not self.excluded
        # The arrival calendar knows which packets reached this endpoint
        # after its previous cutoff, with locally valid age and generation.
        # Count only those from missing lanes. They must never add a vote.
        drain = (self.policy == "two-clean" and self.gap_at == k - 1 and
                 late == len(deferred) and
                 all(i in self.excluded and boot == self.boot[i] for i, boot in deferred))
        changed = 0
        for i in LANES:
            if seen & (1 << i) and boots[i] != self.boot[i]:
                require(boots[i] > self.boot[i], "generation rollback")
                self.boot[i] = boots[i]
                self.since[i] = None
                changed |= 1 << i
            if (changed & (1 << i)) or not (seen & (1 << i)):
                self.excluded.add(i)
        if len(self.excluded) == 1 and seen == 7 and len(pairs) == 3:
            source = next(iter(self.excluded))
            if self.since[source] is None:
                self.since[source] = k
            if k - self.since[source] == 19:
                self.excluded.clear()
                self.since[source] = None
        else:
            self.since = [None] * 3
        self.revalidated = False
        if self.gap_at is not None:
            if (changed or (late and not drain) or seen != 7 or len(pairs) != 3 or
                    any(metric(self.last, offers[i]) is None for i in LANES)):
                self.gap_at = None
            elif k == self.gap_at + (1 if self.policy == "one-frame" else 3):
                self.revalidated = True
                self.gap_at = None
        elif (clean and not (changed or late) and self.complete >= 20 and
              ((self.policy == "one-frame" and seen.bit_count() < 2) or
               (self.policy == "two-clean" and seen.bit_count() == 1))):
            self.gap_at = k
        if self.revalidated:
            self.excluded.clear()
        eligible = seen & ~sum(1 << i for i in self.excluded)
        votes, winner, count = pick(pairs, eligible)
        if count == 3 and not (changed or late):
            self.complete += 1
            self.last = offers[winner]
        else:
            self.complete = 0
        if count == 1:
            self.excluded.update(i for i in LANES if (1 << i) & (eligible ^ votes))
        if count:
            self.holds = 0
            cmd = offers[winner][15:]
            j = self.index
            if j < 6:
                thrust = cmd[j]
                if self.limit_step:
                    prior = self.output[0]
                    thrust = max(prior - 800., min(thrust, prior + 800.))
                self.output = [thrust, cmd[j+6]]
            else:
                self.output = [cmd[12+j-6], 0.]
        else:
            self.holds += 1
        return [seen, eligible, votes, winner, late, 0, late, changed,
                sum(1 << i for i in self.excluded), self.holds, *self.boot, *self.output]
