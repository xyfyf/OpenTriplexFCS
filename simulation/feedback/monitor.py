# SPDX-License-Identifier: GPL-3.0-or-later
"""One offline lane. Inputs are local transmissions, a readback and its quality."""
from dataclasses import dataclass
import math

MAX_AGE = 5
STATIONS = 6


@dataclass(frozen=True)
class Proposal:
    frame: int
    generation: int
    thrust: tuple  # N, in station order


@dataclass(frozen=True)
class Sample:
    stamp: int  # measurement boundary. Interval k ends at boundary k+1.
    counts: tuple  # half-newton counts, not continuous plant values
    valid: bool = True
    trusted_time: bool = True


class Shadow:
    """A diagnostic only. No output is connected to a lane or a receiver."""

    def __init__(self, aligned):
        self.aligned = aligned
        self.now = 0
        self.generation = None
        self.history = {}
        self.watermark = -1
        self.clear()

    def clear(self):
        self.previous = None
        self.decay = [0]*STATIONS
        self.low = [0]*STATIONS

    def tick(self, now, proposal, sample):
        """Return a suspected-station mask, or None for no valid comparison.

        At boundary now, only the local proposal from now-1 may be appended.
        Samples stamped s use proposal s-1 in the aligned comparison.
        """
        if type(now) is not int or now != self.now+1:
            raise ValueError("non-contiguous observer clock")
        self.now = now
        if proposal is None:
            self.history.clear()
            self.clear()
            return None
        if (type(proposal.frame) is not int or proposal.frame != now-1 or
                type(proposal.generation) is not int or proposal.generation < 1 or
                len(proposal.thrust) != STATIONS or
                any(type(x) not in (int, float) or not math.isfinite(x) or
                    not 0 <= x <= 7000 for x in proposal.thrust)):
            raise ValueError("invalid local proposal")
        if proposal.generation != self.generation:
            self.generation = proposal.generation
            self.history.clear()
            self.clear()
        self.history[proposal.frame] = proposal.thrust
        self.history.pop(proposal.frame-MAX_AGE-1, None)
        if (sample is None or sample.valid is not True or sample.trusted_time is not True or
                type(sample.stamp) is not int or not 0 <= now-sample.stamp <= MAX_AGE or
                sample.stamp <= self.watermark or len(sample.counts) != STATIONS or
                any(type(x) is not int or not 0 <= x <= 14000 for x in sample.counts)):
            self.clear()
            return None
        stamp = sample.stamp
        self.watermark = stamp
        selected = stamp-1 if self.aligned else now-1
        request = self.history.get(selected)
        if self.previous is None or self.previous.stamp+1 != stamp or request is None:
            self.clear()
            self.previous = sample
            return None

        # Adapt the two loss screens in mission11.cpp to a lane's own proposal.
        # Both tests see quantized readback. No assumption of adoption is verified.
        mask = 0
        for j, goal in enumerate(request):
            before, measured = self.previous.counts[j]*.5, sample.counts[j]*.5
            change = goal-before
            lower = before + change*(.222 if change < 0 else .019)
            dropping = goal > 300 and measured < lower-4 and measured < before-3
            self.decay[j] = min(3, self.decay[j]+1) if dropping else 0
            sustained = goal > 300 and measured < goal*.25
            self.low[j] = min(18, self.low[j]+1) if sustained else 0
            if self.low[j] == 18 or (self.decay[j] == 3 and measured < .90*goal and measured < 3400):
                mask |= 1 << j
        self.previous = sample
        return mask
