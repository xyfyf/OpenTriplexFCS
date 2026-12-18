# SPDX-License-Identifier: GPL-3.0-or-later
"""Private subprocess driver for a single simulation. No global commit decision."""
import base64
import json
from contextlib import ExitStack, suppress
from pathlib import Path
import struct
import subprocess
import sys

from profile13 import ENDS, LANES, PERIOD, RELEASE, Stimulus, lane_index, load, require

HELLO = struct.Struct("=3I")
PLANT = struct.Struct("=3I36d")
LANE = struct.Struct("=4I12d272s272s")
EVIDENCE = struct.Struct("=4I5d")
COAST = struct.Struct("=3I2d")
LOCAL = struct.Struct("=Id")
RATE = struct.Struct("=7I2d")
END = struct.Struct("=13I2d")
ACT = struct.Struct("=2I6I16d")
SAMPLE = struct.Struct("=2I4d")
NODES = ("lane", "end", "plant")
ABI = 0xD3070000


class Worker:
    def __init__(self, stack, binary, role, index, generation=0, first=0):
        require(role in NODES, "unknown worker")
        self.p = subprocess.Popen([binary, role], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        stack.callback(self.close)
        self.send(HELLO.pack(ABI | index, generation, first))

    def send(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def read(self, record):
        data = self.p.stdout.read(record.size)
        require(len(data) == record.size, "worker stopped before completing its reply")
        return data

    def close(self):
        if self.p is None:
            return
        process, self.p = self.p, None
        with suppress(BrokenPipeError):
            process.stdin.close()
        try:
            code = process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise ValueError("worker did not exit") from None
        finally:
            process.stdout.close()
        require(code == 0, f"worker exit {code}")


def route(k, stim, transmissions, pending, latch_us, prior_rx):
    """Copies in transit survive a sender restart. Sort by physical arrival.
    Each independent receiver sees only its own local arrival timestamp."""
    for i, pair in enumerate(transmissions):
        for j, packet in enumerate(pair):
            delays = [100 + 100 * j] * 10
            cut = set()
            for e in stim["routes"]:
                if not e["lanes"] & (1 << i) or e["path"] != "ab"[j]:
                    continue
                if e["kind"] == "path-drop":
                    cut.update(ENDS)
                elif e["kind"] == "receiver-cut":
                    cut.add(e["receiver"])
                else:
                    delays[e["receiver"]] += e["extra_us"]
            for end in ENDS:
                if end in cut:
                    continue
                require(delays[end] <= 10200, "combined delay out of bounds")
                when = k * PERIOD + RELEASE - stim["tx"][i] + delays[end]
                pending[end].append((when, i, j, packet))
    # The physical latch includes arrivals exactly at the cutoff. Defer
    # every later copy to a subsequent decision, even if its OT12 timestamp
    # would be valid. In legacy mode use the whole half-open frame.
    cutoff = k * PERIOD + (latch_us or PERIOD - 1)
    messages = []
    for end in ENDS:
        queue = pending[end]
        queue.sort()
        ready = []
        for when, i, j, packet in queue:
            if when > cutoff:
                break
            # A copy deferred across the boundary was stamped when it
            # arrived, before the receiver's next clock update.
            offsets = prior_rx if when < k * PERIOD else stim["rx"]
            ready.append((when + offsets[end], i, j, packet))
        del queue[:len(ready)]
        # A negative offset step at a frame boundary can reverse the
        # local time order of two delayed copies. Give the inbox a stable
        # order by its own timestamps after physical availability filtering.
        ready.sort(key=lambda copy: copy[0])
        encoded = (HELLO.pack(i, j, stamp) + pkt for stamp, i, j, pkt in ready)
        messages.append(struct.pack("=2I", k, len(ready)) + b"".join(encoded))
    return messages


def simulate(binary, case):
    clock = Stimulus(case)
    generation = [1] * 3
    pending = [[] for _ in ENDS]
    latch_us = case.get("latch_us", 0)
    prior_rx = [0] * 10
    with ExitStack() as stack:
        plant = Worker(stack, binary, "plant", case["frames"], latch_us, case.get("thrust_tau_ms", 0))
        state = plant.read(PLANT)
        starts = [Worker(stack, binary, "lane", lane_index(case, i), 1, 0) for i in LANES]
        bridge = ("strict", "one-frame", "two-clean").index(case.get("gap_policy", "strict"))
        limit = int(case.get("descent") == "endpoint")
        receivers = [Worker(stack, binary, "end", i, bridge, limit) for i in ENDS]
        for k in range(case["frames"]):
            stim = clock.frame(k)
            for i in LANES:
                if stim["start"] & (1 << i):
                    starts[i].close()
                    generation[i] += 1
                    starts[i] = Worker(stack, binary, "lane", lane_index(case, i), generation[i], k)
                if not stim["paused"] & (1 << i):
                    # Body, feedback and synthetic pressure only. No global ballot,
                    # truth-based aircraft limits, other lanes or endpoint state.
                    flags = stim["flags"][i] | (8 if case.get("height_check") else 0)
                    flags |= 32 if case.get("climb_feedforward") else 0
                    flags |= 64 if case.get("rate_guard") else 0
                    flags |= 128 if case.get("inertial_guard") else 0
                    flags |= 256 if case.get("dual_window") else 0
                    starts[i].send(SAMPLE.pack(k, flags, *stim["bias"][i])
                                   + state[HELLO.size:HELLO.size + 33 * 8])
            sent, statuses, sources, raw, filters = [], [], [], [], []
            allocation, inertial = [], []
            diagnostics = [None] * 3
            coast = [(0, 0, 0, 0., 0.)] * 3
            local = [None] * 3
            backups = [(0, 0, 0, 0, 0, 0, 0, 0., 0.)] * 3
            for i in LANES:
                if stim["paused"] & (1 << i):
                    statuses.append(5)
                    sources.append(0)
                    raw.append(0.)
                    filters.append([0., 0.])
                    allocation.append(None)
                    inertial.append([0, 0.])
                    sent.append(())
                else:
                    code, source, limited, quality, down, p, v, accel, *effort, a, b = LANE.unpack(
                        starts[i].read(LANE))
                    if "descent" in case:
                        detail = EVIDENCE.unpack(starts[i].read(EVIDENCE))
                        if not code:
                            diagnostics[i] = detail
                        if "coast_ms" in case:
                            coast[i] = COAST.unpack(starts[i].read(COAST))
                        if case.get("coast_control"):
                            used, value = LOCAL.unpack(starts[i].read(LOCAL))
                            require(used in (0, 1) and (used or value == 0.), "invalid local bound")
                            if used:
                                local[i] = value
                        if case.get("rate_backup"):
                            backups[i] = RATE.unpack(starts[i].read(RATE))
                    inertial.append([quality, accel])
                    allocation.append([limited, *effort] if code == 0 else None)
                    statuses.append(code)
                    sources.append(source)
                    raw.append(down)
                    filters.append([p, v] if code != 1 else [0., 0.])
                    sent.append(() if code else (a, b))
            messages = route(k, stim, sent, pending, latch_us, prior_rx)
            prior_rx = stim["rx"]
            for receiver, message in zip(receivers, messages):
                receiver.send(message)
            replies = [END.unpack(r.read(END)) for r in receivers]
            # Unconditional wiring: each actuator gets its own local output.
            # No check of remote ballots can suppress or replace a slice.
            command = [r[-2] for r in replies[:6]] + [r[-1] for r in replies[:6]]
            command.extend(r[-2] for r in replies[6:])
            plant.send(ACT.pack(k, stim["failed"], *stim["caps"], *command))
            state = plant.read(PLANT)
            result = PLANT.unpack(state)
            yield {"frame": k, "status": statuses,
                   **({"descent": diagnostics} if "descent" in case else {}),
                   **({"coast": coast} if "coast_ms" in case else {}),
                   **({"coast_control": local} if case.get("coast_control") else {}),
                   **({"rate_backup": backups} if case.get("rate_backup") else {}),
                   "height_source": sources, "primary_down": raw, "nav_down": filters,
                   "wire": [base64.b64encode(b"".join(pair)).decode("ascii") for pair in sent],
                   "allocation": allocation, "inertial": inertial,
                   "end": replies, "command": command, "plant": result,
                   "pending": sum(map(len, pending))}
            if result[1] != 1:
                break


def main():
    if len(sys.argv) != 3:
        return 2
    try:
        with Path(sys.argv[2]).open("rb") as source:
            case = load(source.read(131073))
        for record in simulate(Path(sys.argv[1]).resolve(), case):
            print(json.dumps(record, separators=(",", ":"), allow_nan=False))
    except (OSError, ValueError, RecursionError, subprocess.SubprocessError, struct.error) as error:
        # Exceptions can carry a private file name or a traceback. Keep the
        # coordinator diagnostic local and avoid echoing user-supplied text.
        print("Simulation interrupted:", type(error).__name__, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
