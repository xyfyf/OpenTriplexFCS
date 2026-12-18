# SPDX-License-Identifier: GPL-3.0-or-later
"""Independent checks of the station-cap timeline, physical latch and replay."""
import argparse
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch

from execute import ABI, ACT, HELLO, PLANT, simulate
from profile13 import SCHEMA, Stimulus, load
from replay_lanes import ReplayError, replay

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
try:
    from simulation.reference import check, dynamics, effects
finally:
    sys.path.pop(0)

BINARY = None


def cap(start=1, end=3, stations=1, thrust_n=2500):
    return dict(kind="station-cap", start=start, end=end, stations=stations, thrust_n=thrust_n)


def loss(start=1, end=3, stations=1):
    return dict(kind="station-loss", start=start, end=end, stations=stations)


def scenario(events, n=6, **options):
    expected = dict(status="HORIZON", attempts=n, checkpoints=[dict(frame=0, check=dict(sent=7))])
    return load(json.dumps(dict(schema=SCHEMA, id="cap-check", frames=n, events=events,
                                expect=expected, **options)).encode("ascii"))


def advance(start, target, us, tau_ms):
    return target + (start - target) * math.exp(-us / (1000 * tau_ms))


class CapTimeline(unittest.TestCase):
    def test_ranges_and_schema(self):
        for value in (1, 6999):
            self.assertEqual(scenario([cap(thrust_n=value)])["events"][0]["thrust_n"], value)
        for value in (False, True, 0, -1, 7000, 2500., "2500", None):
            with self.subTest(thrust_n=value), self.assertRaises(ValueError):
                scenario([cap(thrust_n=value)])
        for event in (dict(loss(), kind="station-cap"), dict(cap(), lanes=1),
                      dict(loss(), thrust_n=100), cap(stations=0), cap(stations=64),
                      cap(stations=True), cap(stations=1.0)):
            with self.subTest(event=event), self.assertRaises(ValueError):
                scenario([event])

    def test_overlap_is_rejected_in_either_order(self):
        for first in (loss, cap):
            for second in (loss, cap):
                events = [first(1, 4, 33), second(3, 5, 48)]
                for order in (events, events[::-1]):
                    with self.subTest(events=order), self.assertRaisesRegex(ValueError, "overlapping"):
                        scenario(order)

    def test_distinct_stations_and_adjacent_transitions(self):
        events = [cap(1, 3, 33, 1), cap(2, 4, 4, 6999), loss(3, 4, 1),
                  cap(3, 4, 32, 2500), cap(4, 5, 1, 4000)]
        clock = Stimulus(scenario(events[::-1]))
        rows = [clock.frame(k) for k in range(6)]
        unrestricted = [7000]*6
        self.assertEqual([r["failed"] for r in rows], [0, 0, 0, 1, 0, 0])
        self.assertEqual([r["caps"] for r in rows], [
            unrestricted, [1, 7000, 7000, 7000, 7000, 1], [1, 7000, 6999, 7000, 7000, 1],
            [7000, 7000, 6999, 7000, 7000, 2500], [4000, 7000, 7000, 7000, 7000, 7000],
            unrestricted])
        for k, row in enumerate(rows):
            limits = check.thrust_caps([e for e in events if e["kind"] == "station-cap"], k)
            self.assertEqual(limits, tuple(row["caps"]))
            self.assertEqual(row["flags"], [0]*3)
            self.assertEqual(row["routes"], [])


class MotionReference(unittest.TestCase):
    def test_physical_ceiling_applies_to_both_targets(self):
        state = dynamics.initial()
        old = (5500.,) + dynamics.HOVER_REQUEST[1:]
        new = (1000.,) + old[1:]
        for latch in (0, 3200, 4999):
            for tau in (45, 250):
                with self.subTest(latch=latch, tau=tau):
                    result = dynamics.predict(state, new, 0, caps=[2000] + [7000]*5,
                                              latch_us=latch, previous_command=old, thrust_tau_ms=tau)
                    mid = advance(state[16], 2000., latch, tau)
                    self.assertAlmostEqual(result[16], advance(mid, 1000., 5000-latch, tau), places=9)
                    self.assertGreater(result[16], 2000.)
        for invalid in ([0]*6, [10]*5, [7001]*6, [True]*6, [2000.]*6):
            with self.subTest(caps=invalid), self.assertRaises(ValueError):
                dynamics.predict(state, new, 0, caps=invalid)
        with self.assertRaises(ValueError):
            dynamics.predict(state, new, 1, caps=[2000] + [7000]*5)

    def test_effects_preserves_request_distance(self):
        state = dynamics.initial()
        old = dynamics.HOVER_REQUEST
        alternative = (old[0]+100.,) + old[1:]
        options = dict(latch_us=3500, previous_command=old, thrust_tau_ms=125)
        normal = effects.difference(state, old, {1: alternative}, 0, **options)
        self.assertGreater(normal[1], 0.)
        limited = effects.difference(state, old, {1: alternative}, 0,
                                     caps=[2500]+[7000]*5, **options)
        self.assertEqual(limited, (100., 0., 0.))


class PlantProcess(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if BINARY is None:
            raise unittest.SkipTest("use --build to run process tests")

    def plant(self, frames, latch=3500, tau=125):
        data = HELLO.pack(ABI | len(frames), latch, tau) + b"".join(frames)
        return subprocess.run([BINARY, "plant"], input=data, capture_output=True, timeout=5)

    def test_cap_release_uses_saved_unclipped_request(self):
        # A new frame can change both its target ceiling and its request.
        sequence = [(1500, 5100.), (7000, 800.), (2000, 6200.), (7000, 2100.)]
        frames = [ACT.pack(k, 0, limit, *([7000]*5), thrust, *dynamics.HOVER_REQUEST[1:])
                  for k, (limit, thrust) in enumerate(sequence)]
        self.assertEqual(ACT.size, 160)
        for latch in (0, 3500, 4999):
            with self.subTest(latch=latch):
                result = self.plant(frames, latch)
                self.assertEqual(result.returncode, 0)
                samples = list(PLANT.iter_unpack(result.stdout))
                self.assertEqual(len(samples), len(frames)+1)
                previous = actual = dynamics.HOVER_REQUEST[0]
                for k, (limit, request) in enumerate(sequence):
                    actual = advance(actual, min(previous, limit), latch, 125)
                    actual = advance(actual, min(request, limit), 5000-latch, 125)
                    self.assertAlmostEqual(samples[k+1][19], actual, delta=2e-5)
                    previous = request

    def test_invalid_plant_input_cannot_be_hidden_by_a_cap(self):
        for mask, ceiling, thrust in ((0, 0, 3400.), (0, 7001, 3400.), (1, 1200, 3400.),
                                      (0, 1200, 7001.), (0, 1200, float("inf"))):
            with self.subTest(mask=mask, cap=ceiling, thrust=thrust):
                packet = ACT.pack(0, mask, ceiling, *([7000]*5), thrust, *dynamics.HOVER_REQUEST[1:])
                result = self.plant([packet])
                self.assertEqual((result.returncode, len(result.stdout)), (2, PLANT.size))

    def test_end_to_end_across_window_boundary_and_tampering(self):
        # Exercise a cap ending at the reference's 100-frame reset, followed
        # by a cap on another station and independent loss on a third.
        options = dict(n=106, latch_us=3500, thrust_tau_ms=125)
        case = scenario([cap(98, 100, 1, 2200), cap(100, 102, 32, 1700), loss(100, 101, 8)],
                        **options)
        clean = scenario([], **options)
        rows = list(simulate(BINARY, case))
        baseline = list(simulate(BINARY, clean))
        self.assertEqual(len(rows), 106)
        self.assertEqual(rows[:98], baseline[:98])
        for key in ("wire", "end", "command"):
            self.assertEqual(rows[98][key], baseline[98][key])
        self.assertGreater(rows[98]["command"][0], 2200.)
        self.assertGreater(rows[98]["plant"][19], 2200.)
        self.assertLess(rows[98]["plant"][19], baseline[98]["plant"][19])
        data = b"".join(json.dumps(r).encode("ascii")+b"\n" for r in rows)
        self.assertEqual(check.verify(case, io.BytesIO(data))["compared"], 106)
        with patch.object(effects, "difference", wraps=effects.difference) as compare:
            self.assertEqual(effects.report(case, io.BytesIO(data))["frames"], 106)
            self.assertEqual(compare.call_args_list[98].kwargs["caps"][0], 2200)
            self.assertEqual(compare.call_args_list[100].kwargs["caps"],
                             (7000, 7000, 7000, 7000, 7000, 1700))
            self.assertEqual(compare.call_args_list[102].kwargs["caps"], (7000,)*6)
        self.assertEqual(replay(BINARY, case, io.BytesIO(data)), hashlib.sha256(data).hexdigest())
        with self.assertRaisesRegex(ValueError, "frame 98"):
            check.verify(clean, io.BytesIO(data))
        with self.assertRaisesRegex(ReplayError, "frame 98 plant"):
            replay(BINARY, clean, io.BytesIO(data))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--build", type=Path)
    args, other = parser.parse_known_args()
    if args.build is not None:
        BINARY = args.build.resolve() / ("triplex_node.exe" if os.name == "nt" else "triplex_node")
    unittest.main(argv=[sys.argv[0], *other])
