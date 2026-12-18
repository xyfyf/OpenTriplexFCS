# SPDX-License-Identifier: GPL-3.0-or-later
"""Hand-built samples for descent metrics, independent of any worker or saved run."""
import base64
import csv
import io
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import unittest

if __package__:
    from . import metrics
else:
    import metrics


def packet(lane, frame, generation, thrust):
    proposal = [0.]*6 + [1.] + [0.]*6 + [1.225, 0.] + list(thrust) + [0.]*10
    copies = bytearray()
    for path in (0, 1):
        data = struct.pack(">4s4BIII31d", b"OT12", 1, lane, path, 0, generation, frame,
                           frame*5000 + 3200, *proposal)
        crc = 0xffffffff
        for x in data:
            crc ^= x
            for _ in range(8):
                crc = (crc >> 1) ^ (0x82f63b78 if crc & 1 else 0)
        copies.extend(data + struct.pack(">I", crc ^ 0xffffffff))
    return base64.b64encode(copies).decode("ascii")


BASE = (4000.,)*6
LOSS = dict(kind="station-loss", stations=1, start=1, end=2)


def sample(k, *, status=1, down=0., speed=(0., 0., 0.), angles=(0., 0., 0.), limits=0,
           proposals=(BASE, BASE, BASE), actual=BASE, request=BASE, winners=(0,)*10,
           reboot=0, generation=(1, 1, 1), diagnosis=(0, 0, 0), target=1.5,
           errors=((0.,)*4,)*3):
    state = [k + int(status != 3), status, limits, 0., 0., down, *speed, 1.] + [0.]*9
    state += list(actual) + [0.]*11 + list(angles)
    item = dict(frame=k, plant=state, status=[], wire=[], descent=[], allocation=[], end=[],
                command=list(request) + [0.]*10)
    row = dict(frame=k, limits=limits, height_m=-down, down_mps=speed[2], roll_rad=angles[0],
               pitch_rad=angles[1], reboot=reboot, sent=0, applied=0, allocation_limited=0,
               peak_force_residual_n=0., peak_moment_residual_nm=0.)
    for i, thrust in enumerate(proposals):
        if thrust is None:
            item["status"].append(1)
            item["wire"].append("")
            item["descent"].append(None)
            item["allocation"].append(None)
            continue
        item["status"].append(0)
        item["wire"].append(packet(i, k, generation[i], thrust))
        item["descent"].append([0, 0, diagnosis[i], 0, 0., 0., 0., 0., target if diagnosis[i] else 0.])
        row["sent"] |= 1 << i
        flags = sum(1 << j for j, (v, limit) in enumerate(zip(errors[i], (150, 150, 150, 50)))
                    if abs(v) > limit)
        item["allocation"].append([flags, 0., 0., 0., 0., *errors[i]])
        if flags:
            row["allocation_limited"] |= 1 << i
        row["peak_force_residual_n"] = max(row["peak_force_residual_n"], abs(errors[i][0]))
        row["peak_moment_residual_nm"] = max(row["peak_moment_residual_nm"], *map(abs, errors[i][1:]))
    for j, winner in enumerate(winners):
        votes = 7 if winner != 3 else 0
        if votes:
            row["applied"] |= 1 << j
        row[f"votes{j}"], row[f"winner{j}"] = votes, winner
        item["end"].append([7, 7, votes, winner] + [0]*9 + [request[j] if j < 6 else 0., 0.])
    row["held"] = row["applied"] ^ 1023
    row["off_vector"] = int(bool(row["sent"]) and request not in proposals)
    return item, row


class Metrics(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name).resolve()

    def write(self, samples, status="HORIZON", mode="local", events=None):
        case = dict(frames=len(samples), events=events or [],
                    expect=dict(attempts=len(samples), status=status))
        if mode:
            case["descent"] = mode
        with (self.folder / "trace.jsonl").open("w", encoding="ascii") as records, \
                (self.folder / "summary.csv").open("w", encoding="ascii", newline="") as summary:
            writer = csv.DictWriter(summary, fieldnames=samples[0][1], lineterminator="\n")
            writer.writeheader()
            for item, row in samples:
                if not mode:
                    item.pop("descent", None)
                records.write(json.dumps(item) + "\n")
                writer.writerow(row)
        return case

    def result(self, samples, **options):
        return metrics.measure(self.folder, self.write(samples, **options))

    def test_crossing_components_and_residual_union(self):
        first = sample(0, down=.5, speed=(2., 0., 1.), angles=(-.5, .1, -.2), limits=9,
                       errors=((150., -150., 150., -50.), (151., 0., -155., 52.),
                               (-152., 0., 156., -51.)))
        last = sample(1, status=2, down=1., speed=(0., 4., 3.), angles=(.1, -.45, .9), limits=6,
                      errors=((0., -160., 0., 50.), (0., 0., 0., 0.), (0., 0., 0., 0.)))
        m = self.result([first, last], status="GROUND")
        self.assertEqual(tuple(m), metrics.FIELDS)
        for key in m:
            self.assertRegex(key, r"^[a-z][a-z0-9_]*$")
        self.assertTrue(all(v is None or (type(v) in (int, float) and math.isfinite(v))
                            for v in m.values()))
        self.assertEqual((m["attempts"], m["steps"]), (2, 2))
        self.assertAlmostEqual(m["crossing_s"], .0075)
        self.assertEqual(m["down_mps"], 2.)
        self.assertAlmostEqual(m["horizontal_mps"], math.sqrt(5.))
        self.assertEqual([m[f"peak_abs_{k}_rad"] for k in metrics.ANGLES], [.5, .45, .9])
        self.assertEqual([m[k + "_limit_frames"] for k in metrics.LIMITS], [1, 1, 1, 1, 0])
        self.assertEqual(m["limits_frames"], 2)
        self.assertEqual([m[k] for k in metrics.RESIDUAL], [152., 160., 156., 52.])
        self.assertEqual([m[k + "_residual_frames"] for k in metrics.AXES], [1]*4)
        self.assertEqual(m["allocation_limited_frames"], 2)

    def test_switch_and_per_endpoint_clipping(self):
        # Both lanes move healthy station 1 by 800 N. Switching from lane
        # 0 to 1 asks that receiver for a 900 N step, while station 0 fails.
        prior = sample(0, proposals=(BASE, (4000., 4100., *BASE[2:]), BASE))
        offered = ((0., 4800., *BASE[2:]), (0., 4900., *BASE[2:]), (0., 4800., *BASE[2:]))
        for mode in ("local", "endpoint"):
            clipped = mode == "endpoint"
            command = (3200., 4800., *BASE[2:]) if clipped else offered[1]
            last = sample(1, status=4, proposals=offered, request=command, winners=(0, 1)+(0,)*8,
                          diagnosis=(1, 1, 1), actual=(3500., 4075., *BASE[2:]))
            m = self.result([prior, last], mode=mode, events=[LOSS])
            self.assertEqual(m["healthy_mask"], 62)
            self.assertEqual(m["peak_lane_healthy_step_n"], 800.)
            self.assertEqual(m["peak_request_healthy_step_n"], 800. if clipped else 900.)
            self.assertEqual(m["peak_request_step_n"], 800. if clipped else 4000.)
            self.assertEqual(m["peak_actual_healthy_step_n"], 75.)
            self.assertEqual(m["switch_over_800_n_station_frames"], int(not clipped))
            self.assertEqual((m["source_switches"], m["source_switch_frames"]), (1, 1))
            self.assertEqual((m["clipped_station_frames"], m["off_vector_frames"]),
                             (2, 1) if clipped else (0, 0))
            self.assertEqual([m[f"station{j}_clipped_frames"] for j in range(6)],
                             [int(clipped)]*2 + [0]*4)
            for i in range(3):
                self.assertEqual([m[f"lane{i}_{key}"] for key in
                                  ("confirm_frame", "station_mask", "target_down_mps")], [1, 1, 1.5])

    def test_gap_preserves_anchors_and_restart_clears_only_history(self):
        changed = (0., 5100., *BASE[2:])
        samples = [sample(0), sample(1, proposals=(None,)*3, winners=(3,)*10),
                   sample(2, proposals=(changed,)*3, request=changed, winners=(1,)*10,
                          diagnosis=(1, 1, 1)),
                   sample(3, status=4, generation=(2, 1, 1), reboot=1, winners=(1,)*10,
                          proposals=((0., 0., *BASE[2:]), changed, changed), request=changed,
                          diagnosis=(8, 1, 1), target=2.)]
        m = self.result(samples, mode="direct", events=[LOSS])
        self.assertEqual(m["held_frames"], 1)
        self.assertEqual((m["source_switches"], m["source_switch_frames"]), (6, 1))
        self.assertEqual(m["switch_over_800_n_station_frames"], 2)
        self.assertEqual(m["peak_lane_healthy_step_n"], 1100.)
        self.assertEqual((m["lane0_confirm_frame"], m["lane0_station_mask"],
                          m["lane0_target_down_mps"]), (2, 1, 1.5))
        self.assertEqual((m["lane0_confirmations"], m["lane0_wrong_station_frames"]), (2, 1))

    def test_coast_usage_wrong_station_and_recovered_loss(self):
        samples = [sample(0), sample(1, diagnosis=(1, 1, 1)),
                   sample(2, proposals=(None, BASE, BASE), winners=(1,)*10, diagnosis=(0, 1, 1)),
                   sample(3, diagnosis=(1, 1, 1)), sample(4, reboot=1, generation=(2, 1, 1)),
                   sample(5, diagnosis=(8, 0, 0), generation=(2, 1, 1)),
                   sample(6, status=4, diagnosis=(8, 0, 0), generation=(2, 1, 1))]
        for item, _ in samples:
            item["coast"] = [[1, 1, 0, 0., 0.] for _ in range(3)]
        samples[1][0]["coast"][0][2] = 1
        case = self.write(samples, mode="endpoint", events=[LOSS])
        case.update(coast_ms=500, confirm_frames=6)
        m = metrics.measure(self.folder, case)
        self.assertEqual(m["lane0_coast_frame"], 1)
        self.assertIsNone(m["lane1_coast_frame"])
        # A gap does not trigger a fresh confirmation. A restart does.
        self.assertEqual((m["lane0_confirmations"], m["lane0_wrong_station_frames"]), (2, 2))
        self.assertEqual(m["lane0_station_mask"], 1)
        self.assertEqual((m["lane1_confirmations"], m["lane1_wrong_station_frames"]), (1, 0))
        samples[2][0]["coast"][0][2] = 1
        self.write(samples, mode="endpoint", events=[LOSS])
        with self.assertRaises(ValueError):
            metrics.measure(self.folder, case)

    def test_wrong_reconfirmation_can_cut_a_healthy_station(self):
        wrong = (*BASE[:3], 0., *BASE[4:])
        samples = [sample(0, diagnosis=(1, 1, 1)),
                   sample(1, reboot=1, generation=(2, 1, 1), winners=(1,)*10),
                   sample(2, status=4, generation=(2, 1, 1), winners=(1,)*10,
                          diagnosis=(8, 0, 0), proposals=(wrong, BASE, BASE))]
        m = self.result(samples, mode="endpoint", events=[LOSS])
        self.assertEqual(m["peak_lane_healthy_step_n"], 4000.)
        self.assertEqual(m["peak_request_healthy_step_n"], 0.)
        self.assertEqual(m["lane0_confirmations"], 2)
        self.assertEqual(m["lane0_wrong_station_frames"], 1)

    def test_switch_at_exact_binary64_clip_endpoint(self):
        old = (3300.02, *BASE[1:])
        new = (old[0]+800., *BASE[1:])
        self.assertGreater(new[0]-old[0], 800.)  # subtraction rounds up
        m = self.result([sample(0, proposals=(old,)*3, request=old),
                         sample(1, status=4, proposals=(new,)*3, request=new,
                                winners=(1,)+(0,)*9)], mode="endpoint")
        self.assertEqual(m["source_switches"], 1)
        self.assertEqual(m["switch_over_800_n_station_frames"], 0)
        self.assertEqual(m["clipped_station_frames"], 0)

    def test_only_bounded_streaming_reads(self):
        class Guard(io.BytesIO):
            def read(self, size=-1):
                if not 0 <= size <= 32769:
                    raise AssertionError("unbounded read")
                return super().read(size)

            def readline(self, size=-1):
                if not 0 <= size <= 32769:
                    raise AssertionError("unbounded line")
                return super().readline(size)

        case = self.write([sample(0), sample(1, status=4)])
        streams = [Guard((self.folder / name).read_bytes()) for name in metrics.FILES]
        self.assertEqual(metrics._measure(*streams, case), metrics.measure(self.folder, case))

    @unittest.skipIf(os.name == "nt", "POSIX links")
    def test_linked_source_rejected(self):
        case = self.write([sample(0, status=4)])
        alias = self.folder / "alias"
        alias.symlink_to(self.folder, target_is_directory=True)
        with self.assertRaises(ValueError):
            metrics.measure(alias, case)

    def test_numeric_and_horizon_never_invent_crossings(self):
        held = dict(down=.1, limits=31, proposals=(None,)*3, winners=(3,)*10)
        m = self.result([sample(0, **held), sample(1, status=3, **held)], status="NUMERIC")
        self.assertEqual((m["attempts"], m["steps"], m["limits_frames"], m["held_frames"]),
                         (2, 1, 2, 2))
        self.assertTrue(all(m[k] is None for k in metrics.CROSSING + metrics.DIAG))
        self.assertTrue(all(m[k + "_limit_frames"] == 2 for k in metrics.LIMITS))
        m = self.result([sample(0, status=4)], mode=None)
        self.assertEqual(m["healthy_mask"], 63)
        self.assertTrue(all(m[k] is None for k in metrics.CROSSING + metrics.DIAG + metrics.STEPS))

    def test_temporary_and_multiple_losses(self):
        events = [dict(LOSS, stations=5), dict(LOSS, stations=12), dict(kind="restart", lanes=2)]
        self.assertEqual(metrics.healthy_mask(dict(events=events)), 50)
        self.assertEqual(metrics.healthy_mask(dict(events=[dict(LOSS, stations=63)])), 0)
        m = self.result([sample(0), sample(1, status=4, diagnosis=(1, 0, 0), target=0.)],
                        mode="isolate", events=events)
        self.assertEqual(m["lane0_confirm_frame"], 1)
        self.assertIsNone(m["lane0_target_down_mps"])
        self.assertIsNone(m["lane1_confirm_frame"])
        self.assertEqual(m["peak_lane_healthy_step_n"], 0.)

    def test_inconsistent_malformed_and_extra_input(self):
        for key, value in (("frame", 2), ("held", 1), ("limits", 8), ("off_vector", 1),
                           ("peak_moment_residual_nm", 1), ("winner1", 2), ("height_m", "nan")):
            item, row = sample(0, status=4)
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.result([(item, dict(row, **{key: value}))])
        for file in metrics.FILES:
            for content in (b"", b"x"*32769, b"\n"):
                case = self.write([sample(0, status=4)])
                path = self.folder / file
                path.write_bytes(path.read_bytes() + content if content == b"\n" else content)
                with self.assertRaises(ValueError):
                    metrics.measure(self.folder, case)
        with self.assertRaises(ValueError) as error:
            metrics.measure(self.folder / "unpublished", case)
        self.assertNotIn("unpublished", str(error.exception))
        with self.assertRaises(ValueError):
            self.result([sample(0, status=2, down=.74)], status="GROUND")
        with self.assertRaises(ValueError):
            self.result([sample(0, status=4, angles=(math.nan, 0., 0.))])


if __name__ == "__main__":
    unittest.main()
