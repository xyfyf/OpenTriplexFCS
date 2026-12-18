# SPDX-License-Identifier: GPL-3.0-or-later
"""Reconstruct the continuation events from the emitted samples."""

import csv
import math
from pathlib import Path
import subprocess
import sys


def read(binary, *args):
    result = subprocess.run([binary, *args], check=True, text=True, stdout=subprocess.PIPE)
    rows = list(csv.DictReader(result.stdout.splitlines()))
    assert rows and all(None not in r and None not in r.values() for r in rows)
    return rows


def mask(r):
    return (int(abs(float(r["roll_rad"])) > .4)
            + 2 * (abs(float(r["pitch_rad"])) > .4)
            + 4 * (abs(float(r["yaw_rad"])) > .7)
            + 8 * (float(r["pressure_pa"]) > 225 and abs(float(r["alpha_rad"])) > .265)
            + 16 * (abs(float(r["vd_mps"])) > 5))


def check_trace(rows, summary, held):
    first = None
    for i, r in enumerate(rows):
        failed_trial = r["status"] == "NUMERIC"
        step = i - int(failed_trial)
        assert int(r["step"]) == step and float(r["time_s"]) == step / 200
        assert r["status"] == ("RUNNING" if i < len(rows) - 1 else summary["status"])
        assert int(r["limit_mask"]) == mask(r)
        if first is None and mask(r):
            first = r
        assert r["first_limit_step"] == (first["step"] if first else "")
        assert r["first_limit_s"] == (first["time_s"] if first else "")
        assert r["first_limit_mask"] == (first["limit_mask"] if first else "0")
        if i == 0:
            assert not r["input_frame"] and all(not r[k] for k in held)
            continue
        assert int(r["input_frame"]) == int(r["exit_frame"]) + i - 1
        assert int(r["failed"]) == int(r["case"] == "loss0")
        zero = r["policy"] == "zero" or (r["policy"] == "delay" and i > 20)
        for key, value in held.items():
            expected = "0" if zero and key.startswith("cmd_thrust") else value
            assert r[key] == expected, (i, key)
        if failed_trial:
            assert r["numeric_attempt_step"] == str(i)
            for key in r:
                if key.endswith(("_m", "_mps", "_rad", "_radps", "_N")):
                    assert r[key] == rows[i - 1][key], key
        if r["status"] != "GROUND":
            assert float(r["down_m"]) < float(r["ground_down_m"])
            assert r["ground_crossed"] == "0" and not r["ground_time_s"]
            continue
        a, b = float(rows[i - 1]["down_m"]), float(r["down_m"])
        d = float(r["ground_down_m"])
        assert r["ground_crossed"] == "1" and a < d <= b
        fraction = (d - a) / (b - a)
        assert math.isclose(float(r["ground_time_s"]), (step - 1 + fraction) / 200)
        velocity = []
        for key in ("vn_mps", "ve_mps", "vd_mps"):
            x, y = float(rows[i - 1][key]), float(r[key])
            velocity.append(x + fraction * (y - x))
        assert math.isclose(float(r["ground_down_mps"]), velocity[2])
        assert math.isclose(float(r["ground_horizontal_mps"]), math.hypot(*velocity[:2]))
    assert all(rows[-1][k] == v for k, v in summary.items())


def main(binary):
    if not __debug__:
        raise RuntimeError("Run without -O to enable trajectory assertions")
    summaries = read(binary)
    assert len(summaries) == 9
    results = {(r["case"], r["policy"]): r for r in summaries}
    for case, frame, missing in (("loss0", 1003, 0), ("gap", 200, 16), ("blackout", 200, 1023)):
        traces = {p: read(binary, "--trace", case, p) for p in ("hold", "zero", "delay")}
        held = {k: v for k, v in traces["hold"][1].items() if k.startswith("cmd_")}
        assert len(held) == 16 and all(float(held[f"cmd_thrust{i}_N"]) > 0 for i in range(6))
        for policy, rows in traces.items():
            summary = results[case, policy]
            assert summary["exit_frame"] == summary["commits"] == str(frame)
            assert int(summary["no_pair"]) == missing
            assert summary["stage"] == ("NO_PAIR" if missing else "FLIGHT")
            assert summary["flight"] == ("DELIVERY" if missing else "NO_EXIT")
            status = "HORIZON" if missing else "NUMERIC"
            assert summary["status"] == (status if policy == "hold" else "GROUND")
            check_trace(rows, summary, held)
        # The delayed policy must share the complete hold prefix through 100 ms.
        for a, b in zip(traces["hold"][:21], traces["delay"][:21]):
            assert a == b | {"policy": "hold"}
    short = read(binary, "--trace", "loss0", "hold", "--steps", "104")
    assert short[-1]["status"] == "HORIZON" and short[-1]["first_limit_step"] == "104"
    ground = read(binary, "--trace", "gap", "hold", "--ground-down-m", "0")
    assert len(ground) == 1 and ground[0]["status"] == "GROUND" and not ground[0]["ground_time_s"]
    print("Verified 9 motion summaries, per-step inputs, first limits, crossings and terminal states")


if __name__ == "__main__":
    if not __debug__ or len(sys.argv) != 2:
        raise SystemExit("Use python -B check.py PATH_TO_TRIPLEX_MOTION with assertions enabled")
    main(Path(sys.argv[1]).resolve(strict=True))
