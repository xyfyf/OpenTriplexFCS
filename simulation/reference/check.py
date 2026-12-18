# SPDX-License-Identifier: GPL-3.0-or-later
"""Check mixed-command plant samples with an independent Python integration."""
import json
import math
from pathlib import Path
import sys

# Share only the declarative scenario format. The fault timeline, endpoint
# wiring, plant dynamics and numerical comparisons below are recomputed.
if __package__:
    from .dynamics import DEFAULT_THRUST_TAU_MS, HOVER_REQUEST, initial, predict, in_domain, limit_mask
    from ..distributed.profile13 import load, require, unique
else:
    from dynamics import DEFAULT_THRUST_TAU_MS, HOVER_REQUEST, initial, predict, in_domain, limit_mask
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "distributed"))
    from profile13 import load, require, unique

WINDOW = 100
GROUND = .75
STATUS = {1: "RUNNING", 2: "GROUND", 3: "NUMERIC", 4: "HORIZON"}
# Componentwise absolute tolerances. Each group gives its length and limits
# for one 5 ms interval and a continuous window of at most 500 ms.
GROUPS = {
    "position_m": (3, 1e-7, 1e-5),
    "velocity_mps": (3, 2e-6, 1e-4),
    "quaternion": (4, 1e-7, 2e-5),
    "omega_radps": (3, 1e-6, 1e-4),
    "specific_force_mps2": (3, 1e-4, 2e-3),
    "thrust_N": (6, 2e-4, 1e-3),
    "tilt_rad": (6, 2e-6, 1e-5),
    "surface_rad": (4, 2e-5, 1e-4),
    "pressure_Pa": (1, 3e-4, 5e-2),
    "rpy_rad": (3, 1e-6, 2e-4),
}


def vector(values, length):
    return (type(values) is list and len(values) == length and
            all(type(x) in (float, int) and math.isfinite(x) for x in values))


def bounded(values):
    return (all(0. <= x <= 7000. for x in values[:6]) and
            all(0. <= x <= math.pi / 2 for x in values[6:12]) and
            all(abs(x) <= .6 for x in values[12:16]))


def parse(row, frame):
    require(type(row) is dict and type(row.get("frame")) is int and row["frame"] == frame,
            "out-of-order frame")
    ends = row.get("end")
    require(type(ends) is list and len(ends) == 10 and all(vector(e, 15) for e in ends),
            "expected ten endpoint outputs")
    # Primary is thrust on 0..5 and surface deflection on 6..9.
    primary, secondary = zip(*(e[13:] for e in ends))
    mixed = primary[:6] + secondary[:6] + primary[6:]
    cmd = row.get("command")
    require(vector(cmd, 16) and bounded(cmd) and tuple(cmd) == mixed, "mixed command mismatch")
    state = row.get("plant")
    require(vector(state, 39) and all(type(x) is int for x in state[:3]), "bad plant sample")
    step, status, bits = state[:3]
    require(status in STATUS and step == frame + int(status != 3), "invalid sample index or status")
    x = tuple(state[3:])
    require(in_domain(x) and bounded(x[16:32]), "plant outside integration domain")
    require(abs(math.hypot(*x[6:10]) - 1.) <= 1e-10, "non-unit quaternion")
    require(x[32] >= 0. and abs(x[33]) <= math.pi and abs(x[34]) <= math.pi/2
            and abs(x[35]) <= math.pi, "invalid pressure or attitude range")
    require(bits == limit_mask(x), "limit mask differs from state")
    return mixed, x, status, bits


def compare(actual, estimate, frame, mode, peaks):
    offset = 0
    for name, (size, single, window) in GROUPS.items():
        bound = single if mode == "single" else window
        for j in range(size):
            diff = estimate[offset+j] - actual[offset+j]
            if name == "rpy_rad":
                diff = math.remainder(diff, math.tau)
            error = abs(diff)
            if not error <= bound:
                raise ValueError(f"{mode} {name}[{j}] error {error:.8g} exceeds {bound:g}")
            if error > peaks[name]["max_abs"]:
                peaks[name].update(max_abs=error, frame=frame, component=j)
        offset += size


def failure_mask(events, frame):
    result = 0
    for event in events:
        if event["start"] <= frame < event["end"]:
            result |= event["stations"]
    return result


def thrust_caps(events, frame):
    """Reconstruct current physical ceilings independently of Stimulus."""
    if not events:
        return None
    limits = [7000] * 6
    for event in events:
        if event["start"] <= frame < event["end"]:
            for station in range(6):
                if event["stations"] >> station & 1:
                    limits[station] = event["thrust_n"]
    return tuple(limits)


def verify(case, stream):
    """Process an ordered binary NDJSON stream with constant storage."""
    station_losses = [e for e in case["events"] if e["kind"] == "station-loss"]
    deratings = [e for e in case["events"] if e["kind"] == "station-cap"]
    peaks = {mode: {name: {"max_abs": 0., "frame": None, "component": None}
                    for name in GROUPS} for mode in ("single", "window")}
    by_age = {}
    previous = rolling = initial()
    previous_command = HOVER_REQUEST
    latch_us = case.get("latch_us", 0)
    thrust_tau_ms = case.get("thrust_tau_ms", DEFAULT_THRUST_TAU_MS)
    last_bits = 0
    status = 1
    completed = 0
    for frame in range(case["frames"]):
        try:
            line = stream.readline(65537)
            require(0 < len(line) <= 65536, "missing or oversized trace line")
            row = json.loads(line.decode("utf-8"), object_pairs_hook=unique)
            command, actual, status, bits = parse(row, frame)
            failed = failure_mask(station_losses, frame)
            caps = thrust_caps(deratings, frame)
            # Reset the rolling state at window boundaries, never the request
            # still driving the actuators at the start of this frame.
            single = predict(previous, command, failed, latch_us=latch_us, caps=caps,
                             previous_command=previous_command, thrust_tau_ms=thrust_tau_ms)
            rolling = single if frame % WINDOW == 0 else predict(
                rolling, command, failed, latch_us=latch_us, previous_command=previous_command,
                thrust_tau_ms=thrust_tau_ms, caps=caps)
            if status == 3:
                require(actual == previous and bits == last_bits, "NUMERIC changed the saved sample")
                require(single is None, "unconfirmed NUMERIC termination")
                break
            require(single is not None and rolling is not None, "prediction left the body domain")
            compare(actual, single, frame, "single", peaks["single"])
            compare(actual, rolling, frame, "window", peaks["window"])
            age = frame % WINDOW + 1
            if age in (1, 10, 50, WINDOW):
                sample = by_age.setdefault(str(age), {})
                for name, start, length in (("position_m", 0, 3), ("omega_radps", 10, 3),
                                            ("thrust_N", 16, 6)):
                    error = max(abs(actual[j]-rolling[j]) for j in range(start, start+length))
                    sample[name] = max(sample.get(name, 0.), error)
            require((actual[2] >= GROUND) == (single[2] >= GROUND),
                    "ground decision differs from prediction")
            expected = 2 if actual[2] >= GROUND else (4 if frame + 1 == case["frames"] else 1)
            require(status == expected, "inconsistent terminal status")
            previous, previous_command, last_bits = actual, command, bits
            completed += 1
            if status != 1:
                break
        except (ValueError, ArithmeticError, RecursionError) as error:
            raise ValueError(f"frame {frame}: {error}") from error
    require(not stream.read(1), "data follows terminal sample")
    return {
        "schema": "opentriplex-motion-reference-1", "id": case["id"],
        "attempts": frame + 1, "compared": completed, "status": STATUS[status],
        "window_steps": WINDOW, "windows": (completed + WINDOW - 1) // WINDOW,
        "peaks": peaks, "max_abs_at_window_step": by_age,
    }


def main(args):
    if len(args) != 2:
        print("Usage: python -B simulation/reference/check.py CASE.json TRACE.jsonl", file=sys.stderr)
        return 2
    try:
        with Path(args[0]).open("rb") as source:
            case = load(source.read(131073))
        with Path(args[1]).open("rb") as stream:
            report = verify(case, stream)
        print(json.dumps(report, separators=(",", ":"), allow_nan=False))
    except OSError:
        print("Cannot read case or trace, or write summary", file=sys.stderr)
        return 2
    except (ValueError, ArithmeticError, RecursionError) as error:
        print(f"Motion check failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
