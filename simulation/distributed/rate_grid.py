# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare synthetic lane-local rate decisions in C++ and Python at every tick."""
import argparse
import ctypes
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import tempfile

from profile13 import require
from rate_check import RateCheck


ROOT = Path(__file__).resolve().parents[2]
SEED = 307041
TICKS = 256
FAMILIES = ("level", "drifting-tracker", "doppler-only", "primary-only", "tracker-step",
            "gap", "pair-edge", "restart", "rate-limit", "accel-limit", "pair-outside",
            "positive-shift", "negative-shift", "jitter", "ramp", "slow-tracker")
INCLUDES = ("simulation/distributed", "runtime/src", "hardware/logic", "hardware/sil",
            "engineering/flight", "engineering/sensors/include", "runtime/include")
# Keep the memory layout inside C++. Only scalars cross the test boundary.
WRAPPER = """#include "nodes.h"
extern "C"
#ifdef _WIN32
__declspec(dllexport)
#endif
void sample(unsigned reset, unsigned tick, unsigned fresh, unsigned trusted,
            double primary, double doppler, double down, double accel, double *out)
{
    static D13RateBackup s;
    if (reset) s = D13RateBackup{};
    D13RateSample x = {tick, fresh != 0u, trusted != 0u, primary, doppler, down, accel};
    d13_rate_backup(&s, x);
    out[0] = s.anchored;
    out[1] = s.clean;
    out[2] = s.age;
    out[3] = s.ready;
    out[4] = s.refusal;
    out[5] = s.recovered;
    out[6] = s.integrated;
    out[7] = s.output;
}
"""


def inputs(rng, trial, family):
    """Specify trust directly. No navigation monitor, voter or plant is in this loop."""
    onset, duration = rng.randrange(36, 85), rng.randrange(1, 185)
    jump = rng.choice((.205, math.nextafter(.205, 2.), .206, .9, -.9, .4, -.206, -.04))
    level = family in ("level", "pair-edge", "pair-outside")
    other_jump = jump
    # Force each rate separately onto the strict step boundary in the quick
    # run. A random draw could put all exact steps before the 40th sample.
    if family == "level" and trial < 8*len(FAMILIES):
        edge = .205
        above, below = math.nextafter(edge, 1.), math.nextafter(edge, 0.)
        pairs = ((edge, edge), (edge, above), (above, edge), (above, above),
                 (-edge, -above), (-above, -edge), (-above, -above), (below, below))
        jump, other_jump = pairs[trial//len(FAMILIES)]
        onset, duration = 40, 60
    speed = position = last = 0.
    for k in range(TICKS):
        elapsed = k-onset
        active = 0 <= elapsed < duration
        reset = k == 0 or (family == "restart" and elapsed == 3)
        fresh = not (family == "gap" and elapsed == 3)
        accel = 0. if level else 1.3*math.sin((trial+k)*.01)
        velocity = speed + .0025*(last+accel)
        position += .0025*(speed+velocity)
        speed, last = velocity, accel
        primary = speed + (jump if active else 0.)
        doppler = speed + (other_jump if active else 0.)
        down = position
        if not level:
            primary, doppler = round(primary, 3), round(doppler, 3)
            down = round(down, 3)
        if active:
            if family == "drifting-tracker":
                down += .00015*elapsed
            elif family == "doppler-only":
                primary -= jump
            elif family == "primary-only":
                doppler -= jump
            elif family == "tracker-step":
                down += .01
            elif family == "pair-edge":
                doppler += .045
            elif family == "pair-outside":
                primary += math.nextafter(.045, 1.)
            elif family == "jitter":
                down += rng.uniform(-.002, .002)
            elif family == "ramp":
                primary = doppler = round(speed+jump*elapsed/80, 3)
            elif family == "slow-tracker":
                down += .00003*elapsed
        # These events can also occur after a short step ends.
        if family == "rate-limit" and elapsed == 7:
            primary = doppler = 15.0001
        elif family == "accel-limit" and elapsed == 16:
            accel = 35.
        elif family == "positive-shift" and elapsed > 12:
            down += .007
        elif family == "negative-shift" and elapsed > 9:
            down -= .004
        yield reset, k, fresh, not active, primary, doppler, down, accel


def compare(state, values, trial, family, k):
    expected = [state.frame is not None, state.clean, state.age,
                state.ready, state.refusal, state.recovered]
    if values[:6] != expected:
        raise ValueError(f"trial {trial} {family} tick {k} decision {values[:6]} != {expected}")
    peak = 0.
    for j, name, target, live in ((6, "integrated", state.integrated, state.frame is not None),
                                  (7, "output", state.output, state.prediction is not None)):
        error = abs(values[j]-target)
        if not math.isfinite(error) or error > (1e-11 if live else 0.):
            raise ValueError(f"trial {trial} {family} tick {k} {name} {values[j]} != {target}")
        peak = max(peak, error)
    return peak


def evaluate(library, trials):
    sample = library.sample
    sample.argtypes = [ctypes.c_uint]*4 + [ctypes.c_double]*4 + [ctypes.POINTER(ctypes.c_double)]
    sample.restype = None
    values = (ctypes.c_double*8)()
    rng = random.Random(SEED)
    peak = 0.
    ticks = ready = refused = recovered = unanchored = 0
    for trial in range(trials):
        family = FAMILIES[trial % len(FAMILIES)]
        state = RateCheck()
        for reset, k, fresh, trusted, p, d, z, a in inputs(rng, trial, family):
            if reset and k:
                state = RateCheck()
            state = state.advance(k, p, d, z, a, fresh, trusted)
            sample(reset, k, fresh, trusted, p, d, z, a, values)
            peak = max(peak, compare(state, values, trial, family, k))
            ticks += 1
            ready += state.ready
            refused += state.refusal
            recovered += state.recovered
            unanchored += state.frame is None
    require(ticks == trials*TICKS and min(ready, refused, recovered, unanchored) > 0,
            "incomplete rate exercise")
    print(f"Rate backup seed {SEED}, {trials} trials, {ticks} samples, {ready} ready, "
          f"{refused} refusals, {recovered} recoveries, {unanchored} unanchored, "
          f"peak velocity difference {peak:.12g} m/s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    compiler = parser.add_mutually_exclusive_group(required=True)
    compiler.add_argument("--cxx", "--cc", help="trusted C++20 compiler (g++ or clang++)")
    compiler.add_argument("--zig", help="trusted Zig executable")
    parser.add_argument("--full", action="store_true", help="4096 trials instead of 128")
    args = parser.parse_args()
    tool = shutil.which(args.cxx or args.zig or "")
    if not tool:
        parser.error("compiler unavailable")
    command = [str(Path(tool).absolute())] + (["c++"] if args.zig else [])
    flags = ["-std=c++20", "-O3", "-Wall", "-Wextra", "-Werror", "-Wconversion",
             "-Wno-missing-field-initializers", "-fno-exceptions", "-fno-rtti",
             "-fno-fast-math", "-ffp-contract=off", "-shared"]
    if os.name != "nt":
        flags.append("-fPIC")
    # Always build here. Never load a path supplied by a simulation record.
    with tempfile.TemporaryDirectory() as name:
        directory = Path(name).absolute()
        driver = directory/"driver.cpp"
        driver.write_text(WRAPPER, encoding="ascii")
        result = directory/("rate.dll" if os.name == "nt" else "rate.so")
        source = ROOT/"simulation/distributed/rate_backup.cpp"
        subprocess.run([*command, *flags, *("-I"+str(ROOT/i) for i in INCLUDES),
                        str(driver), str(source), "-lm", "-o", str(result)],
                       cwd=directory, check=True, timeout=120)
        library = ctypes.CDLL(str(result))
        try:
            evaluate(library, 4096 if args.full else 128)
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(library._handle)


if __name__ == "__main__":
    main()
