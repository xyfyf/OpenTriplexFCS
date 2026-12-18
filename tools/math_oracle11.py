"""High-precision comparison for bounded SIL replay calculations. Optional mpmath 1.3.0."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import ctypes
import math
import os
from pathlib import Path
import random
import shutil
import subprocess
import tempfile

import mpmath as mp


ROOT = Path(__file__).resolve().parents[1]
WRAPPER = """#define OTF11_REPLAY_MATH 1
#include "replay_math11.h"
#ifdef _WIN32
__declspec(dllexport)
#endif
void values11(double x,double y,double u,double v,double *answer)
{
    answer[0]=rm11_sin(x);
    answer[1]=rm11_cos(x);
    answer[2]=rm11_asin(y);
    answer[3]=rm11_tan(y);
    answer[4]=rm11_atan2(u,v);
    answer[5]=rm11_hypot(u,v);
}
"""


def points(n):
    rng = random.Random(0x110035)
    for j in range(-10, 11):
        x = j*math.pi/4
        for a in (x, math.nextafter(x, -math.inf), math.nextafter(x, math.inf)):
            for y in (-1., math.nextafter(-1., 0.), 0., math.nextafter(1., 0.), 1.):
                yield a, y, float(j), 1.
    for _ in range(n):
        yield (rng.uniform(-8., 8.), rng.uniform(-1., 1.), rng.uniform(-1., 1.)*2**rng.randint(-40, 30),
               rng.uniform(-1., 1.)*2**rng.randint(-40, 30))


def evaluate(lib, cases):
    mp.mp.dps = 80
    real = ctypes.c_double
    func = lib.values11
    func.argtypes = [real]*4 + [ctypes.POINTER(real)]
    func.restype = None
    output = (real*6)()
    names = ["sin", "cos", "asin", "tan", "atan2", "hypot"]
    largest = [0.]*6
    count = 0
    for point in points(cases):
        func(*point, output)
        x, y, u, v = map(mp.mpf, point)
        expected = [mp.sin(x), mp.cos(x), mp.asin(y), mp.tan(y), mp.atan2(u, v), mp.sqrt(u*u+v*v)]
        for j, (result, ref) in enumerate(zip(output, expected, strict=True)):
            # Use absolute error below unity, relative error above unity.
            delta = float(abs(mp.mpf(result)-ref)/max(1, abs(ref)))
            if not delta <= 8.*2**-52:
                raise ValueError((names[j], point, delta))
            largest[j] = max(largest[j], delta)
        count += 1
    print("Bounded SIL arithmetic vs mpmath", mp.__version__, "dps=80", "points", count)
    for label, error in zip(names, largest, strict=True):
        print(label, "maximum scaled error", format(error, ".9g"))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    tools = p.add_mutually_exclusive_group()
    tools.add_argument("--cc")
    tools.add_argument("--zig", default="zig")
    p.add_argument("--cases", type=int, default=10000)
    opts = p.parse_args()
    compiler = shutil.which(opts.cc or opts.zig)
    if not compiler or not 1 <= opts.cases <= 100000:
        p.error("Need a compiler and 1 through 100000 cases")
    with tempfile.TemporaryDirectory() as name:
        root = Path(name)
        wrapper = root/"values11.c"
        wrapper.write_text(WRAPPER, encoding="ascii")
        result = root/("replay.dll" if os.name == "nt" else "replay.so")
        # Resolving a gcc symlink to ccache would drop its compiler selection.
        cc = [str(Path(compiler).absolute())]+([] if opts.cc else ["cc"])
        subprocess.run([*cc, "-std=c11", "-O2", "-fno-fast-math", "-ffp-contract=off", "-shared", "-fPIC",
                        "-I"+str(ROOT/"runtime/src"), str(wrapper), "-lm", "-o", str(result)],
                       cwd=root, check=True, timeout=90)
        loaded = ctypes.CDLL(str(result))
        try:
            evaluate(loaded, opts.cases)
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(loaded._handle)
