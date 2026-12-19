"""High-precision comparison for bounded SIL replay calculations. Optional mpmath 1.3.0."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import ctypes
import math
import os
from pathlib import Path
import random
import subprocess
import tempfile

if __package__:
    from .cxx_driver import CXX_FLAGS, add_compiler_options, cxx_driver
else:
    from cxx_driver import CXX_FLAGS, add_compiler_options, cxx_driver


ROOT = Path(__file__).resolve().parents[1]
WRAPPER = """#define OTF11_REPLAY_MATH 1
#include "replay_math11.h"
extern "C"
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
    import mpmath as mp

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
    add_compiler_options(p)
    p.add_argument("--cases", type=int, default=10000)
    p.add_argument("--build-only", action="store_true",
                   help="compile and verify the C export without running numerical cases")
    opts = p.parse_args()
    cxx = cxx_driver(p, opts)
    if not 1 <= opts.cases <= 100000:
        p.error("Need 1 through 100000 cases")
    with tempfile.TemporaryDirectory() as name:
        root = Path(name)
        wrapper = root/"values11.cpp"
        wrapper.write_text(WRAPPER, encoding="ascii")
        result = root/("replay.dll" if os.name == "nt" else "replay.so")
        subprocess.run([*cxx, *CXX_FLAGS, "-O2", "-shared", "-fPIC",
                        "-I"+str(ROOT/"runtime/src"), str(wrapper), "-lm", "-o", str(result)],
                       cwd=root, check=True, timeout=90)
        loaded = ctypes.CDLL(str(result))
        try:
            if opts.build_only:
                print("PASS C++20 shared library, C export", loaded.values11.__name__)
            else:
                evaluate(loaded, opts.cases)
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(loaded._handle)
