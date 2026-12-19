"""Optional numerical comparison with SciPy BVLS. Never used by the C++20 controller."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import ctypes as ct
from pathlib import Path
import os
import subprocess
import tempfile

if __package__:
    from .cxx_driver import CXX_FLAGS, add_compiler_options, cxx_driver
else:
    from cxx_driver import CXX_FLAGS, add_compiler_options, cxx_driver

ROOT = Path(__file__).resolve().parents[1]


class Problem(ct.Structure):
    _fields_ = [(field, ct.c_double*n) for field, n in
                (("b", 40), ("lo", 10), ("hi", 10), ("preference", 10), ("target", 4))]


def check(lib, n):
    import numpy as np
    from scipy.optimize import lsq_linear

    solver = lib.f11_allocate
    solver.restype = ct.c_bool
    solver.argtypes = [ct.POINTER(Problem), ct.POINTER(ct.c_double),
                       ct.POINTER(ct.c_double), ct.POINTER(ct.c_uint)]
    rng = np.random.default_rng(61011)
    scale = np.r_[np.full(6, 1800.), np.full(4, .32)]
    weights = np.array([12., 10., 10., 2.])
    peak, max_iter, fixed_count = 0., 0, 0
    for k in range(n):
        theta = rng.uniform(0, np.pi/2, 6)
        x = np.array([.7, .7, -1.4]*2) - rng.uniform(-.16, .16)
        y = np.array([-4., -1.7, -1.1, 4., 1.7, 1.1]) - rng.uniform(-.1, .1)
        torque = np.array([.08, -.08]*3)
        sn, cs = np.sin(theta), np.cos(theta)
        b = np.zeros((4, 10))
        b[:, :6] = np.array([np.ones(6), -y*cs-torque*sn, x*cs, -y*sn+torque*cs])
        qs = 0. if k % 7 == 0 else rng.uniform(0, 55000)
        b[1, 6:8] = qs*np.array([.8, -.8])
        b[2, 8:10] = .308*qs
        b[3, 8:10] = qs*np.array([.6, -.6])
        lo = np.r_[np.zeros(6), np.full(4, -.6)]
        hi = np.r_[np.full(6, 7000.), np.full(4, .6)]
        pref = np.r_[np.full(6, rng.uniform(0., 5000.)), np.zeros(4)]
        fixed = rng.random(10) < .18
        if k == 0:
            fixed[:] = True
        hi[fixed] = lo[fixed]
        if k % 4 == 1:
            lo[6:] = hi[6:] = rng.uniform(-.6, .6, 4)
            fixed[6:] = True
        fixed_count += int(fixed.sum())
        goal = np.r_[rng.uniform(0, 48000), rng.uniform(-14000., 14000., 3)]
        p = Problem()
        for key, values in zip(("b", "lo", "hi", "preference", "target"), (b.ravel(), lo, hi, pref, goal)):
            getattr(p, key)[:] = values
        out, err, steps = (ct.c_double*10)(), (ct.c_double*4)(), ct.c_uint()
        if not solver(ct.byref(p), out, err, ct.byref(steps)):
            raise ValueError(f"solver rejected case {k}")
        max_iter = max(max_iter, steps.value)
        # Independent augmented least squares, in normalized primal variables.
        use = ~fixed
        ref = np.where(fixed, lo, pref)
        A = np.vstack((b[:, use]*scale[use]/weights[:, None], np.eye(use.sum())))
        rhs = np.r_[(goal - b @ ref)/weights, np.zeros(use.sum())]
        if use.any():
            bounds = tuple(((v-pref)/scale)[use] for v in (lo, hi))
            result = lsq_linear(A, rhs, bounds=bounds, method="bvls", tol=1e-12, max_iter=200)
            if not result.success:
                raise ValueError(f"oracle failed {k}")
            ref[use] += result.x*scale[use]
        solution = np.array(out)
        peak = max(peak, float(np.max(abs((solution-ref)/scale))))
        if peak > 2e-5 or np.max(abs(goal - b @ solution - np.array(err))) > 1e-6:
            raise ValueError((k, peak, solution, ref))
    print(f"PASS SciPy BVLS cases={n} fixed_columns={fixed_count} "
          f"peak_normalized_difference={peak:.3g} max_iterations={max_iter}")


def collective(lib, n):
    """Compare fixed-moment thrust extrema to an independent HiGHS LP."""
    import numpy as np
    from scipy.optimize import linprog

    solver = lib.f11_collective
    solver.restype = ct.c_bool
    solver.argtypes = [ct.POINTER(Problem), ct.POINTER(ct.c_double), ct.POINTER(ct.c_double)]
    rng = np.random.default_rng(61119)
    peak, feasible = 0., 0
    for k in range(n):
        theta = rng.uniform(0., .25, 6) if k % 3 else np.zeros(6)
        x = np.array([.7, .7, -1.4]*2)-rng.uniform(-.16, .16)
        y = np.array([-4., -1.7, -1.1, 4., 1.7, 1.1])-rng.uniform(-.1, .1)
        sn, cs = np.sin(theta), np.cos(theta)
        reaction = np.array([.08, -.08]*3)
        arms = np.array([-y*cs-reaction*sn, x*cs, -y*sn+reaction*cs])
        upper = np.full(6, 7000.)
        upper[k % 6] = 0.
        moment = (arms @ rng.uniform(0., upper) if k % 2 else rng.uniform(-12000., 12000., 3))
        b = np.zeros((4, 10))
        b[0, :6], b[1:, :6] = 1., arms
        p = Problem()
        p.b[:] = b.ravel()
        p.hi[:] = np.r_[upper, np.full(4, .6)]
        p.lo[:] = np.r_[np.zeros(6), np.full(4, -.6)]
        p.target[:] = np.r_[18000., moment]
        lo, hi = ct.c_double(-1.), ct.c_double(-1.)
        got = solver(ct.byref(p), ct.byref(lo), ct.byref(hi))
        for sign, value in ((1., lo.value), (-1., hi.value)):
            ref = linprog(np.full(6, sign), A_eq=arms, b_eq=moment,
                          bounds=list(zip(np.zeros(6), upper)), method="highs")
            if ref.status not in (0, 2) or ref.success != got:
                raise ValueError((k, got, ref.message))
            if not got:
                if value != -1.:
                    raise ValueError("modified outputs on failure")
                break
            peak = max(peak, abs(value-ref.fun*sign))
            if peak > 1.e-5:
                raise ValueError((k, peak, value, ref.fun*sign))
        feasible += int(got)
    print(f"PASS HiGHS moment-constrained interval cases={n} feasible={feasible} "
          f"infeasible={n-feasible} peak_difference_N={peak:.3g}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    add_compiler_options(parser)
    parser.add_argument("--cases", type=int, default=1500)
    parser.add_argument("--intervals", type=int, default=500)
    parser.add_argument("--replay-math", action="store_true", help="Use the host replay norm in C++")
    parser.add_argument("--build-only", action="store_true",
                        help="compile and verify both C exports without running numerical cases")
    a = parser.parse_args()
    cmd = cxx_driver(parser, a)
    if not 1 <= a.cases <= 100000 or not 1 <= a.intervals <= 100000:
        parser.error("Need 1..100000 cases and intervals")
    with tempfile.TemporaryDirectory() as d:
        dll = Path(d) / ("allocation.dll" if os.name == "nt" else "allocation.so")
        if a.replay_math:
            cmd.append("-DOTF11_REPLAY_MATH=1")
        print("Host arithmetic", "replay" if a.replay_math else "system")
        subprocess.run([*cmd, *CXX_FLAGS, "-O2", "-Iruntime/include",
                        "-Iengineering/sensors/include", "-shared", "-fPIC",
                        "runtime/src/tilt_alloc11.cpp", "runtime/src/collective11.cpp", "-lm", "-o", dll],
                       cwd=ROOT, check=True)
        library = ct.CDLL(str(dll))
        try:
            if a.build_only:
                print("PASS C++20 shared library, C exports",
                      library.f11_allocate.__name__, library.f11_collective.__name__)
            else:
                check(library, a.cases)
                collective(library, a.intervals)
        finally:
            if os.name == "nt":
                import _ctypes
                _ctypes.FreeLibrary(library._handle)
