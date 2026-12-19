# SPDX-License-Identifier: GPL-3.0-or-later
"""Audit a complete post-vote tilt trace using independent FRD rigid-body equations."""
import argparse
import csv
import math
from pathlib import Path
import subprocess
import tempfile

AXES = ("roll", "pitch", "yaw")
J = (4800., 6200., 8700.)
COUPLING = (2500., -3900., 1400.)
DT = .005
FRAMES = 27600


def require(ok, why):
    if not ok:
        raise ValueError(why)


def audit(reader, dim, onset, station):
    peak_error = 0.
    outage = None
    total = 0
    delays = 0
    pitch = None
    last = None
    wind = False
    phases = set()
    for frame, row in enumerate(reader):
        require(None not in row and all(v for v in row.values()), "malformed signal record")
        phases.add(row.pop("phase"))
        x = {k: float(v) for k, v in row.items()}
        require(all(math.isfinite(v) for v in x.values()), "non-finite diagnostic")
        require(int(row["frame"]) == frame and abs(x["time_s"] - (frame+1)*DT) < 1.e-8, "time base")
        lane = int(row["lane"])
        votes = int(row["votes"])
        require(0 <= lane < 3 and votes in (3, 5, 6, 7) and votes & (1 << lane), "invalid selection")
        failed = int(row["failed"])
        require(failed in (0, 1 << station) and (not failed or frame >= onset), "isolation mask")
        if failed and outage is None:
            outage = frame
        if outage is not None:
            require(failed and x[f"cmd{station}_n"] == 0., "an isolated station received a command")
        require(x["gnss_age_us"] <= 100000 and x["terrain_sigma_m"] > 0, "navigation health")
        require(0 <= x["gnss_nis"] <= 40 and 0 <= x["mag_nis"] <= 32 and
                0 <= x["baro_nis"] <= 25, "unexpected innovation in the loss-only case")
        require(("pitot_count" in x) == (dim == 24), "unexpected state layout")
        if dim == 24:
            require(x["wind_n_sigma_mps"] > 0 and x["wind_e_sigma_mps"] > 0, "wind covariance")
            if x["pitot_count"] > 0:
                wind = True
        rates = [x[f"{a}_rate_rad_s"] for a in AXES]
        limited = int(row["limited"])
        for i, axis in enumerate(AXES):
            target = x[f"{axis}_target_rad_s"]
            alpha = sum(x[f"{axis}_{term}"] for term in ("p", "i", "d", "ff"))
            demand = J[i]*alpha + COUPLING[i]*rates[(i+1) % 3]*rates[(i+2) % 3]
            peak_error = max(peak_error, abs(demand-x[f"{axis}_request_nm"]))
            require(peak_error < 1.e-5, f"moment reconstruction at frame {frame}")
            if i < 2:
                require(abs(x[f"{axis}_p"] - 10.*(target-rates[i])) < 1.e-9, "proportional term")
            require(abs(x[f"{axis}_i"]) <= (.04 if i == 2 else .18), "integrator authority")
            deficit = abs(x[f"{axis}_deficit_nm"])
            require((deficit > (50 if i == 2 else 150)) == bool(limited & (2 << i)), "moment alarm")
        for k in range(6):
            require(0. <= x[f"cmd{k}_n"] <= 7000 and -.001 <= x[f"plant{k}_n"] <= 7000.001,
                    "station magnitude")
            require(0. <= x[f"tilt_cmd{k}_rad"] <= math.pi/2+1.e-10, "tilt bounds")
            if last is not None:
                require(abs(x[f"tilt_plant{k}_rad"]-last[f"tilt_plant{k}_rad"]) <= .45*DT+1.e-9,
                        "mechanical tilt rate")
        for k in range(4):
            require(abs(x[f"surface_cmd{k}_rad"]) <= .6, "surface position")
        if outage is not None and x[f"plant{station}_n"] > 1.:
            delays += 1
        if pitch is None or abs(pitch) < abs(x["pitch_request_nm"]):
            pitch = x["pitch_request_nm"]
        total += 1
        last = x
    require(total == FRAMES and "forward" in phases and "inbound" in phases, "missing phases or tail")
    require(outage == onset + 3 and delays > 0 and last["range_count"] > 0, "missing transition")
    require(wind == (dim == 24), "wind estimate was never updated")
    return total, peak_error, outage, delays, pitch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    profile = subprocess.check_output([binary, "--profile"], text=True, timeout=10).strip()
    require(profile in ("24-PID", "22-PID"), "requires an extended PID build")
    for conflict in ("--states", "--summary", "--signals"):
        bad = subprocess.run([binary, "nominal", "--signals", conflict], capture_output=True, timeout=10)
        require(bad.returncode == 2 and not bad.stdout, "ambiguous output options")
    with tempfile.TemporaryFile(mode="w+", encoding="ascii", newline="") as log:
        result = subprocess.run([binary, "loss2", "--onset", "87", "--signals"],
                                stdout=log, stderr=subprocess.PIPE, timeout=120)
        require(result.returncode == 0 and b"outcome=FORWARD " in result.stderr, "unexpected outcome")
        log.seek(0)
        n, peak, fault, delay, pitch = audit(csv.DictReader(log), int(profile[:2]), 17400, 2)
        print(f"{profile} {n} frames, maximum reconstruction error {peak:.4g} N m, "
              f"isolation frame {fault}, {delay} frames above 1 N after isolation, "
              f"signed peak pitch moment {pitch:.6g} N m.")


if __name__ == "__main__":
    main()
