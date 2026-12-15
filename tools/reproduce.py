"""Reproduce the SIL results without copying any recorded outputs into the run."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "engineering"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new scratch directory outside the repository")
    parser.add_argument("--zig", default="zig", help="Zig 0.13.0 executable")
    parser.add_argument("--host-only", action="store_true", help="skip instruction emulation")
    args = parser.parse_args()
    dest = args.out.resolve()
    if dest.is_relative_to(ROOT) or dest.exists():
        parser.error("use a new path outside the repository")
    if not __debug__ or os.environ.get("PYTHONOPTIMIZE"):
        parser.error("run with Python assertions enabled")
    zig = shutil.which(args.zig)
    if not zig or subprocess.check_output([zig, "version"], text=True).strip() != "0.13.0":
        parser.error("this snapshot requires Zig 0.13.0")
    dest.mkdir(parents=True, exist_ok=False)
    stage = dest / "engineering"
    shutil.copytree(SRC, stage, ignore=shutil.ignore_patterns("evidence", "__pycache__", ".venv"))
    fresh = stage / "evidence"
    fresh.mkdir()
    cmd = [sys.executable, "-B", "build.py", "--zig", str(Path(zig).resolve()), "--out", str(dest / "bin")]
    if args.host_only:
        cmd.append("--host-only")
    log = dest / "build.log"
    print("Building and running offline tests. Log:", log, flush=True)
    with log.open("xb") as stream:
        subprocess.run(cmd, check=True, cwd=stage, stdout=stream, stderr=subprocess.STDOUT)
    expected = {f.name for f in (SRC / "evidence").iterdir() if f.suffix in {".csv", ".json"}}
    actual = {f.name for f in fresh.iterdir() if f.is_file()}
    if actual != expected:
        raise SystemExit("Result file set differs: " + str(sorted(expected ^ actual)))
    if args.host_only:
        for name in ("replay.csv", "target9.csv"):
            if len((fresh / name).read_text(encoding="utf8").splitlines()) != 1:
                raise SystemExit("Unexpected emulation data: " + name)
            expected.remove(name)
        print("Host-only run. Processor replay was skipped.")
    changes = [n for n in sorted(expected) if digest(fresh / n) != digest(SRC / "evidence" / n)]
    if changes:
        print("Inspect platform, library, rounding and line ending differences in", fresh)
        raise SystemExit("Byte differences: " + ", ".join(changes))
    print(f"Reproduced {len(expected)} CSV/JSON files byte for byte. No hardware was exercised.")


if __name__ == "__main__":
    main()
