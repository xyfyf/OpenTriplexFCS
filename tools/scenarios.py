"""Exercise the compiled simulator, retain adverse cases and check command-line behavior."""
from pathlib import Path
import argparse
import csv
import io
import math
import subprocess


def require(test, detail):
    if not test:
        raise ValueError(detail)


def evaluate(binary, case, out):
    result = subprocess.run([binary, case], capture_output=True, check=False, timeout=40)
    require(result.returncode == (3 if case == "endpoint" else 0), (case, result.stderr))
    rows = list(csv.DictReader(io.StringIO(result.stdout.decode("ascii"))))
    require(len(rows) == (200 if case == "endpoint" else 3000), case + " length")
    for index, row in enumerate(rows):
        require(int(row["frame"]) == index, case + " sequence")
        require(int(row["votes"]) in {3, 5, 6, 7, 24}, case + " authority")
        require(int(row["votes"]) & (1 << int(row["selected"])), case + " selected")
        require(row["source"] == ("P1", "P2", "P3", "B1", "B2")[int(row["selected"])], case + " display")
        require(all(math.isfinite(float(n)) for k, n in row.items() if k not in {"source", "action"}), case)
        require(all(0 <= float(row[s + "_N"]) <= 10000 for s in ("lo","li","lt","ro","ri","rt")), case)
    last = rows[-1]
    if case == "track":
        error = math.dist([float(last[k]) for k in ("n_m", "e_m", "down_m")], [1., -.65, -.8])
        require(error < .2, "tracking")
    elif case == "spi":
        require(rows[200]["votes"] == "5" and rows[220]["votes"] == "7", "SPI re-entry")
    elif case == "gnss":
        require(all(r["votes"] != "24" for r in rows), "short GNSS gap")
    elif case in {"pair", "bias"}:
        require(all(r["votes"] == "24" for r in rows[200:]), "backup latched")
        if case == "bias":
            require(all(r["substituted_height"] == "1" for r in rows[200:]), "height substitution")
            require(abs(float(last["down_m"])) < .1, "bounded offset in synthetic trial")
    elif case == "common":
        require(float(last["down_m"]) < -.7, "preserve common-cause counterexample")
    elif case == "endpoint":
        require(b"frame=200" in result.stderr and b"committed=200" in result.stderr, "no partial endpoint commit")
    elif case.startswith("loss"):
        station = int(case[-1])
        require(int(rows[250]["isolated"]) == 1 << station, "loss detection")
        name = ("lo","li","lt","ro","ri","rt")[station] + "_N"
        require(all(float(r[name]) == 0. for r in rows[250:]), "isolation latch")
    if out:
        (out / (case + ".csv")).write_bytes(result.stdout)
    print(result.stderr.decode("ascii").strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--out", type=Path, help="Optional new directory outside the checkout for detailed CSVs")
    args = parser.parse_args()
    binary = args.binary.resolve(strict=True)
    if args.out:
        if args.out.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
            parser.error("Choose a new path outside the repository")
        args.out.mkdir(parents=True, exist_ok=False)
    for case in ("track","spi","gnss","pair","bias","common","endpoint",*(f"loss{k}" for k in range(6))):
        evaluate(binary, case, args.out)
    for params in ([], ["unrecognized"], ["track", "0", "0", "0", "NaN"],
                   ["track", "5.01", "0", "0", "1"], ["spi", "0", "0", "0", "0"]):
        res = subprocess.run([binary, *params], capture_output=True, timeout=10)
        require(res.returncode == 2 and not res.stdout, params)
    print("Verified 13 integrated SIL scenarios and 5 invalid invocations. No flight clearance.")


if __name__ == "__main__":
    main()
