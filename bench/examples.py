"""Construct reproducible synthetic test archives, no actuator interface."""
from check import FIELDS, VERSION, METRICS, table
import copy
import json
from pathlib import Path


def write_json(path, obj):
    path.write_bytes((json.dumps(obj, ensure_ascii=False, indent=2)+"\n").encode())


def build(folder):
    cells = []
    samples = []
    groups = [("normal", "dual", 24, 67, 10450), ("warm", "dual", 38, 89, 9380),
              ("warm_A", "single_A", 38, 89, 4860), ("warm_B", "single_B", 38, 89, 4490)]
    for index, (name, winding, temp, coil, thrust) in enumerate(groups):
        ranges = [[650, 760], [1, 600], [30, 50], [temp-1,temp+1], [coil-3,coil+3],
                  [600, 2000], [0, 20000], [-2000, 2000]]
        cells.append(dict(id=name,winding=winding,ranges=dict(zip(METRICS, ranges))))
        for rep in range(2):
            run = 2*index+rep
            for k in range(51):
                f = thrust - 7*rep + (k*3)%11
                samples.append(dict(zip(FIELDS,[
                    "synthetic","SYN-PLAN-09","SYN-ARTICLE-01",f"R{run+1:02}",
                    f"2026-01-11T09:{run:02}:00Z", name,winding,20000*k,20000*k+350+rep*100,
                    712+(k%3), 420-30*index+k%5,42,temp,coil,1450-20*index+k%3,
                    f, round(-f*.08,2),"OK"])))
    plan = dict(schema=VERSION, source="synthetic", plan_id="SYN-PLAN-09",
                article_id="SYN-ARTICLE-01", instrument_id="SYN-LAB-01",
                calibration_id="SYN-CAL-01", calibration_sha256=None,
                calibrated_utc="2026-01-01T00:00:00Z", expires_utc="2026-02-01T00:00:00Z",
                uncertainty_N=50, min_runs=2, min_duration_us=1000000,
                max_gap_us=22000, max_age_us=2000, cells=cells)
    examples, templates = folder/"examples", folder/"templates"
    examples.mkdir(exist_ok=True)
    templates.mkdir(exist_ok=True)
    write_json(examples/"plan.json", plan)
    table(examples/"valid.csv", FIELDS, samples)
    stale = copy.deepcopy(samples)
    stale[65]["received_us"] += 7000
    table(examples/"stale.csv", FIELDS, stale)
    table(examples/"incomplete.csv", FIELDS, samples[:-51])
    table(templates/"measurements.csv", FIELDS, [])
    blank = {k: None for k in plan}
    blank.update(schema=VERSION, source="measured", cells=[dict(id=None,winding=None,
                 ranges={k:[None,None] for k in METRICS})])
    write_json(templates/"plan.json", blank)


if __name__ == "__main__":
    import argparse
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", required=True, type=Path)
    folder=cli.parse_args().out
    folder.mkdir(parents=True,exist_ok=False)
    build(folder)
