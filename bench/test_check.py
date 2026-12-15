"""All inputs including the measured-path fixture are synthetic, in temporary storage."""
from pathlib import Path
import copy
import csv
import json
import tempfile
import unittest

from check import FIELDS, digest, process, table
from examples import build, write_json


class ArchiveChecks(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.base = Path(t.name)
        build(self.base)
        self.plan = self.base/"examples/plan.json"
        self.raw = self.base/"examples/valid.csv"
        self.out = self.base/"output"
        self.p = json.loads(self.plan.read_text())
        with self.raw.open() as f:
            self.rows = list(csv.DictReader(f))

    def evaluate(self, expected, source="synthetic", certificate=None, write=True):
        if write:
            table(self.raw, FIELDS, self.rows)
            write_json(self.plan, self.p)
        report = process(self.plan, self.raw, source, self.out, certificate)
        self.assertEqual(report["code"], expected, report)
        self.assertEqual(report["inputs"]["samples"]["sha256"], digest(self.raw.read_bytes()))
        self.assertEqual(report, json.loads((self.out/"audit.json").read_text(encoding="utf-8")))
        if expected != "QUALITY_OK":
            self.assertEqual(report["result"], "REJECT")
            self.assertEqual(report["outputs"], {})
            self.assertFalse((self.out/"cells.csv").exists())
        else:
            self.assertEqual(report["result"], "REVIEW_ONLY")
            for file, sha in report["outputs"].items():
                self.assertEqual(sha, digest((self.out/file).read_bytes()))

    def test_happy_path(self):
        self.evaluate("QUALITY_OK")
        with (self.out/"cells.csv").open() as f:
            a=list(csv.DictReader(f))
        self.assertEqual(len(a),4)
        self.assertEqual((a[0]["screened_N"],a[0]["limiting_row"]),("10393","53"))
        self.assertEqual(a[0]["observed_peak_power_W"],"302736")

    def test_missing_cell_repeat(self):
        self.rows=self.rows[:-51]
        self.evaluate("COVERAGE")

    def test_age(self):
        self.rows[2]["received_us"]="43000"
        self.evaluate("AGE")

    def test_future(self):
        self.rows[2]["received_us"]="39999"
        self.evaluate("AGE")

    def test_gap(self):
        del self.rows[2]
        self.evaluate("CADENCE")

    def test_timestamp_replay(self):
        self.rows[2]=self.rows[1]
        self.evaluate("CADENCE")

    def test_different_cell_in_run(self):
        self.rows[2]["cell"]="warm"
        self.evaluate("RUN_META")

    def test_wrong_winding(self):
        self.rows[2]["winding"]="single_B"
        self.evaluate("CELL")

    def test_calibration_expiry_at_first_sample(self):
        self.p["expires_utc"]=self.rows[0]["start_utc"]
        self.evaluate("CAL_EXPIRED")

    def test_calibration_expiry_during_run(self):
        self.p["expires_utc"]="2026-01-11T09:00:01Z"
        self.evaluate("CAL_EXPIRED")

    def test_bad_dates(self):
        self.p["expires_utc"]="2026-02-30T00:00:00Z"
        self.evaluate("UTC")

    def test_truncated(self):
        del self.rows[-1]
        self.evaluate("DURATION")

    def test_repeated_measurements_renamed(self):
        for k in range(51):
            first = copy.deepcopy(self.rows[k])
            first.update({key:self.rows[51+k][key] for key in ["run_id","start_utc"]})
            first["thrust_N"]+=".0"
            self.rows[51+k]=first
        self.evaluate("DUPLICATE")

    def test_timestamps_overlap(self):
        self.rows[51]["start_utc"]=self.rows[0]["start_utc"]
        self.evaluate("OVERLAP")

    def test_wrong_units(self):
        self.raw.write_bytes(self.raw.read_bytes().replace(b"thrust_N",b"thrust_kN"))
        self.evaluate("HEADER",write=False)

    def test_wrong_width(self):
        self.raw.write_bytes(self.raw.read_bytes().replace(b",OK\n",b",OK,bad\n",1))
        self.evaluate("SHAPE",write=False)

    def test_invalid_number(self):
        self.rows[42]["thrust_N"]="NaN"
        self.evaluate("NUMERIC")

    def test_range(self):
        self.rows[3]["soc_pct"]="125"
        self.evaluate("RANGE")

    def test_source_lock(self):
        self.evaluate("SOURCE","measured")

    def test_mixed(self):
        self.rows[-1]["source"]="measured"
        self.evaluate("SOURCE")

    def test_quality(self):
        self.rows[3]["quality"]="stale"
        self.evaluate("QUALITY")

    def test_bad_plan(self):
        self.p["cells"][1]["id"]=self.p["cells"][0]["id"]
        self.evaluate("PLAN")

    def test_bad_uncertainty(self):
        self.p["uncertainty_N"]=-1
        self.evaluate("PLAN")

    def test_blank(self):
        self.rows=[]
        self.evaluate("EMPTY")

    def test_no_overwrite(self):
        self.out.mkdir()
        with self.assertRaises(FileExistsError):
            process(self.plan,self.raw,"synthetic",self.out)

    def fake_measured(self):
        # This verifies file binding only. There is no real calibration here.
        self.p["source"]="measured"
        cert=self.base/"fake-test-only.txt"
        cert.write_bytes(b"synthetic test of a file hash")
        self.p["calibration_sha256"]=digest(cert.read_bytes())
        for key in ["plan_id","article_id","instrument_id","calibration_id"]:
            self.p[key]=self.p[key].replace("SYN-","FIXTURE-")
        for r in self.rows:
            for key in ("source","plan_id","article_id"):
                r[key]=self.p[key]
        return cert

    def test_cert_missing(self):
        self.fake_measured()
        self.evaluate("CERT","measured")

    def test_cert_mismatch(self):
        cert=self.fake_measured()
        cert.write_bytes(b"changed")
        self.evaluate("CERT","measured",cert)

    def test_cert_binding_only(self):
        self.evaluate("QUALITY_OK","measured",self.fake_measured())


if __name__=="__main__":
    unittest.main(verbosity=2)
