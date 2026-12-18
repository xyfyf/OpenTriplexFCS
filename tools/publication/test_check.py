# SPDX-License-Identifier: GPL-3.0-or-later
"""Preflight regressions using synthetic placeholders and an isolated Git index."""

import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

import check


DOMAIN = "example" + ".invalid"
ADDRESS = "fixture+only" + chr(64) + DOMAIN
TOKEN = "gh" + "p_" + "x" * 36
WIN = "\\".join(["C:", "Users", "fixture", "sample"])
UNIX = "/" + "/".join(["home", "fixture", "sample"])
AUTH = "https" + "://" + "test:" + "x" * 16 + chr(64) + DOMAIN
CHECKER = Path(check.__file__).resolve()


class RuleTests(unittest.TestCase):
    def test_renamed_tables(self):
        fixed = ("frame sent paused reboot inhibited applied held different_view different_source "
                 "off_vector rejected late pending limits revalidated reference unavailable measured "
                 "tracking_alert allocation_limited thrust_bound peak_force_residual_n peak_moment_residual_nm "
                 "height_error_m height_m down_mps roll_rad pitch_rad tilt_rad peak_down_error_m raw_error_m")
        columns = fixed.split() + [f"{kind}{i}" for kind in
                                   "seen eligible votes winner blocked holds new_boot".split() for i in range(10)]
        self.assertEqual(len(columns), 101)
        with_inertial = columns + ["primary_step", "doppler_step", "pair_used"]
        comparison = ("onset_frame,onset_s,delta_down_mps,delta_crossing_s,baseline_attempts,"
                      "feedforward_attempts,baseline_crossing_s,feedforward_crossing_s,"
                      "baseline_down_mps,feedforward_down_mps,baseline_limits_frames,feedforward_limits_frames,"
                      "baseline_allocation_limited_frames,feedforward_allocation_limited_frames,"
                      "baseline_thrust_bound_frames,feedforward_thrust_bound_frames")
        timing = ("onset_frame,onset_s,profile,latch_us,legacy_attempts,latched_attempts,"
                  "legacy_crossing_s,latched_crossing_s,delta_crossing_s,legacy_held_frames,"
                  "latched_held_frames,delta_held_frames")
        observability = ("case,peak_down_error_m,max_abs_height_error_m,pair_frames,first_unavailable,"
                         "alarm_45_frames,alarm_12_frames,alarm_2_frames,first_alarm_45,"
                         "first_alarm_12,first_alarm_2,trace_sha256")
        for header, rule in ((",".join(columns), "distributed-summary"),
                             (timing, "timing-comparison"), (observability, "observability-comparison"),
                             (",".join(with_inertial), "distributed-summary"),
                             (comparison, "sensitivity-comparison")):
            data = (header + "\r\n").encode("utf-8-sig")
            self.assertIn((1, rule), list(check.inspect("example.data", data)))
        for name, header in (("summary.csv", b"frame,off_vector,seen0"),
                             ("comparison.csv", b"onset_frame,onset_s,delta_crossing_s")):
            self.assertEqual(list(check.inspect(name, header)), [])

    def test_renamed_trace_and_receipts(self):
        row = dict(frame=0, status=[], height_source=[], primary_down=[], nav_down=[], pending=0,
                   wire=[], allocation=[], end=[], command=[], plant=[])
        trace = (json.dumps(row) + "\n") * 2
        self.assertIn((1, "distributed-trace"), list(check.inspect("renamed.txt", trace.encode())))
        receipt = dict(engine_sha256="0" * 64, scenario_sha256="1" * 64, passed=False)
        for payload in (
                dict(receipt, schema="opentriplex-distributed-receipt-1", layer="host-process-sil"),
                dict(schema="opentriplex-distributed-receipt-1", layer="host-process-sil", passed=True,
                     scenario_sha256="1" * 64, summary_sha256="2" * 64, observed={}, motion_reference={}),
                dict(receipt, trace_schema="opentriplex-receiver-trace-1", layer="host-sil"),
                dict(schema="opentriplex-synthetic-irq-1", layer="synthetic-instruction",
                     elf_sha256="2" * 64, source_sha256={}, records=[]),
                dict(schema="opentriplex-synthetic-irq-readback-1", layer="synthetic-instruction",
                     elf_sha256="4" * 64, source_sha256={}, records=[]),
                dict(schema="opentriplex-virtual-mmio-1", layer="synthetic-instruction",
                     elf_sha256="3" * 64, source_sha256={}, records=[])):
            body = json.dumps(payload, indent=2, sort_keys=True).encode("utf-16")
            self.assertIn((1, "simulation-receipt"), list(check.inspect("other.data", body)))
        scenario = dict(schema="opentriplex-distributed-1", events=[], expect={})
        for safe in (scenario, {"frame": 0, "plant": []}, receipt,
                     {"schema": "opentriplex-distributed-receipt-1"}):
            self.assertEqual(list(check.inspect("example.json", json.dumps(safe).encode())), [])

    def test_renamed_static_study(self):
        large = dict(cases={"trim": {"thrust_N": [0] * 65000}}, inputs={},
                     schema="opentriplex-static-reserve-1")
        for data in (json.dumps(large).encode(), b"rating_N,total,trim,axis,box\n",
                     b"cg,x_m,y_m,lost,max_trim_N,max_axis_N,max_box_N,trim_rating_N,other\n"):
            self.assertIn((1, "static-reserve"), list(check.inspect("local.dat", data)))
        self.assertIn((0, "run-output"), list(check.inspect("outputs/certificates.json", b"{}")))

    def test_renamed_feedback_study(self):
        trial = dict(schema="opentriplex-feedback-shadow-1", cases={"gap-strict": {}})
        self.assertIn((1, "feedback-study"), list(check.inspect("result.data", json.dumps(trial).encode())))

    def test_renamed_yaw_descent_and_cpu_records(self):
        large = dict(cases={"cg0-loss0": [0]*60000}, inputs={}, schema="opentriplex-static-yaw-1")
        for body in (json.dumps(large), "rating_N,total,trim,within_174,yaw_limit_Nm,within_limit,free",
                     "cg,lost,trim_max_N,fixed_yaw_Nm,limited_yaw_Nm,nearest_weight_yaw_Nm,other"):
            self.assertIn((1, "static-yaw"), list(check.inspect("result.dat", body.encode())))
        title = ("family,id,terminal,onset_frame,thrust_tau_ms,descent,off_vector_frames,"
                 "lane0_confirm_frame,peak_request_step_n,clipped_station_frames")
        self.assertIn((1, "descent-comparison"), list(check.inspect("matrix.dat", title.encode())))
        self.assertIn((0, "run-output"), list(check.inspect("run/descent.csv", b"")))
        self.assertIn((0, "run-output"), list(check.inspect("output/recovery.csv", b"")))
        report = (",".join(sorted(check.RECOVERY)) + "\n").encode()
        self.assertIn((1, "recovery-comparison"), list(check.inspect("renamed.dat", report)))
        large = dict(records=[0]*60000, source_sha256={}, elf_sha256="1"*64,
                     layer="synthetic-instruction", schema="opentriplex-receiver-instructions-1")
        for unit in ("receiver", "loss", "rate"):
            large["schema"] = f"opentriplex-{unit}-instructions-1"
            with self.subTest(unit=unit):
                self.assertIn((1, "simulation-receipt"),
                              list(check.inspect("cpu.dat", json.dumps(large).encode())))

    def test_rendered_html_but_not_source_templates(self):
        head = '<!doctype html>\n<html><head><title>OpenTriplexFCS</title>'
        mark = '<meta name="opentriplex-output" content="local-lab">'
        viewer = (head + '</head><body><span data-t="viewer"></span>\n'
                  "<script>const [caseIndex, result, rows] = JSON.parse('/*DATA*/');</script></body></html>")
        lab = (head + mark + "</head></html>").encode("utf-8")
        page = viewer.replace("/*DATA*/", "[-1,2,[[0,1]]]").encode()
        self.assertIn((1, "local-lab"), list(check.inspect("index.bak", lab)))
        compare = lab.replace(b"local-lab", b"local-comparison")
        timing = lab.replace(b"local-lab", b"local-timing")
        descent = lab.replace(b"local-lab", b"local-descent")
        recovery = lab.replace(b"local-lab", b"local-recovery")
        self.assertEqual(list(check.inspect("recovery.html.in", recovery + b"@JS@")), [])
        self.assertIn((1, "local-recovery"), list(check.inspect("renamed", recovery)))
        self.assertEqual(list(check.inspect("review.html.in", descent)), [])
        self.assertIn((1, "local-descent"), list(check.inspect(
            "renamed", descent + b"const [lead, pairs, cases, samples] = [100,[],[],{}];")))
        self.assertEqual(list(check.inspect("timing.html.in", timing)), [])
        self.assertIn((1, "local-timing"), list(check.inspect(
            "chart.txt", timing + b"const runs = [[[9]]];")))
        self.assertEqual(list(check.inspect("contrast.html.in", compare)), [])
        self.assertIn((1, "local-comparison"), list(check.inspect(
            "summary.htm", compare + b"const cases = [[[1,2]]];")))
        self.assertIn((1, "local-viewer"), list(check.inspect("index.bak", page)))
        for path, data in (("page.html.in", viewer.encode()), ("build.py", b"html = '''" + lab + b"'''"),
                           ("build.py", b"html = '''" + page + b"'''"), ("docs.md", mark.encode()),
                           ("manual.html", head.encode() + b"</head></html>")):
            self.assertEqual(list(check.inspect(path, data)), [])

    def test_content(self):
        for value, rule in (
                (WIN, "user-path"), (WIN.replace("\\", "\\\\"), "user-path"),
                (UNIX, "user-path"), (UNIX.replace("home", "Users"), "user-path"),
                ("file://" + UNIX, "user-path"), (ADDRESS, "email"), (AUTH, "credential-url"),
                ("请勿公开" + ADDRESS + "地址", "email"),
                ("ssh" + "://a:b" + chr(64) + DOMAIN, "credential-url"),
                ("?access_" + "token=" + "x" * 25, "credential-url"),
                ("?to" + "ken=" + "x" * 25, "credential-url"),
                (TOKEN, "possible-key"), ("AK" + "IA" + "X" * 16, "possible-key"),
                ("-----BEGIN " + "OPENSSH PRIVATE " + "KEY-----", "possible-key"),
                ("sk" + "-" + "x" * 32, "possible-key"),
                ("client_" + 'secret = "' + "x" * 18 + '"', "possible-key")):
            for enc in ("utf-8", "utf-16", "utf-32"):
                with self.subTest(rule=rule, encoding=enc):
                    matches = list(check.inspect("note", ("safe\n" + value).encode(enc)))
                    self.assertIn((2, rule), matches)

    def test_paths_and_raw_outputs(self):
        for path, rule in (
                ("private/note", "restricted-material"), ("供应商资料/note", "restricted-material"),
                ("data/raw/flight.csv", "restricted-material"), ("secret.pem", "credential-file"),
                (".env.local", "credential-file"), ("id_ed25519", "credential-file"),
                ("out/trace.csv", "run-output"), ("out/receipt.json", "run-output"),
                ("out/trace.jsonl", "run-output"),
                ("out/observability.csv", "run-output"),
                ("out/stderr.txt", "run-output"), ("other/run.log", "raw-log"),
                ("runtime/scenarios.log", "raw-log"), ("runtime/trace.csv", "run-output"),
                ("renamed/" + ADDRESS, "email")):
            with self.subTest(rule=rule):
                self.assertIn((0, rule), list(check.inspect(path, b"fixture")))
        header = b"frame,committed,commit_count,stage,flight,phase,proposals,permit_a"
        self.assertIn((1, "receiver-trace"), list(check.inspect("renamed.csv", header)))

    def test_public_material(self):
        public = b"Copyright (C) Example contributors\nSPDX-License-Identifier: GPL-3.0-or-later\n"
        self.assertEqual(list(check.inspect("NOTICE.md", public)), [])
        self.assertEqual(list(check.inspect("example.svg", b"https://example.invalid/users/group")), [])
        self.assertEqual(list(check.inspect("image.png", b"\x89PNG\x00\x01")), [])
        self.assertIn((0, "credential-file"), list(check.inspect("binary.p12", b"\x00\x01")))
        self.assertEqual(list(check.inspect("out/summary.csv", b"id,number\n")), [])
        pointer = b"version https://git-lfs.github.com/spec/v1\n"
        self.assertIn((1, "unreviewed-lfs"), list(check.inspect("pointer", pointer)))


class GitTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.env = {k: v for k, v in os.environ.items() if not k.upper().startswith("GIT_")}
        self.env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1", GIT_ALLOW_PROTOCOL="")
        self.git("init", "-q")
        self.file = self.root / "draft.txt"

    def git(self, *args):
        return subprocess.run(["git", *args], cwd=self.root, env=self.env, check=True,
                              capture_output=True).stdout.decode("ascii").strip()

    def preflight(self, *args, status, cwd=None):
        proc = subprocess.run([sys.executable, "-B", CHECKER, *args], cwd=cwd or self.root,
                              env=self.env, capture_output=True)
        self.assertEqual(proc.returncode, status)
        report = (proc.stdout + proc.stderr).decode("ascii")
        for line in report.splitlines():
            safe = (r"item \d+ line \d+ [a-z-]+|Inspected \d+ entries\. Binary bodies skipped \d+\. "
                    r"Findings \d+\.|Preflight incomplete\. Check local Git objects, index and revision\.")
            self.assertTrue(re.fullmatch(safe, line) is not None, "unsafe output format")
        for sensitive in (ADDRESS, TOKEN, "draft.txt", WIN, UNIX, AUTH):
            self.assertFalse(sensitive in report, "input exposed")
        return report

    def test_staged_blob_and_frozen_tree(self):
        self.file.write_text("\n".join([ADDRESS, WIN, TOKEN, UNIX, AUTH]), encoding="utf-8")
        self.git("add", "draft.txt")
        snapshot = self.git("write-tree")
        self.file.write_text("clean", encoding="utf-8")
        nested = self.root / "sub"
        nested.mkdir()
        result = self.preflight("--staged", status=1, cwd=nested)
        self.assertIn("line 1 email", result)
        self.assertIn("line 3 possible-key", result)
        self.git("add", "draft.txt")
        self.file.write_text(TOKEN, encoding="utf-8")
        self.preflight("--staged", status=0)
        self.preflight("--tree", snapshot, status=1)
        self.preflight("--tree", self.git("write-tree"), status=0)

    def test_renamed_and_removed(self):
        self.file.write_bytes(b"fixture")
        self.git("add", "draft.txt")
        self.git("mv", "draft.txt", ADDRESS)
        self.assertIn("line 0 email", self.preflight("--staged", status=1))
        self.git("rm", "--cached", "-q", ADDRESS)
        self.assertIn("Inspected 0 entries", self.preflight("--staged", status=0))

    def test_revision_errors_are_redacted(self):
        self.preflight("--tree", ADDRESS, status=2)
        self.preflight("--tree", "--" + TOKEN, status=2)

    def test_generated_page_hidden_by_working_edit(self):
        self.file.write_bytes(b'<!doctype html>\n<meta name="opentriplex-output" content="local-lab">')
        self.git("add", "draft.txt")
        snapshot = self.git("write-tree")
        self.file.write_bytes(b"safe")
        for args in (("--staged",), ("--tree", snapshot)):
            self.assertIn("line 1 local-lab", self.preflight(*args, status=1))

    def test_link_target_and_binary_filename(self):
        self.file.write_text(UNIX, encoding="utf-8")
        oid = self.git("hash-object", "-w", "draft.txt")
        self.git("update-index", "--add", "--cacheinfo", "120000," + oid + ",link")
        (self.root / "sensitive.p12").write_bytes(b"\x89\x00")
        self.git("add", "sensitive.p12")
        result = self.preflight("--staged", status=1)
        self.assertIn("line 1 user-path", result)
        self.assertIn("line 0 credential-file", result)
        self.assertIn("Binary bodies skipped 1", result)

    def test_unavailable_blob(self):
        self.file.write_bytes(b"placeholder")
        missing = self.git("hash-object", "draft.txt")
        self.git("update-index", "--add", "--info-only", "--cacheinfo", "100644," + missing + ",item")
        self.preflight("--staged", status=2)


if __name__ == "__main__":
    unittest.main()
