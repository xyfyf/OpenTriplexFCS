"""Check private-input handling without a compiler installation or licensed files."""
# SPDX-License-Identifier: GPL-3.0-or-later
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import ports11
import intake11
import abi11
import contracts11


class Project(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.manifest = self.root / "integration.json"
        self.inputs = {}
        for key in ports11.ITEMS:
            p = self.root/("p11_project.h" if key == "mapping" else key)
            p.write_bytes(("UNIT TEST "+key).encode("ascii"))
            self.inputs[key] = {"path": p.name, "sha256": ports11.digest(p)}
        self.cfg = dict(format="P11-1", target="vxworks653", board="test", processor="test",
                        toolchain_version="test", sdk_version="test", bsp_version="test",
                        review_id="test", flags=[], inputs=self.inputs)

    def save(self):
        data_set = contracts11.synthetic(self.cfg["target"])
        sched = data_set["module_schedule"]["body"]
        for key in intake11.KEYS:
            row = intake11.form(self.cfg, key)
            body = row["body"]
            if key == "sdk_record":
                vx = self.cfg["target"] == "vxworks653"
                body.update(layout=abi11.synthetic(self.cfg["target"]), tick_ns=sched["tick_ns"], stack_unit_bytes=sched["stack_unit_bytes"],
                            apex_revision="unit-only", name_bytes=32 if vx else 24,
                            process_id_bytes=4 if vx else 2, port_id_bytes=4 if vx else 2, message_size_bytes=4,
                            services=dict.fromkeys(intake11.SERVICES, "unit-only"))
            else:
                row["body"] = dict.fromkeys(body, "unit-only")
            data_set[key] = row
        for key, data in data_set.items():
            # Keep altered or missing file references intact for negative tests.
            if self.inputs.get(key, {}).get("path") == key:
                path = self.root/key
                path.write_text(json.dumps(data), encoding="ascii")
                self.inputs[key]["sha256"] = ports11.digest(path)
        self.manifest.write_text(json.dumps(self.cfg), encoding="utf8")

    def reject(self):
        self.save()
        with self.assertRaises(ValueError):
            ports11.project(self.cfg["target"], self.manifest)

    def test_no_execution(self):
        with patch("ports11.subprocess.run") as run:
            for family in ports11.FAMILIES:
                self.cfg["target"] = family
                self.save()
                ports11.external(family, self.manifest, None)
            run.assert_not_called()

    def test_no_sdk(self):
        for family in ports11.FAMILIES:
            with self.assertRaises(ValueError):
                ports11.project(family, None)

    def test_wrong_family(self):
        self.save()
        with self.assertRaises(ValueError):
            ports11.project("integrity178", self.manifest)

    def test_reference_change(self):
        self.save()
        (self.root/"bsp_record").write_bytes(b"other")
        with self.assertRaisesRegex(ValueError, "unpinned"):
            ports11.project(self.cfg["target"], self.manifest)

    def test_omission(self):
        self.inputs.pop("hm_table")
        self.reject()

    def test_incomplete(self):
        self.cfg["review_id"] = "TBD"
        self.reject()

    def test_overrides(self):
        for arg in ("-DP11_HOST=1", "@response", "-oother", "-include", "-ffast-math", "-E", "-Ofast",
                    "-DOTF11_REPLAY_MATH", "-DOTF11_REPLAY_MATH=1"):
            self.cfg["flags"] = [arg]
            self.reject()

    def test_reuse(self):
        self.inputs["memory_map"] = self.inputs["hm_table"]
        self.reject()

    def test_output_isolation(self):
        self.save()
        with self.assertRaises(ValueError):
            ports11.external("vxworks653", self.manifest, ports11.ROOT/"out")

    def test_duplicate_fields(self):
        self.save()
        self.manifest.write_text('{"target":"vxworks653",'+json.dumps(self.cfg)[1:], encoding="utf8")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            ports11.project("vxworks653", self.manifest)

    def test_invalid_schedule_with_good_digest(self):
        self.save()
        data = contracts11.synthetic("vxworks653")["module_schedule"]
        data["body"]["windows"][12]["duration_ns"] = 3_499_999
        path = self.root/"module_schedule"
        path.write_text(json.dumps(data), encoding="ascii")
        self.inputs["module_schedule"]["sha256"] = ports11.digest(path)
        self.manifest.write_text(json.dumps(self.cfg), encoding="ascii")
        with patch("ports11.subprocess.run") as run:
            with self.assertRaisesRegex(ValueError, "uncovered"):
                ports11.external("vxworks653", self.manifest, self.root/"obj")
            run.assert_not_called()

    def test_disabled_templates(self):
        root = self.root/"empty"
        with patch("ports11.subprocess.run") as run, patch("builtins.print"):
            intake11.templates(root)
            for family in ports11.FAMILIES:
                with self.assertRaisesRegex(ValueError, "identity"):
                    ports11.project(family, root/family/"p11-private.json")
                self.assertIn("#error", (root/family/"p11_project.h").read_text(encoding="ascii"))
            with self.assertRaises(FileExistsError):
                intake11.templates(root)
            with self.assertRaises(ValueError):
                intake11.templates(ports11.ROOT/"inputs")
            run.assert_not_called()

    def test_service_contract(self):
        for family in ports11.FAMILIES:
            self.cfg["target"] = family
            for name, field, value in (
                ("sdk_record", "services", {}), ("sdk_record", "apex_revision", "TBD"),
                ("sdk_record", "stack_unit_bytes", 7), ("sdk_record", "tick_ns", 3),
                ("sdk_record", "message_size_bytes", True), ("sdk_record", "name_bytes", 7),
                ("bsp_record", "scheduler", ""), ("bsp_record", "cache_dma", "TBD"),
                ("bsp_record", "time_source", None), ("bsp_record", "warm_epoch", "unknown"),
                ("bsp_record", "isolation", "TBD"), ("sdk_record", "processor", "other"),
            ):
                with self.subTest(family=family, field=field):
                    self.save()
                    path = self.root/name
                    data = contracts11.read(path)
                    (data if field == "processor" else data["body"])[field] = value
                    path.write_text(json.dumps(data), encoding="ascii")
                    self.inputs[name]["sha256"] = ports11.digest(path)
                    self.manifest.write_text(json.dumps(self.cfg), encoding="utf8")
                    with self.assertRaises(ValueError):
                        ports11.project(family, self.manifest)

    def test_controlled_layout(self):
        for family in ports11.FAMILIES:
            self.cfg["target"] = family
            self.save()
            report = ports11.project(family, self.manifest)[2]
            self.assertEqual(abi11.unit(report["layout"]).count("static_assert"), 32)
            for name in abi11.STRUCTS:
                for flaw in ("omit", "wrong", "bool", "overlap", "outside", "align", "structure"):
                    with self.subTest(family=family, record=name, flaw=flaw):
                        layout = abi11.synthetic(family)
                        row = layout[name]
                        keys = list(row["members"])
                        a, b = [row["members"][key] for key in keys[:2]]
                        if flaw == "omit":
                            del row["members"][keys[0]]
                        if flaw == "wrong":
                            a[1] = 0
                        if flaw == "bool":
                            b[0] = True
                        if flaw == "overlap":
                            b[0] = a[0]
                        if flaw == "outside":
                            b[0] = row["size"]
                        if flaw == "align":
                            row["alignment"] = 3
                        if flaw == "structure":
                            row["size"] += 1
                        with self.assertRaises(ValueError):
                            abi11.validate(layout, report)

    def test_receipt(self):
        def stub(args, **unused):
            # Unit test of the receipt only. No external compiler is run.
            self.assertTrue(set(ports11.CXXFLAGS) <= set(args))
            self.assertTrue(args[args.index("-c")+1].endswith(".cpp"))
            self.assertIn("-DP11_EXTERNAL=1", args)
            self.assertIn("-DP11_REVIEW_TICK_NS=1", args)
            self.assertIn("-DP11_REVIEW_MAJOR_NS=100000000", args)
            self.assertIn("-DP11_REVIEW_PHASE_NS=0", args)
            self.assertIn("-DP11_REVIEW_CLOCK_ERROR_NS=10000", args)
            self.assertIn("-DP11_VXWORKS653=1", args)
            self.assertNotIn("-DP11_HOST=1", args)
            self.assertIn("-c", args)
            Path(args[-1]).write_bytes(b"UNIT TEST: NO EXECUTABLE CODE")
        self.save()
        dest = self.root/"valid"
        with patch("ports11.subprocess.run", side_effect=stub), patch("builtins.print"):
            ports11.external("vxworks653", self.manifest, dest)
        receipt = contracts11.read(dest/"object-receipt.json")
        self.assertEqual(len(receipt["objects"]), 1+len(ports11.SOURCES))
        self.assertEqual(receipt["objects"][0]["source"], "abi-review.cpp")
        self.assertEqual(receipt["objects"][0]["source_sha256"], ports11.digest(dest/"abi-review.cpp"))
        self.assertEqual(len(receipt["project_headers"]), len(ports11.HEADERS))
        self.assertEqual(receipt["status"], "OBJECTS_ONLY")
        self.assertEqual(receipt["hardware"], "NOT_RUN")
        self.assertEqual(receipt["link"], "NOT_RUN")
        self.assertEqual(receipt["sdk_authenticity"], "UNVERIFIED")

    def test_changed_input_during_compile(self):
        self.save()
        dest = self.root/"mismatch"
        def mutate(args, **unused):
            (self.root/"hm_table").write_bytes(b"altered")
            Path(args[-1]).write_bytes(b"UNIT TEST")
        with patch("ports11.subprocess.run", side_effect=mutate):
            with self.assertRaises(ValueError):
                ports11.external("vxworks653", self.manifest, dest)
        self.assertFalse((dest/"object-receipt.json").exists())

    def test_extended_partition_receipt(self):
        def stub(args, **unused):
            self.assertIn("-DP11_ENABLE_BENCH12=1", args)
            self.assertIn("-DP11_EXTERNAL=1", args)
            self.assertNotIn("-DP11_HOST=1", args)
            self.assertIn("-c", args)
            Path(args[-1]).write_bytes(b"UNIT TEST: NO EXECUTABLE CODE")
        for family in ports11.FAMILIES:
            self.cfg["target"] = family
            self.save()
            dest = self.root/family
            with patch("ports11.subprocess.run", side_effect=stub), patch("builtins.print"):
                ports11.external(family, self.manifest, dest, bench12=True)
            receipt = contracts11.read(dest/"object-receipt.json")
            self.assertIs(receipt["bench12"], True)
            self.assertEqual(receipt["status"], "OBJECTS_ONLY")
            self.assertEqual(receipt["hardware"], "NOT_RUN")
            units = {r["source"] for r in receipt["objects"]}
            for path in ports11.BENCH_SOURCES:
                self.assertIn(path.relative_to(ports11.ROOT).as_posix(), units)
            self.assertFalse(any(x.endswith(("main12.cpp", "host12.cpp")) for x in units))
            headers = receipt["project_headers"]
            self.assertIn("engineering/sensors/frontend/nav_update.inc", headers)
            for path in ports11.BENCH_HEADERS:
                self.assertEqual(headers[path.relative_to(ports11.ROOT).as_posix()], ports11.digest(path))

    def test_extended_partition_arguments(self):
        script = Path(__file__).with_name("run.py")
        for argv, reason in [
            ([], "require an explicit --target family"),
            (["--target", "vxworks653"], "requires the explicit object-only build"),
            (["--target", "integrity178", "--cc", "g++"], "Host flags are incompatible"),
        ]:
            result = subprocess.run([sys.executable, "-B", script, "--bench12", *argv],
                                    text=True, capture_output=True, timeout=30)
            self.assertEqual(result.returncode, 2)
            self.assertIn(reason, result.stderr)
            self.assertEqual(result.stdout, "")

    def test_failed_compilation(self):
        self.save()
        dest = self.root/"obj"
        with patch("ports11.subprocess.run") as run:
            with self.assertRaises(ValueError):
                ports11.external("vxworks653", self.manifest, dest)
            run.assert_called_once()
            self.assertFalse((dest/"object-receipt.json").exists())


if __name__ == "__main__":
    unittest.main()
