# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise rejection on in-memory mutations of actual host artifacts."""

import json
import unittest
from unittest.mock import patch

import cutsets
import verify


def receipt(files, changes):
    current = json.loads(files["receipt.json"])
    return files | {"receipt.json": json.dumps(current | changes).encode()}


def rehash(files, trace):
    return receipt(files | {"trace.csv": trace}, {
        "trace_sha256": verify.digest(trace),
        "trace_lf_sha256": verify.digest(trace.replace(b"\r\n", b"\n")),
    })


def change_frame(files, frame, changes):
    lines = files["trace.csv"].decode("ascii").splitlines()
    fields = lines[0].split(",")
    cells = lines[frame + 1].split(",")
    for field, value in changes.items():
        cells[fields.index(field)] = str(value)
    lines[frame + 1] = ",".join(cells)
    return rehash(files, ("\n".join(lines) + "\n").encode())


class ReviewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.engine = verify.engine_hash(cls.options.build)
        cls.cases = verify.registers()
        cls.files = {name: verify.load_files(cls.options.run / name) for name in cls.cases}
        for name, files in cls.files.items():
            verify.check_case(cls.cases[name], files, cls.engine)

    def reject(self, name, files, reason):
        with self.assertRaisesRegex(ValueError, reason):
            verify.check_case(self.cases[name], files, self.engine)

    def test_receipt(self):
        files = self.files["nominal"]
        for field, value in (("layer", "target"), ("trace_schema", "unknown"), ("passed", 1),
                             ("exit_code", False), ("engine_sha256", "1" * 64), ("argv", ["1"]),
                             ("scenario_sha256", "2" * 64), ("trace_sha256", "3" * 64),
                             ("trace_lf_sha256", "4" * 64), ("observed", {}), ("id", "other")):
            with self.subTest(field=field):
                self.reject("nominal", receipt(files, {field: value}), "receipt " + field)
        self.reject("nominal", receipt(files, {"extra": 0}), "receipt schema")
        self.reject("nominal", files | {"receipt.json": b'{"id":1,"id":1}'}, "duplicate JSON key")

    def test_copied_inputs_and_diagnostics(self):
        files = self.files["nominal"]
        altered = files["scenario.json"] + b" "
        self.reject("nominal", receipt(files | {"scenario.json": altered},
                                       {"scenario_sha256": verify.digest(altered)}), "scenario copy")
        self.reject("nominal", files | {"stderr.txt": b"warning"}, "diagnostics")
        self.reject("nominal", {k: v for k, v in files.items() if k != "stderr.txt"}, "incomplete")

    def test_structure(self):
        files = self.files["combined-split"]
        lines = files["trace.csv"].splitlines(keepends=True)
        for trace in (b"".join(lines[:-1]), b"".join(lines + lines[-1:])):
            self.reject("combined-split", rehash(files, trace), "attempt count")
        self.reject("combined-split", rehash(files, files["trace.csv"].replace(b"seen9", b"seen8")),
                    "trace schema")

    def test_rehashed_rows(self):
        for name, frame, field, value in (
                ("nominal", 8, "commit_count", 8),
                ("nominal", 15, "accepted", 59),
                ("both-paths-one-source", 200, "votes9", 4),
                ("both-paths-one-source", 200, "no_pair", 511),
                ("combined-split", 200, "split", 513),
                ("combined-split", 200, "committed", 1),
                ("combined-split", 200, "selected", 0),
                ("combined-split", 200, "seen9", 7),
                ("low-altitude-station-loss", 400, "phase", "hover"),
                ("low-altitude-station-loss", 1003, "flight", "OK"),
                ("reentry-second-fault", 221, "proposals", 7),
                ("veto-on-backup-path", 220, "permit_b", 7)):
            with self.subTest(name=name, frame=frame, field=field):
                self.reject(name, change_frame(self.files[name], frame, {field: value}),
                            f"frame {frame} {field}")

    def test_consistent_but_different_winner(self):
        files = self.files["nominal"]
        frame = 14
        fields = files["trace.csv"].splitlines()[frame + 1].split(b",")
        other = (int(fields[verify.FIELDS.index("selected")]) + 1) % 3
        changes = {f"winner{n}": other for n in verify.NODES} | {"selected": other}
        self.reject("nominal", change_frame(files, frame, changes), "reviewed LF trace hash")

    def test_newlines(self):
        files = self.files["nominal"]
        lf = files["trace.csv"].replace(b"\r\n", b"\n")
        for raw in (lf, lf.replace(b"\n", b"\r\n")):
            verify.check_case(self.cases["nominal"], rehash(files, raw), self.engine)

    def test_open_allocations(self):
        real_table = verify.table

        for file, item, field, value, message in (
                ("trace.csv", "SYS-05", "status", "CLOSED", "OPEN"),
                ("gates.csv", "A07", "status", "CLOSED", "OPEN"),
                ("hil_cases.csv", "H08", "execution", "PASS", "plan status"),
                ("allocation.csv", "F05", "cases", "nominal", "F05 cases"),
                ("allocation.csv", "F04", "plans", "H03 H08", "F04 plans"),
                ("allocation.csv", "F03", "parents", "SW-05", "incomplete review allocation")):
            def modified(path, key, keys):
                result = real_table(path, key, keys)
                if path.name == file:
                    result[item][field] = value
                return result

            with self.subTest(file=file, item=item), patch.object(verify, "table", modified):
                with self.assertRaisesRegex(ValueError, message):
                    verify.registers()

    def test_quorum_and_split_are_different(self):
        cuts = cutsets.verify()
        self.assertIn(frozenset(["A1", "A2", "B1", "B2"]), cuts["copies"])
        self.assertEqual(cutsets.delivered({"A", "B1"}), {"2", "3"})
        self.assertEqual(cutsets.delivered({"A"}), {"1", "2", "3"})
        self.assertEqual(cutsets.delivered({"C"}), {"3"})


if __name__ == "__main__":
    ReviewTests.options = verify.arguments()
    unittest.main(argv=["test_verify.py"])
