# SPDX-License-Identifier: GPL-3.0-or-later
"""Deliberate miswires. No CAD source or evidence file is modified."""
import copy
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cad"))
from review import ROOT, rule_check, tables
from layout_review import board_check, check_drc, check_severities, many, parse


class TestBench(unittest.TestCase):
    def setUp(self):
        self.parts, self.pins = tables()

    def reject(self, sheet, ref, number, *, net=None, kind=None):
        key = sheet, ref, number
        node, name, role = self.pins[key]
        edited = self.pins | {key: (net or node, name, kind or role)}
        with self.assertRaises(ValueError):
            rule_check(self.parts, edited)

    def test_clean(self):
        self.assertEqual(dict(rule_check(self.parts, self.pins)),
                         {"Link": 25, "Lane": 50, "Sense": 17, "Branch": 10})
        self.assertEqual((len(self.parts), len(self.pins)), (168, 457))

    def test_branch_coupling(self):
        self.reject("Branch", "J7", 2, net="BAR_SDA")
        self.reject("Branch", "J1", 6, net="MAG_SCL")
        self.reject("Branch", "R5", 1, net="MAG_3V3")
        self.reject("Branch", "J6", 2, kind="output")
        self.reject("Branch", "TP9", 1, net="BAR_SCL")

    def test_permit_miswire_survives_generic_erc(self):
        self.reject("Lane", "J10", 8, net="B_PERMIT")

    def test_monitor_reads_request_instead_of_physical_echo(self):
        self.reject("Lane", "J5", 5, net="A_REQ")

    def test_power_and_uart(self):
        for ref, k, net in [("TP6", 1, "IO_GND"), ("U7", 7, "TX_COM"), ("U1", 3, "IO_3V3"),
                            ("U2", 5, "IO_GND"), ("D1", 1, "FUSED"), ("C4", 2, "IO_GND")]:
            with self.subTest(ref=ref):
                self.reject("Link", ref, k, net=net)

    def test_permit_bypass(self):
        for ref, k, net in [("U1", 1, "WD_OK"), ("U2", 2, "HEALTH"), ("U3", 2, "FRAME_OK"),
                            ("U4", 1, "READY"), ("U10", 2, "READY"), ("U20", 2, "SLOT_OK")]:
            with self.subTest(ref=ref):
                self.reject("Lane", ref, k, net=net)

    def test_sense(self):
        self.reject("Sense", "J5", 2, net="SCL")
        self.reject("Sense", "J8", 4, net="SENS_GND")
        self.reject("Sense", "J3", 4, net="MOSI")

    def test_pin_directions(self):
        self.reject("Lane", "J3", 1, kind="output")
        self.reject("Link", "U3", 4, kind="passive")
        self.reject("Lane", "J3", 5, kind="input")

    def test_resistor_substitution(self):
        parts = self.parts | {("Lane", "R7"): "47k"}
        with self.assertRaises(ValueError):
            rule_check(parts, self.pins)


class TestLayout(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = parse((ROOT / "Sense.kicad_pcb").read_text(encoding="utf-8"))
        cls.records = tables()

    def setUp(self):
        self.board = copy.deepcopy(self.source)

    def reject(self, reason):
        with self.assertRaisesRegex(ValueError, reason):
            board_check(self.board, *self.records)

    def test_layout(self):
        self.assertEqual(board_check(self.board, *self.records), (36, 81, 65, 2))

    def test_swapped_harness_signals(self):
        fp = next(f for f in many(self.board, "footprint") if f[1].endswith("Header_8_Y"))
        pads = many(fp, "pad")
        left, right = (many(p, "net")[0] for p in pads[4:6])
        left[1:], right[1:] = right[1:], left[1:]
        self.reject("pin mismatch")

    def test_open_clock(self):
        code = next(net[1] for net in many(self.board, "net") if net[2] == "/SCK")
        track = next(t for t in many(self.board, "segment") if many(t, "net")[0][1] == code)
        self.board.remove(track)
        self.reject("open route")

    def test_cross_domain_track(self):
        track = copy.deepcopy(many(self.board, "segment")[0])
        many(track, "end")[0][1] = "160.41"
        self.board.append(track)
        self.reject("domain separation")

    def test_return_bridge(self):
        zone = many(self.board, "zone")[0]
        other = many(self.board, "zone")[1]
        for key in ("net", "net_name"):
            many(other, key)[0][1] = many(zone, key)[0][1]
        self.reject("return")

    def test_stale_fill(self):
        zone = many(self.board, "zone")[0]
        poly = many(zone, "filled_polygon")[0]
        many(many(poly, "pts")[0], "xy")[0][1] = "161"
        self.reject("domain separation")

    def test_drc_evidence(self):
        clean = dict(source="Sense.kicad_pcb", included_severities=["warning", "error"],
                     violations=[], unconnected_items=[], schematic_parity=[])
        check_drc(clean)
        for k in ["violations", "unconnected_items", "schematic_parity"]:
            with self.assertRaises(ValueError):
                check_drc(clean | {k: ["error"]})
        with self.assertRaises(ValueError):
            check_drc(clean | {"included_severities": ["error"]})

    def test_kicad_902_live_only(self):
        old = dict(source="Sense.kicad_pcb", kicad_version="9.0.2",
                   violations=[], unconnected_items=[], schematic_parity=[])
        check_drc(old, live=True)
        with self.assertRaises(ValueError):
            check_drc(old)
        for key in ("violations", "unconnected_items", "schematic_parity"):
            with self.assertRaises(ValueError):
                check_drc(old | {key: ["warning"]}, live=True)
            with self.assertRaises(ValueError):
                check_drc({k: v for k, v in old.items() if k != key}, live=True)
        with self.assertRaises(ValueError):
            check_severities({"kicad_version": "9.0.9"}, live=True)
        for value in ([], None, ["error"], ["warning"], "error,warning"):
            with self.assertRaises(ValueError):
                check_severities(old | {"included_severities": value}, live=True)


if __name__ == "__main__":
    unittest.main()
