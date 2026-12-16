"""Check receipt rejection offline. Add --lab only for a trusted local Windows build."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
import csv
import io
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import receipts

LAB=None


def part(*rows):
    f=io.StringIO(newline="")
    w=csv.writer(f)
    w.writerow(receipts.COLUMNS)
    w.writerows(rows)
    return f.getvalue()


A=("a","tilt","3","3","1","TILT frames=4")
B=("b","window","0","0","1","178,0,1")
GOLD={x[0]:(x[1],x[2],x[5]) for x in (A,B)}


class Offline(unittest.TestCase):
    def test_one_or_several(self):
        expected={("tilt","3"):1,("window","0"):1}
        self.assertEqual(receipts.verify(GOLD,[part(A,B)]),expected)
        self.assertEqual(receipts.verify(GOLD,[part(B),part(A)]),expected)

    def test_every_column(self):
        for col in range(len(A)):
            row=list(A)
            row[col]+="0"
            with self.assertRaises(ValueError):
                receipts.verify(GOLD,[part(row,B)])

    def test_joint_exit_change(self):
        row=list(A)
        row[2]=row[3]="0"
        with self.assertRaises(ValueError):
            receipts.verify(GOLD,[part(row,B)])

    def test_selection_and_shape(self):
        for parts in ([],[part()],[part(A)],[part(A,B),part(B)],[part(A,B),part()],
                      [part(A,A,B)],[part(A,B[:-1])],[part(A,(*B,"x"))],
                      [part(A,B).replace("expected_exit","old_exit")]):
            with self.assertRaises(ValueError):
                receipts.verify(GOLD,parts)

    def test_catalog_pin(self):
        with self.assertRaises(ValueError):
            receipts.reference(b"not the release table","all")

    def test_unicode_capture(self):
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/"sample.csv"
            for enc in ("utf-8","utf-8-sig","utf-16"):
                path.write_bytes(part(A,B).encode(enc))
                self.assertEqual(receipts.text(path),part(A,B))


class Windows(unittest.TestCase):
    def setUp(self):
        if LAB is None:
            self.skipTest("Use --lab with a trusted local Windows build")
        self.exe=LAB/"OpenTriplex-Lab.exe"

    def call(self,*args,rc=0,data="",exe=None):
        proc=subprocess.run([exe or self.exe,*args],input=data.encode("ascii"),
                            capture_output=True,timeout=120)
        self.assertEqual(proc.returncode,rc,(args,proc.stderr[:300]))
        return proc.stdout.decode("utf-8").replace("\r\n","\n")

    def test_choices(self):
        self.assertIn("Windows x64",self.call("--help"))
        self.assertIn("English",self.call(data="q\n"))
        self.assertIn("Quick review",self.call(data="l\nq\n"))
        for cmd in (["--suite","fake"],["--case",".."],["--case","nominal","--part","1/1"],
                    ["--case","nominal","--case","other"],["--lang","fr"],["--csv","--csv"],
                    ["--suite","demo","--part","0/2"],["--part","3/2"],["--part","1/33"],
                    ["--part","1//2"],["--suite","outages","--part","2/2"]):
            self.call(*cmd,rc=2)

    def test_adverse(self):
        self.assertIn("code=NO_EXIT",self.call("--case","loss-hover"))
        self.assertIn("after_commit=1",self.call("--case","gh/tilt_checked_post"))
        self.assertIn("committed=7608",self.call("--case","vx/tilt_checked_pre"))
        self.assertIn("653,17,0,4,2,0,2,0,8,0,10",self.call("--case","vx/delay/blind"))

    def test_receipts(self):
        ref=receipts.reference((LAB/"cases.csv").read_bytes(),"demo")
        results=[self.call("--suite","demo","--part",str(i)+"/3","--csv") for i in (1,2,3)]
        self.assertEqual(sum(receipts.verify(ref,results).values()),32)

    def test_moved_folder_and_incomplete_copy(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)/"SIL 验证"
            (folder/"bin").mkdir(parents=True)
            exe=folder/self.exe.name
            shutil.copyfile(self.exe,exe)
            self.call("--case","nominal",exe=exe,rc=4)
            for image in (LAB/"bin").glob("*.exe"):
                shutil.copyfile(image,folder/"bin"/image.name)
            self.assertIn("MATCH",self.call("--case","vx/boot/power_cut",exe=exe))
            # Corrupt a disposable copy of a non-selected child, never a launch target.
            with (folder/"bin"/"triplex_outages.exe").open("ab") as f:
                f.write(b"changed")
            self.call("--case","nominal",exe=exe,rc=4)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--lab",type=Path,help="Run programs in this trusted local lab")
    args=p.parse_args()
    if args.lab:
        if sys.platform!="win32":p.error("--lab requires Windows")
        LAB=args.lab.resolve(strict=True)
    suite=unittest.TestSuite()
    for cls in ([Offline,Windows] if LAB else [Offline]):
        suite.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(cls))
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(0 if result.wasSuccessful() else 1)
