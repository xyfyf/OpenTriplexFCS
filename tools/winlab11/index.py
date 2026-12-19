"""Build the offline lab index from v0.11's published records, without running any EXE.
SPDX-License-Identifier: GPL-3.0-or-later
Use --check for a platform-independent integrity check or --build and --out
for a new external directory. Supply trusted, locally built programs only.
"""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import struct
import sys
from unittest.mock import patch
import receipts

if not __debug__:
    raise SystemExit("Run with assertions enabled")
ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument("--check", action="store_true", help="Check offline records only")
ap.add_argument("--build", type=Path, help="Trusted default Release x64 CMake output")
ap.add_argument("--out", type=Path, help="New folder outside the checkout")
args = ap.parse_args()
if args.check:
    if args.build or args.out:
        ap.error("--check has no build or output folder")
elif not (args.build and args.out):
    ap.error("Supply --check or both --build and --out")
source_dir = Path(__file__).resolve().parent
src = source_dir.parents[1]
data = src/"docs/v011/data"
portable = src/"docs/v011/portability"
sys.path.insert(0, str(src/"tools"))
import windows11
import stalls11
import restarts11
import pad11

def hexdigest(data):
    return sha256(data).hexdigest()

def verify_snapshot(folder):
    lines = (folder/"SHA256SUMS").read_text("ascii").splitlines()
    files = set()
    for line in lines:
        digest, name = line.split("  ", 1)
        if not re.fullmatch("[a-z0-9_]+[.](csv|json)",name) or name in files:
            raise ValueError("Bad study entry "+name)
        files.add(name)
        if hexdigest((folder/name).read_bytes()) != digest:
            raise ValueError("Stale study record "+name)
    assert files == {p.name for p in folder.iterdir() if p.name!="SHA256SUMS"}

for folder in (data,portable):
    verify_snapshot(folder)

def table(folder, name):
    with (folder/(name+".csv")).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))

def strings(d):
    return {k: str(v) for k,v in d.items()}

def keyvalues(row, skip):
    return " ".join(k+"="+v for k,v in list(row.items())[skip:])

fams = {"vxworks653": "vx", "integrity178": "gh"}
programs = [t+"_"+f for t in ("host","launch","window") for f in fams]
programs += ["triplex_tilt","triplex_common","triplex_pad","triplex_outages"]
entries = []
ids = set()
def add(name, section, prog, argv, expected, rc=0, quick=False):
    assert re.fullmatch("[a-zA-Z0-9._/-]{1,112}", name) and name not in ids, name
    ids.add(name)
    assert re.fullmatch("[a-zA-Z0-9._ -]{0,350}", argv), argv
    assert expected.isascii() and expected.isprintable() and len(expected) < 2048
    assert rc in (0,3)
    entries.append((name, section, programs.index(prog), argv, rc, expected, int(quick)))

for row in table(data, "partitions"):
    family, key = row["family"], row["case"]
    add(fams[family]+"/"+key, "rtos", "host_"+family, key,
        "PASS "+key+" "+keyvalues(row,2),
        quick=key in ("tilt_checked","tilt_checked_pre","tilt_checked_post","tilt_no_exit"))

for row in table(portable, "launch"):
    family, key = row["family"], row["case"]
    add(fams[family]+"/boot/"+key, "start", "launch_"+family, key,
        ",".join(list(row.values())[2:]), quick=key in ("mission","power_cut"))

for i, (row,(model, params, expected)) in enumerate(zip(
        table(data,"windows"),windows11.rows(),strict=True)):
    assert strings(model) == row
    family = row["family"]
    add(fams[family]+"/window/"+str(i%591+1), "window", "window_"+family,
        " ".join(map(str,params)), ",".join(map(str,expected)))

for i, (row,(model, params)) in enumerate(zip(
        table(portable,"delays"),stalls11.rows(),strict=True)):
    assert row == model
    family = row["family"]
    name = fams[family]+"/delay/"+str(i+1)
    quick = params in ((1,3,48241300),(1,4,48241300),(3,4,48241300))
    if quick:
        name = fams[family]+"/delay/"+("blind" if params[0]==3 else row["point_name"])
    add(name, "delay", "window_"+family, "--delay "+" ".join(map(str,params)),
        ",".join(row[k] for k in windows11.COLUMNS), quick=quick)

# Reconstruct the two retained byte arrays using the independent project oracle.
# Use an in-memory transport in place of subprocess, with no executable startup.
restart_table = table(data,"restarts")
assert restart_table == [strings(v) for v in restarts11.suite()]
class Recorder:
    def __init__(self):
        self.index = 0
    def check_output(self, command, text, timeout):
        assert text and timeout > 0
        row = restart_table[self.index]
        self.index += 1
        _, mode, old, stored, banksize, injected, message = command
        family = row["family"]
        assert mode == "--restart" and old == row["before"] and banksize == row["written"]
        bank = bytearray.fromhex(stored)
        if row["reserve"] not in ("1","2"):
            next_id = int(old)+1
            offset = 24*(next_id % 2)
            size = int(banksize)
            bank[offset:offset+size] = restarts11.entry(restarts11.FAMILIES[family],next_id)[:size]
            if injected == "4":
                bank[offset+5] ^= 1
        if message == "fresh":
            epoch = int(row["epoch"])
            message = (restarts11.wire(epoch) if epoch else restarts11.EMPTY).hex()
        out = " ".join([*(row[k] for k in restarts11.COLUMNS), bank.hex(), message])
        add(fams[family]+"/restart/"+row["case"], "restart", "window_"+family, " ".join(command[1:]), out)
        return out+"\n"

rec = Recorder()
with patch.object(restarts11,"subprocess",rec):
    assert [strings(v) for v in restarts11.suite(Path("oracle"))] == restart_table
assert rec.index == 528

for row in table(data,"tilt"):
    key = row["id"]
    add(key, "tilt" if row["group"]=="regression" else "explore", "triplex_tilt",
        row["arguments"]+" --summary", "TILT "+keyvalues(row,3), 3 if row["outcome"]=="STOP" else 0,
        key in ("nominal","pitot-high","jam0","loss-hover","retain0","loss0","return0"))

for row in table(data,"height"):
    name = row["id"]
    add(name, "height", "triplex_common", name.replace("_"," "), "CCF "+keyvalues(row,1),
        3 if row["status"]!="0" else 0, name in ("legacy_step","guarded_step","guarded_datum"))

for row,params in zip(table(data,"pad"),pad11.suite(True),strict=True):
    name = row["id"]
    assert "_".join(params)==name
    add("pad/"+name,"pad","triplex_pad"," ".join(params),"PAD "+keyvalues(row,1),
        3 if row["status"]!="0" else 0, name in ("monitor_datum","locked_datum","locked_coupled"))

raw=(data/"outages.csv").read_bytes().replace(b"\r\n",b"\n")
assert raw.count(b"\n")==833 and raw.endswith(b"\n") and len(raw)<60000
add("outages","outages","triplex_outages","","SHA256 "+hexdigest(raw), quick=True)

assert Counter(e[1] for e in entries) == {
    "rtos":185,"start":110,"window":1182,"delay":7720,"restart":528,
    "tilt":88,"explore":1851,"height":125,"pad":258,"outages":1}
assert sum(e[-1] for e in entries)==32
entries.sort(key=lambda e: (not e[-1],))
catalog = receipts.catalog(entries,programs)
assert len(receipts.reference(catalog,"all"))==len(entries)
assert len(receipts.reference(catalog,"demo"))==32
assert len(receipts.reference(catalog,"platform"))==9725
if args.check:
    print("PASS index from published records",len(entries),"invocations, 32 demo calls. No EXEs run.")
    raise SystemExit(0)

build=args.build.resolve(strict=True)
root=args.out.resolve()
if root.is_relative_to(src) or root.is_relative_to(build) or root.exists():
    ap.error("Use a new directory outside the source and build trees")
cache = (build/"CMakeCache.txt").read_text(encoding="utf-8-sig").splitlines()
for line in ("CMAKE_PROJECT_NAME:STATIC=OpenTriplexFCS","BUILD_TESTING:BOOL=ON",
             "CMAKE_BUILD_TYPE:STRING=Release","OPENTRIPLEX_REPLAY_MATH:BOOL=OFF",
             "OPENTRIPLEX_NAV:STRING=15", "OPENTRIPLEX_RATE_PID:BOOL=OFF"):
    if line not in cache:
        ap.error("Expected "+line)
# Inspect the ten named files before creating any destination. An image
# signature and machine ID establish format only, never provenance.
payload={}
for name in programs:
    image=build/(name+".exe")
    if not image.is_file() or image.is_symlink() or not 1024<=image.stat().st_size<=32000000:
        ap.error("Missing or unexpected executable "+image.name)
    raw=image.read_bytes()
    offset=struct.unpack_from("<I",raw,60)[0]
    if (raw[:2]!=b"MZ" or offset<64 or offset+26>len(raw) or raw[offset:offset+6]!=b"PE\0\0\x64\x86"
            or raw[offset+24:offset+26]!=b"\x0b\x02"):
        ap.error("Expected Windows x64 PE32+ executable "+image.name)
    payload[image.name]=raw
if len({hexdigest(buf) for buf in payload.values()}) != len(programs):
    ap.error("Duplicate image content")
root.mkdir(parents=True)
(root/"bin").mkdir()
for name,buf in payload.items():
    (root/"bin"/name).write_bytes(buf)
here=root/"lab-source"
here.mkdir()
for name in ("lab.cpp","windows.cpp","lab.h"):
    shutil.copyfile(source_dir/name, here/name)
for name in ("LICENSE","NOTICE.md"):
    shutil.copyfile(src/name,root/name)
for name in ("README.md","README.zh-CN.md"):
    shutil.copyfile(source_dir/name,root/name)
shutil.copyfile(src/"docs/v011/Review.html",root/"Review.html")
with (here/"lab_index.h").open("x",encoding="ascii",newline="\n") as dest:
    print("/* Generated by index.py from OpenTriplexFCS v0.11. GPL-3.0-or-later */",file=dest)
    print("static const Image images[]={",file=dest)
    for name in programs:
        exe = name+".exe"
        digest = hexdigest((root/"bin"/exe).read_bytes())
        print('{L"'+exe+'","'+digest+'"},',file=dest)
    print("};\nstatic const Trial cases[]={",file=dest)
    for item in entries:
        print("{"+",".join(json.dumps(x) for x in item)+"},",file=dest)
    print("};",file=dest)
(root/"cases.csv").write_bytes(catalog)
print("Indexed",len(entries),"process invocations and",sum(t[-1] for t in entries),"demo invocations.")
