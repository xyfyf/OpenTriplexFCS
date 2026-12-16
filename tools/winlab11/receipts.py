"""Verify complete or sharded Windows lab results offline. Uses no executables."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
import csv
from hashlib import sha256
import io
from pathlib import Path

# CRLF, ASCII, csv.excel. Change only with review of the underlying study and generator.
CATALOG_SHA256="6e602cb107be78ee9188ba97aaa37f88dc25d85896cd852981f0d9a94fd05b39"
COLUMNS="id group expected_exit observed_exit match summary".split()
CAT_COLUMNS="id group demo program arguments expected_exit expected_summary".split()
SUBSETS={
    "all":set("rtos start window delay restart tilt explore height pad outages".split()),
    "platform":set("rtos start window delay restart".split()),
    "tilt-full":{"tilt","explore"},
    "common":{"height","pad","outages"},
}
SUITES=sorted(set(SUBSETS)|SUBSETS["all"]|{"demo"})


def catalog(entries,programs):
    text=io.StringIO(newline="")
    out=csv.writer(text)
    out.writerow(CAT_COLUMNS)
    for key,group,tool,argv,rc,expected,demo in entries:
        out.writerow([key,group,demo,programs[tool]+".exe",argv,rc,expected])
    return text.getvalue().encode("ascii")


def reference(body,suite):
    if sha256(body).hexdigest()!=CATALOG_SHA256:
        raise ValueError("Unrecognized v0.11 catalog bytes")
    if suite not in SUITES:
        raise ValueError("Unknown suite")
    selected={}
    for row in csv.DictReader(io.StringIO(body.decode("ascii"),newline=""),strict=True):
        if suite=="demo":
            include=row["demo"]=="1"
        else:
            include=row["group"] in SUBSETS.get(suite,{suite})
        if include:
            key=row["id"]
            if key in selected:
                raise ValueError("Duplicate ID "+key)
            selected[key]=(row["group"],row["expected_exit"],row["expected_summary"])
    if not selected:
        raise ValueError("No selected records")
    return selected


def verify(expected,parts):
    seen=set()
    by_group=Counter()
    for text in parts:
        reader=csv.reader(io.StringIO(text,newline=""),strict=True)
        if next(reader,None)!=COLUMNS:
            raise ValueError("Wrong receipt header")
        count=0
        for row in reader:
            if len(row)!=len(COLUMNS):
                raise ValueError("Wrong number of fields")
            key,group,rc,actual,match,summary=row
            if key in seen or key not in expected:
                raise ValueError("Unexpected or repeated ID "+key)
            if match!="1" or rc!=actual or (group,rc,summary)!=expected[key]:
                raise ValueError("Unexpected result "+key)
            seen.add(key)
            count+=1
            by_group[(group,rc)]+=1
        if not count:
            raise ValueError("Empty receipt")
    if not seen or len(seen)!=len(expected):
        raise ValueError(f"Incomplete receipts. Expected {len(expected)}, found {len(seen)}")
    return by_group


def text(path):
    data=path.read_bytes()
    return data.decode("utf-16" if data.startswith((b"\xff\xfe",b"\xfe\xff")) else "utf-8-sig")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("catalog",type=Path,help="The original cases.csv")
    ap.add_argument("parts",type=Path,nargs="+",help="--csv capture(s) for one entire suite")
    ap.add_argument("--suite",choices=SUITES,default="all")
    args=ap.parse_args()
    try:
        ref=reference(args.catalog.read_bytes(),args.suite)
        counts=verify(ref,(text(p) for p in args.parts))
    except (OSError,ValueError,csv.Error) as exc:
        ap.error(str(exc))
    stopped=sum(v for (_,rc),v in counts.items() if rc=="3")
    print("MATCH",len(ref),"invocations, including",stopped,"expected exit-3 results.")
    print("Record comparison only. No authenticity, airworthiness or timing claim.")
