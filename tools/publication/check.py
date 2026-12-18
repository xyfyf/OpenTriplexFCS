# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline publication preflight. Inspect Git objects without displaying candidate data."""

import csv
from hashlib import sha256
import json
import os
import re
import subprocess
import sys


# These frozen synthetic records are exempt only from the filename rule.
ARCHIVES = {
    "bench/evidence/tests.log": "f556feea6ef663f997ee5f5cd8c957e9b46c1fccdd90e8465a23bd70e7b068cd",
    "engineering/evidence/build.log": "1d606c2a3da469f43b785a55d4bd16f0648ad70093195d75233df26ef9fa939b",
    "runtime/scenarios.log": "b280088e1faced8982a7cfc255cc96a99da19e580100f77a464aa2f8ff5cf354",
}
REGISTERS = {
    "runtime/trace.csv": b"id,hazard,parent,module,",
    "docs/v011/trace.csv": b"id,parent_ids,hil_ids,source,",
}
PRIVATE_DIR = re.compile(
    r"(?:^|/)(?:private|confidential|customers?|suppliers?|raw|measured|measurements|"
    r"commercial[-_]sdk|proprietary|vendor[-_]sdk|certificates|calibration|sim-results|"
    r"客户资料|供应商资料|私有资料|实飞日志|原始数据)(?:[-_ ][^/]*)?/", re.I)
CREDENTIAL_FILE = re.compile(
    r"(?:\.env(?:\..*)?|\.netrc|\.npmrc|(?:secrets?|credentials?)\..+|"
    r"id_(?:rsa|dsa|ecdsa|ed25519)(?:\..+)?|.*\.(?:key|pem|p12|pfx|jks|kdbx|token))", re.I)
PRIVATE_FILE = re.compile(
    r"(?:object-receipt\.json|p11-private\.json|review-hashes\.json|"
    r".*\.(?:pcap(?:ng)?|bag|mcap|ulg|tlog|mat|h5|parquet|xlsx?|docx?|pptx?|pdf|zip|7z|tar(?:\.gz)?))",
    re.I)
EMAIL = re.compile(r"[a-z0-9.!#$%&'*+/=?^_~-]{1,64}@[a-z0-9-]+(?:\.[a-z0-9-]+)*\.[a-z]{2,}\b",
                   re.I | re.ASCII)
PROFILE = re.compile(
    r"(?<![\w./-])(?:file://)?(?:[a-z]:|/mnt/[a-z])?/+(?:users|documents and settings|home|root)/+"
    r"""[^\s/"'<>]+""", re.I)
URL_AUTH = re.compile(
    r"""(?:https?|ftps?)://[^/\s?#@"'<>]+@|[a-z][\w+.-]{0,31}://[^/\s?#@:]*:[^/\s?#@]+@|"""
    r"[?&](?:access_token|api[_-]?key|x-amz-signature|auth_token|private_token|token|password)="
    r"[a-z0-9._~%+-]{8,}", re.I)
KEY = re.compile(
    r"-----BEGIN (?:[A-Z0-9-]+ )*PRIVATE KEY-----|"
    r"\b(?:gh[pousr]_[\w]{30,}|github_pat_[\w]{50,}|glpat-[\w-]{16,}|"
    r"(?:AKIA|ASIA)[A-Z0-9]{16}\b|xox[baprs]-[\w-]{20,}|sk-[\w-]{20,}|"
    r"sk_(?:live|test)_[\w]{20,}|AIza[\w-]{35}|npm_[\w]{30,}|hf_[\w]{30,})")
LITERAL = re.compile(
    r"""\b(?:api[_-]?key|access[_-]?token|client[_-]?secret|secret[_-]?key|aws_secret_access_key|"""
    r"""github_token|password|passwd)"""
    r"""["']?\s*[:=]\s*["']?[\w/+!@%:=.-]{12,}|\bbearer\s+[\w.+/-]{20,}""", re.I)


def patterns(value):
    if "/" in value or "\\" in value:
        if PROFILE.search(value.replace("\\", "/")):
            yield "user-path"
    if "@" in value and EMAIL.search(value):
        yield "email"
    if ("@" in value or "?" in value or "&" in value) and URL_AUTH.search(value):
        yield "credential-url"
    if KEY.search(value) or LITERAL.search(value):
        yield "possible-key"


def path_rules(path, raw):
    name = path.rsplit("/", 1)[-1].lower()
    if PRIVATE_DIR.search(path) or PRIVATE_FILE.fullmatch(name):
        yield "restricted-material"
    if CREDENTIAL_FILE.fullmatch(name):
        yield "credential-file"
    if name.endswith(".log") and ARCHIVES.get(path) != sha256(raw).hexdigest():
        yield "raw-log"
    if name in {"receipt.json", "stderr.txt", "trace.jsonl", "certificates.json",
                "observability.csv", "descent.csv", "recovery.csv"} or (
            name == "trace.csv" and (path not in REGISTERS or not raw.startswith(REGISTERS[path]))):
        yield "run-output"


def decode(raw):
    if raw.startswith((b"\xff\xfe\x00\x00", b"\x00\x00\xfe\xff")):
        return raw.decode("utf-32", errors="replace")
    if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
        return raw.decode("utf-16", errors="replace")
    if b"\x00" in raw[:8192]:
        return None
    return raw.decode("utf-8-sig", errors="replace")


# Recognize generated formats independently of filenames. Do not import or
# execute a project generator while examining an untrusted checkout.
ENDPOINTS = {f"{key}{n}" for key in ("seen", "eligible", "votes", "winner", "blocked", "holds", "new_boot")
             for n in range(10)}
SUMMARY = ENDPOINTS | {"frame", "sent", "applied", "held", "different_view", "different_source",
                       "off_vector", "height_error_m", "raw_error_m", "revalidated"}
COMPARISON = {"onset_frame", "onset_s", "delta_down_mps", "delta_crossing_s"} | {
    f"{policy}_{metric}" for policy in ("baseline", "feedforward")
    for metric in ("attempts", "crossing_s", "down_mps", "limits_frames",
                   "allocation_limited_frames", "thrust_bound_frames")}
LAB_MARK = '<meta name="opentriplex-output" content="local-lab">'
COMPARISON_MARK = '<meta name="opentriplex-output" content="local-comparison">'
TIMING_MARK = '<meta name="opentriplex-output" content="local-timing">'
DESCENT_MARK = '<meta name="opentriplex-output" content="local-descent">'
RECOVERY_MARK = '<meta name="opentriplex-output" content="local-recovery">'
RECOVERY = {"id", "family", "terminal", "fault", "cap_n", "rate_backup", "off_vector_frames",
            "first_rate_use", "rate_used_lane_frames", "post_clear_zero_frames", "derated_steps"}
DESCENT = {"id", "family", "terminal", "descent", "onset_frame", "thrust_tau_ms", "off_vector_frames",
           "lane0_confirm_frame", "peak_request_step_n", "clipped_station_frames"}
YAW = {"lost", "cg", "trim_max_N", "fixed_yaw_Nm", "limited_yaw_Nm", "nearest_weight_yaw_Nm"}
YAW_SWEEP = {"rating_N", "total", "trim", "within_174", "yaw_limit_Nm", "within_limit", "free"}
TIMING = {"onset_frame", "profile", "latch_us", "legacy_crossing_s", "latched_crossing_s",
          "delta_crossing_s", "legacy_held_frames", "latched_held_frames", "delta_held_frames"}
OBSERVABILITY = {"case", "peak_down_error_m", "max_abs_height_error_m", "pair_frames",
                 "first_unavailable", "alarm_45_frames", "alarm_12_frames", "alarm_2_frames",
                 "first_alarm_45", "first_alarm_12", "first_alarm_2", "trace_sha256"}
VIEWER_DATA = re.compile(r"const \[caseIndex, result, rows\] = JSON\.parse\('\[-?\d+,[012],\[\[")


def generated(body):
    # One bounded prefix covers the first JSONL frame or the complete local
    # receipt. The viewer embeds a potentially large series deeper in its HTML.
    prefix = body[:131072].lstrip()
    if prefix.startswith("{"):
        # Reserve certificates put the schema after the exact allocations.
        # Search for the fixed markers without decoding an unbounded object.
        if ('"opentriplex-static-reserve-1"' in body and '"cases"' in prefix
                and '"thrust_N"' in prefix and '"inputs"' in body):
            return "static-reserve"
        if ('"opentriplex-static-yaw-1"' in body and '"cases"' in body
                and '"inputs"' in body and '"cg0-loss0"' in body):
            return "static-yaw"
        if (any(f'"opentriplex-{unit}-instructions-1"' in body for unit in ("receiver", "loss", "rate"))
                and '"synthetic-instruction"' in body
                and all(key in body for key in ('"source_sha256"', '"elf_sha256"', '"records"'))):
            return "simulation-receipt"
        try:
            first, _ = json.JSONDecoder().raw_decode(prefix)
        except (ValueError, RecursionError):
            return None
        if not isinstance(first, dict):
            return None
        if {"frame", "status", "height_source", "primary_down", "nav_down", "wire", "end",
                "command", "plant", "pending"} <= first.keys():
            return "distributed-trace"
        schema = first.get("schema")
        if schema == "opentriplex-feedback-shadow-1" and "cases" in first:
            return "feedback-study"
        if (schema == "opentriplex-distributed-receipt-1" and first.get("layer") == "host-process-sil"
                and {"scenario_sha256", "summary_sha256", "observed", "motion_reference", "passed"}
                <= first.keys()):
            return "simulation-receipt"
        if ({"engine_sha256", "scenario_sha256", "passed"} <= first.keys() and
                ((schema == "opentriplex-distributed-receipt-1" and first.get("layer") == "host-process-sil")
                 or (first.get("trace_schema") == "opentriplex-receiver-trace-1"
                     and first.get("layer") == "host-sil"))):
            return "simulation-receipt"
        if (schema in ("opentriplex-virtual-mmio-1", "opentriplex-synthetic-irq-1",
                       "opentriplex-synthetic-irq-readback-1") and
                first.get("layer") == "synthetic-instruction" and
                {"source_sha256", "elf_sha256", "records"} <= first.keys()):
            return "simulation-receipt"
    elif prefix.lower().startswith(("<!doctype html", "<html")):
        if LAB_MARK in prefix:
            return "local-lab"
        if COMPARISON_MARK in prefix and 'const cases = [[[' in body:
            return "local-comparison"
        if TIMING_MARK in prefix and "const runs = [[[" in body:
            return "local-timing"
        if DESCENT_MARK in prefix and "const [lead, pairs, cases, samples] = [" in body:
            return "local-descent"
        if RECOVERY_MARK in prefix and "@JS@" not in body:
            return "local-recovery"
        if ('data-t="viewer"' in prefix and "<title>OpenTriplexFCS</title>" in prefix
                and VIEWER_DATA.search(body)):
            return "local-viewer"
    else:
        header = prefix[:4096].partition("\n")[0].rstrip("\r")
        if (header == "rating_N,total,trim,axis,box"
                or header.startswith("cg,x_m,y_m,lost,max_trim_N,max_axis_N,max_box_N,trim_rating_N,")):
            return "static-reserve"
        if any(key in header for key in ("off_vector", "delta_crossing_s", "alarm_45_frames",
                                         "within_174", "nearest_weight_yaw_Nm")):
            try:
                fields = set(next(csv.reader([header], strict=True)))
            except csv.Error:
                return None
            if SUMMARY <= fields:
                return "distributed-summary"
            if COMPARISON <= fields:
                return "sensitivity-comparison"
            if TIMING <= fields:
                return "timing-comparison"
            if OBSERVABILITY <= fields:
                return "observability-comparison"
            if DESCENT <= fields:
                return "descent-comparison"
            if RECOVERY <= fields:
                return "recovery-comparison"
            if YAW <= fields or YAW_SWEEP <= fields:
                return "static-yaw"
    return None


def inspect(path, data):
    """Return locations and fixed rule names only. Line zero denotes the filename."""
    for rule in (*patterns(path), *path_rules(path, data)):
        yield 0, rule
    body = decode(data)
    if body is None:
        return
    if body.startswith("version https://git-lfs.github.com/spec/v1"):
        yield 1, "unreviewed-lfs"
    rule = generated(body)
    if rule:
        yield 1, rule
    for number, line in enumerate(body.splitlines(), 1):
        if number == 1 and line.startswith("frame,committed,commit_count,stage,flight,phase,proposals,"):
            yield number, "receiver-trace"
        for rule in patterns(line):
            yield number, rule


# Prevent lazy fetching in partial clones. Never relay Git diagnostics or input names.
GIT = ["git", "--no-optional-locks", "-c", "core.fsmonitor=false"]
ENV = {k: v for k, v in os.environ.items() if not k.upper().startswith("GIT_TRACE")}
ENV.update(GIT_ALLOW_PROTOCOL="", GIT_NO_LAZY_FETCH="1",
           GIT_NO_REPLACE_OBJECTS="1", GIT_TERMINAL_PROMPT="0")


def git(*args):
    return subprocess.run([*GIT, *args], env=ENV, stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL, check=True).stdout


def entries(tree):
    if tree is not None:
        oid = git("rev-parse", "--verify", "--end-of-options", tree + "^{tree}").strip()
        records = git("ls-tree", "-rz", "--full-tree", oid.decode("ascii")).split(b"\0")
        for record in records[:-1]:
            meta, path = record.split(b"\t", 1)
            mode, _, obj = meta.split()
            yield mode, obj, path
    else:
        records = git("diff", "--cached", "--raw", "-z", "--no-abbrev", "--no-renames",
                      "--no-ext-diff", "--no-textconv", "--no-relative", "--ignore-submodules=none",
                      "--diff-filter=d", "--", ":/").split(b"\0")
        for i in range(0, len(records) - 1, 2):
            _, mode, _, obj, status = records[i].split()
            if status not in (b"A", b"M", b"T"):
                raise ValueError("unresolved index")
            yield mode, obj, records[i + 1]


def objects(tree):
    # Read exact blobs. Checking a working tree instead could miss partially staged data.
    with subprocess.Popen([*GIT, "cat-file", "--batch"], env=ENV, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as proc:
        for mode, obj, name in entries(tree):
            path = name.decode("utf-8", errors="replace")
            if mode == b"160000":
                yield path, None
                continue
            proc.stdin.write(obj + b"\n")
            proc.stdin.flush()
            found, kind, size = proc.stdout.readline().split()
            if found != obj or kind != b"blob":
                raise ValueError("missing blob")
            raw = proc.stdout.read(int(size))
            if len(raw) != int(size) or proc.stdout.read(1) != b"\n":
                raise ValueError("unexpected blob size")
            yield path, raw
        proc.stdin.close()
        if proc.wait():
            raise ValueError("incomplete read")


def scan(tree):
    count = issues = binary = 0
    for count, (path, raw) in enumerate(objects(tree), 1):
        if raw is None:
            findings = [(0, "unreviewed-gitlink")]
        else:
            binary += int(b"\x00" in raw[:8192] and decode(raw) is None)
            findings = inspect(path, raw)
        for line, rule in findings:
            print(f"item {count} line {line} {rule}")
            issues += 1
    print(f"Inspected {count} entries. Binary bodies skipped {binary}. Findings {issues}.")
    return int(issues != 0)


def main(args):
    if args == ["--staged"]:
        tree = None
    elif len(args) == 2 and args[0] == "--tree" and args[1]:
        tree = args[1]
    else:
        print("Usage: check.py --staged | --tree REV")
        return 0 if args in (["-h"], ["--help"]) else 2
    try:
        return scan(tree)
    except (OSError, ValueError, subprocess.SubprocessError, IndexError, MemoryError):
        print("Preflight incomplete. Check local Git objects, index and revision.", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
