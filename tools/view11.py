"""Build or check a self-contained bilingual review file and static README figures."""
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
DOC = HERE.parent/"docs/v011"
SRC = DOC/"data"


def rows(name, folder=SRC):
    with (folder/(name+".csv")).open(newline="", encoding="ascii") as f:
        return list(csv.DictReader(f))


def payload():
    data = json.loads((SRC/"series.json").read_text(encoding="ascii"))
    data["manifest"] = hashlib.sha256((SRC/"SHA256SUMS").read_bytes()).hexdigest()
    data["index"] = {}
    for name in ("tilt", "height", "pad", "partitions", "elapsed", "layout", "power", "cuts", "windows", "restarts", "paired"):
        items = rows(name)
        keys = list(items[0])
        data["index"][name] = [keys, [[r[k] for k in keys] for r in items]]
    extra = DOC/"portability"
    data["comparison"] = hashlib.sha256((extra/"SHA256SUMS").read_bytes()).hexdigest()
    for name in ("repeat", "selection"):
        items = rows(name, extra)
        keys = list(items[0])
        data["index"][name] = [keys, [[r[k] for k in keys] for r in items]]
    totals = {}
    for r in rows("delays", extra):
        index = (r["origin"], r["family"], r["mode"], r["point_name"])
        bin_id = (1 if r["committed"] == "1" else 2 if int(r["after_commit"])
                  else 3 if int(r["breach"]) else 0)
        totals.setdefault(index, [0]*4)[bin_id] += 1
    data["stalls"] = [[*key, *counts] for key, counts in totals.items()]
    data["comparison_runs"] = []
    for name in ("system", "replay"):
        table = rows(name, extra)
        data["comparison_runs"].append([len(table), sum(int(r["frames"]) for r in table),
                                        sum(int(r["d_selected"]) for r in table),
                                        sum(int(r["binary64_changes"]) for r in table)])
    return data


def page(data):
    template = (HERE/"review11.html").read_text(encoding="utf8")
    if template.count("@@DATA@@") != 1:
        raise ValueError("Missing insertion point")
    literal = json.dumps(data, ensure_ascii=True, separators=(",", ":"), allow_nan=False)
    return template.replace("@@DATA@@", literal.replace("<", "\\u003c"))


def overview(data, zh):
    def t(en, cn):
        return cn if zh else en
    runs = rows("tilt")
    counts = Counter(row["outcome"] for row in runs)
    no_exit = sum(r["code"] == "NO_EXIT" for r in runs)
    nominal = data["flight"]["nominal"]
    title = t("Hover, wing-borne cruise and return", "悬停、倾转巡航与回转")
    alt = t("Nominal simulated mission. Angle and speed use separate axes. "
            "The sweep includes stopped trials and unhandled failures.",
            "合成标称轨迹。倾角和速度分轴显示。参数扫描含停算和未解决的故障。")
    chunks = [f'''<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="452"
  viewBox="0 0 1120 452" role="img" aria-labelledby="title desc">
<title id="title">{title}</title><desc id="desc">{alt}</desc>
<style>
text{{font-family:Inter,"Segoe UI","Microsoft YaHei",Arial,sans-serif;fill:#e9f1fa}}
.m{{fill:#acc1d6;font-size:16px}}.s{{font-size:17px}}.n{{font-size:37px;font-weight:620}}
</style>
<rect width="1120" height="452" rx="17" fill="#0d2137"/>
<text x="40" y="46" class="m">OpenTriplexFCS   /   v0.11    ·    {t("OFFLINE SIL", "离线软件在环")}</text>
<text x="40" y="88" font-size="29" font-weight="600">{title}</text>
<path d="M768 36V418" stroke="#39516c"/>''']
    def label(x, y, value, cls="m", extra=""):
        chunks.append(f'<text x="{x}" y="{y}" class="{cls}" {extra}>{value}</text>')
    def x(t0):
        return 92.+630.*t0/138.
    for seconds in (0, 18, 40, 56, 65, 90, 113, 138):
        left = x(seconds)
        chunks.append(f'<path d="M{left:.1f} 143V225 M{left:.1f} 278V366" stroke="#263e56"/>')
        label(f"{left:.1f}", 391, seconds, extra='text-anchor="middle"')
    for name, unit, y, ceiling, color, text in (
            ("track_mps", "m/s", 223, 70, "#62e4d6", t("Along-track speed", "沿航迹速度")),
            ("tilt_deg", "°", 360, 90, "#ffc572", t("Tilt from vertical", "从垂直方向量起的倾角"))):
        label(40, 125 if name == "track_mps" else 260, text+"   ·   "+unit, "s")
        for val in (0, ceiling):
            v = y-76.*val/ceiling
            label(78, int(v)+6, val, extra='text-anchor="end"')
            chunks.append(f'<path d="M92 {int(v)}H722" stroke="#39516c"/>')
        points = [(x((r[0]+1)*.005), y-76.*float(r[data["fields"].index(name)])/ceiling) for r in nominal]
        line = " ".join(f"{a:.2f},{b:.2f}" for a, b in points)
        chunks.append(f'<polyline fill="none" stroke="{color}" stroke-width="3.6" points="{line}"/>')
    label(722, 423, t("Time (s)", "时间（秒）"), extra='text-anchor="end"')
    label(806, 58, t("Parameter sweep", "参数扫描"), "s")
    for i, (value, name) in enumerate((
            (len(runs), t("simulated cases", "组合场景")),
            (counts["STOP"], t("stops", "停算")),
            (no_exit, t("stops with no modeled exit", "停算中无模型退出路径")))):
        label(806, 113+i*98, f"{value:,}", "n", 'style="fill:#ffc572"' if i else "")
        label(806, 140+i*98, name)
    label(806, 390, t("Synthetic model only", "仅供合成模型研究"), "s")
    label(806, 416, t("No flight approval", "未经飞行批准"))
    chunks.append("</svg>")
    return "\n".join(chunks)+"\n"


def build(check):
    data = payload()
    for name, content in (("Review.html", page(data)), ("overview.svg", overview(data, False)),
                          ("overview.zh-CN.svg", overview(data, True))):
        path = DOC/name
        if check:
            if path.read_bytes() != content.encode("utf8"):
                raise ValueError(f"{name} out of date. Run python3 -B tools/view11.py")
        else:
            path.write_text(content, encoding="utf8", newline="\n")
        print("Verified" if check else "Wrote", name, path.stat().st_size, "bytes")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Compare only. Do not modify any files.")
    build(parser.parse_args().check)
