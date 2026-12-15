"""Render a static comparison from CLI output using the Python standard library."""
import argparse
import csv
from pathlib import Path


def series(binary_output):
    with binary_output.open(encoding="utf-8-sig", newline="") as stream:
        records = list(csv.DictReader(stream))
    if len(records) != 3000 or records[-1]["time_s"] != "15.000":
        raise ValueError("Expected the full 15 s scenario")
    return [(float(r["time_s"]), -float(r["down_m"])) for r in records]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv_dir", type=Path)
    ap.add_argument("destination", type=Path)
    args = ap.parse_args()
    bad, good = [series(args.csv_dir / (case + ".csv")) for case in ("common", "bias")]
    def trace(rows, color):
        xy = ["82,319"] + [f"{82+t*58:.2f},{319-v*163:.2f}" for t,v in rows[4::5]]
        return f'<polyline points="{" ".join(xy)}" stroke="{color}" fill="none" stroke-linejoin="round" stroke-width="3.5"/>'
    grid = ""
    for i in (0, 0.5, 1):
        y=319-163*i
        grid+=f'<path d="M82 {y}H952" stroke="#d7e4e8"/><text x="64" y="{y+5}" text-anchor="end">{i}</text>'
    for t in (0,3,6,9,12,15):
        grid+=f'<text x="{82+t*58}" y="352" text-anchor="middle">{t} s</text>'
    svg=f'''<svg xmlns="http://www.w3.org/2000/svg" width="1040" height="395" viewBox="0 0 1040 395">
<title>Shared bias with both backups available or both lost</title>
<desc>At one second two position estimates and a height monitor shift down by one meter. With both backup inputs lost, simulated climb peaks at {max(y for _,y in bad):.3f} meters.</desc>
<rect width="1040" height="395" rx="16" fill="#f5f9fb"/>
<g font-family="Arial, sans-serif" font-size="16" fill="#344e63">
<text x="36" y="40" font-size="24" font-weight="bold" fill="#102e47">Shared height bias</text>
<text x="1000" y="40" font-size="14" letter-spacing="1.5" text-anchor="end">T6   /   SYNTHETIC SIL   /   15 s</text>
<text x="36" y="78">Height change (m)</text>
<path d="M373 71h28" stroke="#b44729" stroke-width="4"/><text x="412" y="77">Both backups lost</text>
<path d="M627 71h28" stroke="#00766d" stroke-width="4"/><text x="666" y="77">Both backup estimates available</text>
{grid}
<path d="M140 115V325" stroke="#728fa3" stroke-width="1.6" stroke-dasharray="4 5"/>
<text x="153" y="123" font-size="15">+1 m bias at 1 s</text>
{trace(bad,"#b44729")}
{trace(good,"#00766d")}
<text x="938" y="130" text-anchor="end" font-weight="bold" fill="#a33820">Peak climb {max(v for _,v in bad):.3f} m</text>
<text x="938" y="298" fill="#00665c" text-anchor="end" font-weight="bold">Backup hover</text>
<text x="82" y="381" fill="#4d697b" font-size="14">Positive is up. Every fifth sample shown. Source: triplex_sil common / bias</text>
</g></svg>'''
    args.destination.write_text(svg+"\n",encoding="utf8",newline="\n")


if __name__ == "__main__":
    main()
