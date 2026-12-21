# SPDX-License-Identifier: GPL-3.0-or-later
"""Render the cruise executable's decimated CSV as an offline HTML report."""
import argparse
import csv
import json
import math
from pathlib import Path
import re


def read(path):
    cases = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for item in csv.DictReader(stream):
            label = item["case"]
            motor = int(item["motor"])
            if not re.fullmatch("[a-z-]+", label) or not -1 <= motor < 6:
                raise ValueError("invalid case")
            key = f"{label} / M{motor}" if motor >= 0 else label
            rows = cases.setdefault(key, [])
            values = [float(item[name]) for name in (
                "time_s", "height_m", "tas_mps", "measured_n", "command_n",
                "pitch_rate_rad_s", "yaw_rate_rad_s", "injected_mask", "isolated_mask",
                "north_m", "east_m")]
            if not all(map(math.isfinite, values)) or rows and rows[-1][0] >= values[0]:
                raise ValueError("nonfinite or unordered trace")
            rows.append(values)
    if not cases or any(len(rows) < 2 for rows in cases.values()):
        raise ValueError("empty or truncated trace")
    return cases


PAGE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OpenTriplexFCS · v0.16</title>
<style>
body{margin:0 auto;padding:3vw;max-width:1100px;background:#f2f6f7;color:#132a39;
font:16px/1.6 system-ui,sans-serif}h1{font-size:clamp(24px,4vw,36px);margin:4px 0}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(400px,100%),1fr));gap:16px}
article,header{background:white;border:1px solid #d5e1e6;border-radius:14px;padding:16px}
header{margin:18px 0}small{color:#426371}select{padding:8px;border:1px solid #73919e;border-radius:6px;
font:inherit}input[type=range]{width:100%;accent-color:#087983}b{color:#036c76}em{color:#9f4c16;font-style:normal}
svg{width:100%;display:block}text{font:13px system-ui;fill:#456372}
</style><body>
<small>OPENTRIPLEXFCS &nbsp; / &nbsp; v0.16 &nbsp; / &nbsp; SOFTWARE IN THE LOOP</small>
<h1>故障后的飞行响应 · Cruise recovery</h1>
<label>场景 / Case <select id="cases"></select></label>
<label><input type="checkbox" id="zoom"> 放大停机段 / Zoom</label>
<header><div id="summary"></div><input id="time" type="range" min="0" value="0" aria-label="时间 / Time">
<div id="readout"></div></header>
<section id="plots"></section>
<p><small>读回与本帧指令 / Measured and commanded at the same tick. 红线表示故障注入，绿线表示确认。
采样间隔通常为 50 ms，2.0–2.5 s 为 5 ms。无故障场景显示 0 号电机。
停止或交接帧不发指令，曲线结束在此前的最后一个记录点。仅供仿真研究，不能据此判定飞行安全。</small></p>
<script>
const data=__DATA__, get=id=>document.getElementById(id);
const cases=get('cases'), time=get('time'), zoom=get('zoom');
for(const name of Object.keys(data)) cases.add(new Option(name,name));
cases.value=data['loss / M0']?'loss / M0':cases.options[0].value;
let rows, start, detect;
const series=[['高度 / Height · m',1],['真空速 / TAS · m/s',2],
['推力 / Thrust · N',3,4],['机体角速度 / Rates · rad/s',5,6]];
function select(){
 const all=data[cases.value];start=all.find(a=>a[7])?.[0];detect=all.find(a=>a[8])?.[0];
 rows=zoom.checked?all.filter(a=>a[0]>=1.90&&a[0]<=2.50):all;
 if(rows.length<2)rows=all;
 time.max=rows.length-1;time.value=Math.max(0,rows.findIndex(a=>a[8]));
 const status=detect!=null?'识别延迟 / Detection '+Math.round(1000*(detect-start))+' ms':
 start!=null?'记录结束前未确认 / No confirmation in trace':'无注入 / No injection';
 get('summary').textContent=status+'   ·   '+rows.length+' 个采样点 / Samples';draw();
}
function draw(){
 const r=rows[Number(time.value)], t0=rows[0][0],end=rows.at(-1)[0];
 get('readout').textContent=r[0].toFixed(3)+' s   ·   North '+r[9].toFixed(1)+' m   ·   East '+r[10].toFixed(1)+' m';
 const x=t=>65+410*(t-t0)/(end-t0);
 get('plots').innerHTML=series.map(([title,i,j])=>{
 const values=rows.flatMap(a=>j?[a[i],a[j]]:[a[i]]);
 let lo=Math.min(...values),hi=Math.max(...values),pad=Math.max(.0001,(hi-lo)*.1);
 lo-=pad;hi+=pad;const y=v=>16+153*(hi-v)/(hi-lo);
 let graph='';
 for(let k=0;k<4;k++){
 const v=lo+(hi-lo)*k/3;
 graph+='<path stroke="#d6e1e6" d="M65 '+y(v)+' H475"/><text x="58" text-anchor="end" y="'+(y(v)+4)+'">'+v.toFixed(i===5?4:2)+'</text>';
 }
 for(const [t,color] of [[start,'#d34046'],[detect,'#1a9d57'],[r[0],'#354957']]){
 if(t>=t0&&t<=end) graph+='<path stroke="'+color+'" d="M'+x(t)+' 12 V174" stroke-dasharray="3,3"/>';
 }
 for(const [index,color] of [[i,'#087983'],[j,'#ba6024']]){
 if(index)graph+='<polyline stroke="'+color+'" fill="none" stroke-width="2" points="'+rows.map(a=>x(a[0]).toFixed(2)+','+y(a[index]).toFixed(2)).join(' ')+'"/>';
 }
 const labels=i===3?['读回','指令']:i===5?['俯仰','偏航']:['',''];
 return '<article>'+title+'<br><b>'+labels[0]+' '+r[i].toFixed(4)+'</b> '+(j?'<em>'+labels[1]+' '+r[j].toFixed(4)+'</em>':'')+
 '<svg viewBox="0 0 495 204">'+graph+'<text x="65" y="194">'+t0+' s</text><text x="475" y="194" text-anchor="end">'+end+' s</text></svg></article>';
 }).join('');
}
cases.onchange=zoom.onchange=select;time.oninput=draw;select();
</script></body></html>"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    payload = json.dumps(read(args.trace), separators=(",", ":"), allow_nan=False)
    with args.html.open("x", encoding="utf-8") as out:
        out.write(PAGE.replace("__DATA__", payload))
