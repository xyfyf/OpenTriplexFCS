# SPDX-License-Identifier: GPL-3.0-or-later
"""Render the eight paired 24-state SIL control traces as an offline HTML file."""

import base64
import hashlib
import json
import math


CASES = ("roll_pos", "roll_neg", "pitch_pos", "pitch_neg",
         "yaw_pos", "yaw_neg", "yaw_limit_pos", "yaw_limit_neg")
COMMON = ("time_s", "disturbance_nm", "angle_deg", "rate_rad_s", "position_m",
          "demand_nm", "allocated_nm", "plant_nm", "lane", "votes")
TERMS = ("p_rad_s2", "i_rad_s2", "d_rad_s2", "ff_rad_s2", "shortfall_rad_s2", "i_blocked")
FRAMES = 4400


def _project(rows, pid):
    """Whitelist only numeric fields. P has no PID columns in the payload."""
    if len(rows) != FRAMES:
        raise ValueError("expected 4400 frames per trace")
    fields = COMMON + TERMS if pid else COMMON
    projected = []
    for k, row in enumerate(rows):
        try:
            point = [float(row[field]) for field in fields]
            valid = (int(row["frame"]) == k and abs(point[0] - (k + 1) * .005) < 1e-8
                     and all(math.isfinite(x) for x in point)
                     and row["lane"] in ("0", "1", "2")
                     and row["votes"] in ("1", "2", "3", "4", "5", "6", "7")
                     and (row["i_blocked"] in ("0", "1") if pid
                          else all(row[key] == "" for key in TERMS)))
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"invalid trace field at frame {k}") from exc
        if not valid:
            raise ValueError(f"invalid trace at frame {k}")
        projected.append(point)
    return projected


def _digest(content):
    return base64.b64encode(hashlib.sha256(content.encode("utf-8")).digest()).decode("ascii")


def render(traces) -> str:
    """Return one self-contained document for compare.control()'s audited traces."""
    if set(traces) != set(CASES):
        raise ValueError("expected exactly the eight benchmark scenarios")
    pairs = []
    for name in CASES:
        if set(traces[name]) != {"P", "PID"}:
            raise ValueError("expected both controllers")
        p, pid = (_project(traces[name][loop], loop == "PID") for loop in ("P", "PID"))
        if any(a[:2] != b[:2] for a, b in zip(p, pid)):
            raise ValueError("unaligned clocks or disturbances")
        pairs.append([p, pid])
    # No trace strings, labels or user-controlled keys enter the HTML.
    payload = json.dumps(pairs, allow_nan=False, separators=(",", ":"))
    script = _JS.replace("/*TRACES*/[]", payload)
    return (_PAGE.replace("@CSSHASH@", _digest(_CSS)).replace("@JSHASH@", _digest(script))
            .replace("@STYLE@", _CSS).replace("@SCRIPT@", script))


_PAGE = """<!doctype html>
<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer">
<meta name="opentriplex-output" content="local-control">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; base-uri 'none'; form-action 'none'; style-src 'sha256-@CSSHASH@'; script-src 'sha256-@JSHASH@'; connect-src 'none'">
<title>OpenTriplexFCS</title>
<style>@STYLE@</style>
</head>
<body>
<header><div class="wrap">
<strong><svg viewBox="0 0 34 30" aria-hidden="true"><path d="M2 25 16 3l15 22M9 25l7-11 8 11M2 25h29"/></svg>OpenTriplexFCS</strong>
<span class="badge">SIL · 24</span><button id="lang" type="button">English</button>
</div></header>
<main class="wrap">
<div class="title">
<div><h1 id="title"></h1><p id="intro"></p></div>
<label><span id="scenario"></span><select id="cases"></select></label>
</div>
<section id="summary"></section>
<section class="workbench">
<div class="tools"><div id="views"></div><div id="ranges"></div></div>
<div class="reader">
<button id="prev" type="button">−</button><output id="time"></output>
<button id="next" type="button">+</button><input type="range" id="seek" min="0" max="4399" step="1">
<button id="lock" type="button"></button></div>
<div id="plots"></div>
<div id="events"></div>
</section>
<p id="help"></p>
<details open><summary id="guide"></summary><div id="notes"></div></details>
<noscript>请启用 JavaScript 阅读离线曲线。 Enable JavaScript to view the offline traces.</noscript>
</main>
<script>@SCRIPT@</script></body></html>
"""


_CSS = """
:root{--ink:#182f43;--muted:#4c6375;--line:#d7e1e7;--p:#235aaf;--pid:#007969;
 --gold:#a9570d;--violet:#8652a4;--panel:#fff;--soft:#e9f0f5}
*{box-sizing:border-box}
body{margin:0;background:#f2f5f7;color:var(--ink);font:14px/1.5 system-ui,"Microsoft YaHei",sans-serif}
.wrap{width:min(1300px,94%);margin:auto}
header{background:#122c41;color:#f9fcff}
header .wrap,header strong,.title,.tools,.reader,.group,.rowhead,#views,#ranges{display:flex;align-items:center}
header .wrap{min-height:54px;gap:16px}
header strong{gap:10px;font-size:17px}
svg{width:30px;fill:none;stroke:#65dbc5;stroke-width:2;stroke-linejoin:round}
.badge{color:#c5d7e7;font:600 12px ui-monospace,monospace;letter-spacing:.08em}
button,select{color:inherit;background:white;border:1px solid var(--line);border-radius:6px;cursor:pointer;
 font:inherit;font-weight:600;padding:6px 12px;min-height:33px}
button:hover,select:hover{border-color:#718ca0}
button:focus-visible,select:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid #519ee2;outline-offset:2px}
button:disabled{opacity:.45;cursor:default}
#lang{margin-left:auto;background:transparent;color:white;border-color:#617889;font-size:13px}
.title{justify-content:space-between;flex-wrap:wrap;gap:12px;margin:20px 0 16px}
h1{font-size:clamp(23px,2.5vw,30px);line-height:1.25;margin:0 0 6px;letter-spacing:-.025em}
p{margin:0;color:var(--muted)}
label{display:flex;align-items:center;gap:10px;font-weight:600;color:var(--muted)}
select{min-width:252px;font-size:15px;color:var(--ink);padding:10px 12px}
#summary,.workbench,details{border:1px solid var(--line);border-radius:10px;background:white}
#summary{margin-bottom:14px;overflow-x:auto}
table{border-spacing:0;width:100%;white-space:nowrap;text-align:right;line-height:1.3}
th,td{padding:7px 18px;border-bottom:1px solid #eaf0f3}
th{font-size:12px;color:var(--muted);font-weight:600;background:#fbfcfd}
td,output,.value,.stat{font-family:ui-monospace,Consolas,monospace;font-variant-numeric:tabular-nums}
td{font-size:15px}
tr:last-child td{border:0}
th:first-child,td:first-child{text-align:left;position:sticky;left:0;background:#fbfcfd}
td:first-child{font-weight:bold}
.blue{color:var(--p)}.green{color:var(--pid)}.gold{color:var(--gold)}.violet{color:var(--violet)}
.tools,.reader,.rowhead{gap:8px;flex-wrap:wrap;justify-content:space-between}
.tools{padding:12px 16px 9px}
#views,#ranges{gap:5px;flex-wrap:wrap}
#views button{border-color:transparent;color:var(--muted)}
#views button[aria-pressed=true]{background:var(--ink);color:white}
#ranges button,#lock{font-size:13px}
#ranges button[aria-pressed=true],#lock[aria-pressed=true]{background:#e1f3ef;color:#036b60;border-color:#90cbbb}
.reader{position:sticky;top:0;z-index:3;background:#f5f9fc;border-block:1px solid var(--line);padding:7px 16px}
.reader button{min-width:34px;padding:4px 9px}
output{font-size:14px;font-weight:bold;white-space:pre;min-width:15ch;text-align:center}
#seek{flex:1;min-width:60px;accent-color:#007969;cursor:pointer}
.plot{padding:8px 16px 4px;border-bottom:1px solid #e3eaee}
.rowhead{font-weight:650;font-size:14px;min-height:24px}
.rowhead small{color:var(--muted);font-size:12px;font-weight:500;margin-left:7px}
.group{gap:4px 16px;flex-wrap:wrap}
.value{font-size:13px;font-weight:600;white-space:pre}
.value::before{content:"";display:inline-block;width:14px;border-top:2px solid;margin:0 6px 4px 0}
.value.dash::before{border-top-style:dashed}
.graph{position:relative;margin-top:3px}
canvas{display:block;width:100%;height:120px;cursor:crosshair;touch-action:pan-y}
.short canvas{height:84px}
.marker{position:absolute;width:1px;background:#283948;pointer-events:none;top:4px;bottom:20px}
#events .plot{border-bottom:none}
#events canvas{height:126px}
.stat{font-size:12px;color:var(--muted)}
#help{margin:12px 2px;font-size:13px}
details{margin-bottom:32px;padding:12px 16px}
summary{font-weight:650;cursor:pointer}
#notes{display:grid;grid-template-columns:1fr 1fr;gap:8px 24px;font-size:13px;margin-top:10px}
@media(max-width:760px){
 .wrap{width:96%}.title{margin:15px 4px}label{width:100%}select{flex:1;min-width:0}
 .tools,.reader,.plot{padding-inline:9px}.tools{gap:8px}
 table{display:grid;grid-auto-flow:column;grid-template-rows:repeat(8,auto);grid-template-columns:1.6fr 1fr 1fr}
 tr{display:contents}
 th,td,td:first-child{padding:4px 8px;text-align:right;font-size:12px}
 th,th:first-child{text-align:left;white-space:normal}
 tr:last-child td{border-bottom:1px solid #eaf0f3}
 #notes{grid-template-columns:1fr}
 button,#ranges button{font-size:12px;padding:5px 8px}
 .value{font-size:12px}.group{gap:2px 10px}.rowhead{gap:2px 10px}
 header .wrap{gap:8px}header strong{font-size:15px;gap:5px}.badge{font-size:11px}
 #seek{order:5;flex-basis:100%;margin:2px 0}.reader{gap:4px}
 output{flex:1}.stat{font-size:11px}
}
"""


_JS = """
"use strict";
// Fixed numeric projection of COMMON, then TERMS for the PID trace only.
const traces = /*TRACES*/[];
const [T,EXTERNAL,ANGLE,RATE,POS,DEMAND,ALLOC,PLANT,LANE,VOTES,P,I,D,FF,GAP,BLOCK] =
  Array.from({length:16}, (_,i)=>i);
const $ = id => document.getElementById(id);
const make = (parent, tag, text="", cls="") => {
  const el = document.createElement(tag);
  el.className = cls;
  el.textContent = text;
  parent.append(el);
  return el;
};
const clamp = (n,a,b) => Math.min(b,Math.max(a,n));
const names = ["roll_pos","roll_neg","pitch_pos","pitch_neg","yaw_pos","yaw_neg","yaw_limit_pos","yaw_limit_neg"];
const controllers = ["P","PID"];
const colours = {blue:"#235aaf",green:"#007969",gold:"#a9570d",violet:"#8652a4"};
const N = traces[0][0].length, dt = traces[0][0][0][T];
let en = false, selected = 6, view = 0, range = 0, pinned = false;
let pair, end, cap, index, lo, hi, plots, status, bands;
const t = (zh,english) => en ? english : zh;
const at = i => i < 0 ? 0 : pair[0][i][T];
const clipped = row => Math.abs(row[DEMAND]) === cap;
const switched = (rows,i) => i>0 && rows[i][LANE]!==rows[i-1][LANE];
const display = x => x===0 ? "0" : Math.abs(x)<.0001 ? x.toExponential(3) : String(+x.toPrecision(6));
const sign = x => (x>0?"+":"")+x;
function caseLabel(k) {
  const axis = [t("滚转","Roll"),t("俯仰","Pitch"),t("偏航","Yaw"),t("强偏航扰动","Strong yaw")][k>>1];
  return axis+"   "+sign(traces[k][0][400][EXTERNAL])+" N·m";
}
function selectCase(k) {
  selected = k;
  pair = traces[k];
  cap = k>=4 ? 720 : 10000;
  end = pair[0].findIndex((r,i)=>i>=400 && r[EXTERNAL]===0);
  index = end-1;
  range = 0;
  pinned = false;
  rebuild();
}
function metrics(rows) {
  let peak=0, loaded=0, recovery=0, rms=0, limit=0, blocked=0, switches=0;
  rows.forEach((r,i)=>{
    peak=Math.max(peak,Math.abs(r[ANGLE]));
    if (i>=400 && i<end) loaded+=Math.abs(r[ANGLE])*dt;
    if (i>=end) recovery+=Math.abs(r[ANGLE])*dt;
    if (i>=N-400) rms+=r[ANGLE]**2;
    limit+=Number(clipped(r));
    blocked+=r[BLOCK]||0;
    switches+=Number(switched(rows,i));
  });
  return [peak.toFixed(4),loaded.toFixed(4),recovery.toFixed(4),Math.sqrt(rms/400).toFixed(5),
          (limit*dt).toFixed(3),rows===pair[0]?"—":(blocked*dt).toFixed(3),switches];
}
function summary() {
  $("summary").replaceChildren();
  const table=make($("summary"),"table"), head=make(table,"tr");
  table.setAttribute("aria-label",t("全程对比","Full-run comparison"));
  const labels=[t("全程","Full run"),t("角度绝对峰值","Peak |angle|")+" (°)",t("受扰","Load")+" IAE (°·s)",
    t("恢复","Recovery")+" IAE (°·s)","RMS 20–22 s (°)",t("触限","At limit")+" (s)",
    t("积分受阻","I blocked")+" (s)",t("换源次数","Lane switches")];
  for (const item of labels) make(head,"th",item);
  pair.forEach((rows,j)=>{
    const line=make(table,"tr");
    make(line,"td",controllers[j],j===0?"blue":"green");
    for (const v of metrics(rows)) make(line,"td",v);
  });
}
function choices(id,labels,active,action) {
  const root=$(id);
  root.replaceChildren();
  labels.forEach((label,k)=>{
    const b=make(root,"button",label);
    b.setAttribute("aria-pressed",String(active===k));
    b.onclick=()=>action(k);
  });
}
function windowAt(k,recenter=true) {
  range=k;
  if (k===0) { lo=0; hi=N-1; }
  if (k===1) { lo=300; hi=end+99; }
  if (k===2) { lo=end-100; hi=Math.min(N-1,end+599); }
  if (k===3 && recenter) { lo=clamp(index-50,0,N-100); hi=lo+99; }
  index=clamp(index,lo,hi);
  choices("ranges",[t("全程","Full run"),t("受扰段","Load"),t("卸载段","Release"),t("光标附近","Cursor")+" 0.5 s"],
          range,k=>{windowAt(k); draw();});
}
function rebuild() {
  document.documentElement.lang=en?"en":"zh-CN";
  $("lang").textContent=en?"中文":"English";
  $("title").textContent=t("悬停抗扰响应","Hover disturbance response");
  document.title=$("title").textContent+" · OpenTriplexFCS";
  $("intro").textContent=t("24 维导航 · 软件在环 · 同轴对比","24-state navigation · Software in the loop · Same-axis comparison")
    +"  ·  200 Hz  ·  22 s  ·  "+t("扰动","Load")+" 2.000–"+at(end-1).toFixed(3)+" s";
  $("scenario").textContent=t("场景","Scenario");
  $("cases").replaceChildren();
  names.forEach((id,k)=>{make($("cases"),"option",caseLabel(k)).value=id;});
  $("cases").selectedIndex=selected;
  $("prev").setAttribute("aria-label",t("上一帧","Previous frame"));
  $("next").setAttribute("aria-label",t("下一帧","Next frame"));
  $("seek").setAttribute("aria-label",t("全程时间游标","Full-run time cursor"));
  $("help").textContent=t("移动光标同步读数，单击图表固定读数。用滑块浏览全程，用左右键逐帧查看。浅橙色表示外扰区间。",
    "Hover to inspect, click a plot to pin. Use the slider for the full run and arrow keys for individual frames. Pale amber marks the load.");
  $("guide").textContent=t("读图与计算口径","How to read the traces");
  $("notes").replaceChildren();
  for (const note of [
    t("角度和角速度来自受扰轴的机体仿真真值，位移为三维位置向量的模。时间戳在每个 5 ms 步长末尾，横轴单位为秒。",
      "Angle and rate are simulated truth on the disturbed axis. Displacement is the 3D position norm. Times mark the end of each 5 ms step, in seconds."),
    t("全程表按受扰、卸载后两个区间分别积分角度绝对值（IAE）。RMS 为最后 2 s 的角度均方根。表中时长由逐帧计数换算。",
      "The table integrates absolute angle (IAE) during the load and after release separately. RMS uses the last two seconds. Durations come from frame counts."),
    t("请求为限幅、限速后的轴力矩，分配为六个站位指令合成的力矩，机体为推进模型合成的力矩，不含外扰。触限按请求绝对值等于轴限值计。",
      "Demand follows magnitude and slew limits. Allocation combines six station commands. Plant torque comes from simulated thrust and excludes the external moment. At limit means absolute demand equals the axis cap."),
    t("PID 各项按角加速度计。I 为本帧使用的泄漏后积分，受阻表示反馈限制了拟议的积分更新。反馈短缺包含限幅、限速和分配造成的总差额，按轴惯量折算。P 基线无分项记录。",
      "PID terms are angular accelerations. I is the decayed contribution used this frame. A block limits a proposed integral update. Shortfall includes magnitude, slew and allocation deficits divided by axis inertia. The P baseline has no term breakdown."),
    t("换源指所选计算通道与上一帧不同。票掩码按二进制显示，111 代表三路均参与。换源本身不能判定失效。结果仅适用于该仿真。",
      "A switch means the selected lane changed from the previous frame. Vote mask 111 includes all lanes. Switching alone does not establish a failure. Results apply to this simulation.")
  ]) make($("notes"),"p",note);
  summary();
  setView(view);
}
function setView(k) {
  view=k;
  choices("views",[t("机体响应","Response"),t("力矩分配","Moments"),t("PID 分项","PID terms")],view,setView);
  windowAt(range,false);
  $("plots").replaceChildren();
  $("events").replaceChildren();
  plots=[];
  const signal=(j,key,label,colour,dash=false)=>({
    label,colour,dash,read:i=>typeof key==="number"?pair[j][i][key]:key(pair[j][i])
  });
  const both=key=>[signal(0,key,"P","blue",true),signal(1,key,"PID","green")];
  function panel(title,unit,lines,kind="line") {
    const root=make(kind==="events"?$("events"):$("plots"),"div","","plot"+(kind==="step"?" short":""));
    const header=make(root,"div","","rowhead"), h=make(header,"span",title);
    make(h,"small",unit);
    const group=make(header,"div","","group");
    for (const line of lines) line.output=make(group,"span","","value "+line.colour+(line.dash?" dash":""));
    if (kind==="events") status=make(group,"span","","stat");
    const surface=make(root,"div","","graph"), canvas=make(surface,"canvas");
    canvas.setAttribute("aria-label",title+" "+unit);
    const chart={canvas,marker:make(surface,"div","","marker"),lines,kind};
    plots.push(chart);
    const locate=e=>{
      const x=e.clientX-canvas.getBoundingClientRect().left;
      inspect(clamp(Math.round((x-chart.left)/chart.width*(hi-lo+1))+lo-1,lo,hi));
    };
    canvas.onpointermove=e=>{if (!pinned && e.pointerType!=="touch") locate(e);};
    canvas.onclick=e=>{locate(e);pinned=!pinned;readout();};
  }
  if (view===0) {
    panel(t("姿态角","Attitude angle"),"°",both(ANGLE));
    panel(t("角速度","Angular rate"),"rad/s",both(RATE));
    panel(t("位置偏移","Displacement"),"m",both(POS));
  } else if (view===1) {
    for (const j of [0,1]) panel(controllers[j]+" · "+t("轴力矩","Axis moment"),"N·m",[
      signal(j,PLANT,t("机体","Plant"),"gold"),
      signal(j,ALLOC,t("分配","Allocated"),"green"),
      signal(j,DEMAND,t("请求","Demand"),"blue",true)],"moment");
    panel(t("请求 − 分配","Demand − allocated"),"N·m",both(r=>r[DEMAND]-r[ALLOC]));
    panel(t("分配 − 机体","Allocated − plant"),"N·m",both(r=>r[ALLOC]-r[PLANT]));
  } else {
    for (const [key,label,name,colour] of [
      [P,t("比例","Proportional"),"P","blue"],[I,t("积分","Integral"),"I","green"],
      [D,t("微分","Derivative"),"D","violet"],[FF,t("前馈","Feedforward"),"FF","gold"],
      [GAP,t("反馈短缺","Feedback shortfall"),"Δ","violet"]
    ]) panel(label,"rad/s²",[signal(1,key,name,colour)]);
  }
  panel(t("外部扰动力矩","External moment"),"N·m",[signal(0,EXTERNAL,t("外扰","Load"),"gold")],"step");
  panel(t("触限与换源","Limits and lane changes"),"±"+cap+" N·m",[],"events");
  draw();
}

// Share clock and margins across all plots. Match both torque scales as well.
function extent(charts) {
  let min=0, max=0;
  for (const chart of charts) for (const line of chart.lines) {
    for (let i=lo;i<=hi;i++) {
      const v=line.read(i);
      min=Math.min(min,v);
      max=Math.max(max,v);
    }
  }
  const tick=nice((max-min || 1)/4);
  return {min:Math.floor(min/tick)*tick,max:max===min?tick:Math.ceil(max/tick)*tick,tick};
}
function nice(x) {
  const power=10**Math.floor(Math.log10(x));
  return power*[1,2,2.5,5,10].find(n=>n*power>=x);
}
function draw() {
  const moments=plots.filter(c=>c.kind==="moment"), scale=extent(moments);
  for (const chart of plots) {
    const {canvas,kind,lines}=chart;
    const w=canvas.clientWidth,h=canvas.clientHeight,ratio=Math.min(2,window.devicePixelRatio||1);
    canvas.width=Math.round(w*ratio);
    canvas.height=Math.round(h*ratio);
    const ctx=canvas.getContext("2d");
    ctx.scale(ratio,ratio);
    ctx.font="11px system-ui, sans-serif";
    const left=chart.left=74, right=w-17, width=chart.width=right-left;
    const top=8,bottom=h-22;
    const start=at(lo-1),finish=at(hi), x=time=>left+width*(time-start)/(finish-start);
    const x0=clamp(x(2),left,right),x1=clamp(x(at(end-1)),left,right);
    ctx.fillStyle="#fff3de";
    ctx.fillRect(x0,top,x1-x0,bottom-top);
    function segment(a,b,c,d,colour) {
      ctx.strokeStyle=colour;
      ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(c,d);ctx.stroke();
    }
    const step=nice((finish-start)/Math.max(2,width/72));
    ctx.textAlign="center";
    ctx.fillStyle="#51657a";
    for (let n=Math.ceil(start/step-1e-8);n*step<=finish+1e-8;n++) {
      const time=n*step;
      segment(x(time),top,x(time),bottom,"#e4ecf1");
      ctx.fillText(String(+time.toFixed(3)),x(time),h-6);
    }
    ctx.textAlign="left";ctx.fillText("s",right+9,h-6);
    ctx.textAlign="right";
    if (kind==="events") {
      events(ctx,x,left,width);
      continue;
    }
    const {min,max,tick}=kind==="moment"?scale:extent([chart]);
    const y=v=>bottom-(bottom-top)*(v-min)/(max-min);
    const count=Math.round((max-min)/tick);
    for (let n=0;n<=count;n++) {
      const v=(Math.round(min/tick)+n)*tick;
      segment(left,y(v),right,y(v),v===0?"#99abb8":"#dce5eb");
      ctx.fillText(display(v),left-8,y(v)+4);
    }
    ctx.save();ctx.beginPath();ctx.rect(left,top-2,width,bottom-top+4);ctx.clip();
    if (kind==="moment") {
      ctx.setLineDash([2,4]);
      for (const v of [-cap,cap]) segment(left,y(v),right,y(v),"#b4563e");
    }
    for (const line of lines) {
      ctx.strokeStyle=colours[line.colour];
      ctx.lineWidth=line.dash?1.5:1.7;
      ctx.setLineDash(line.dash?[5,3]:[]);
      ctx.beginPath();
      for (let i=lo;i<=hi;i++) {
        const level=y(line.read(i));
        if (kind==="step") ctx.lineTo(x(at(i-1)),level);
        ctx.lineTo(x(at(i)),level);
      }
      ctx.stroke();
    }
    ctx.restore();
  }
  readout();
}
// A dense band counts switches per time bin. At high zoom, show every selected lane.
function events(ctx,x,left,width) {
  const detailed=width/(hi-lo+1)>=2;
  const subtitles=[t("P 触限","P cap"),t("PID 触限","PID cap"),t("积分受阻","I block"),
    detailed?t("P 通道","P lane"):t("P 换源","P switch"),
    detailed?t("PID 通道","PID lane"):t("PID 换源","PID switch")];
  const laneColours=["#3669aa","#a4531f","#007969"];
  for (let j=0;j<5;j++) {
    const y=8+20*j;
    ctx.fillStyle="#485f71";ctx.fillText(subtitles[j],left-8,y+11);
    ctx.fillStyle="#edf2f6";ctx.fillRect(left,y,width,15);
    if (j<3) {
      ctx.fillStyle=j===0?colours.blue:j===1?colours.green:colours.violet;
      const active=i=>j===2?pair[1][i][BLOCK]:clipped(pair[j][i]);
      for (let i=lo;i<=hi;i++) {
        if (!active(i)) continue;
        const a=x(at(i-1));
        while (i<hi && active(i+1)) i++;
        ctx.fillRect(a,y,Math.max(1,x(at(i))-a),15);
      }
    } else {
      const rows=pair[j-3];
      const bin=detailed?1:Math.ceil((hi-lo+1)*5/width);
      for (let i=lo;i<=hi;i+=bin) {
        const stop=Math.min(i+bin,hi+1),a=x(at(i-1)),b=x(at(stop-1));
        if (detailed) {
          ctx.fillStyle=laneColours[rows[i][LANE]];
        } else {
          let changes=0;
          for (let k=i;k<stop;k++) changes+=Number(switched(rows,k));
          ctx.fillStyle="#243f5c";
          ctx.globalAlpha=changes/(stop-i);
        }
        ctx.fillRect(a,y,b-a+.2,15);
        ctx.globalAlpha=1;
      }
    }
  }
  bands=detailed?t("通道 0 蓝 / 1 棕 / 2 绿","Lane 0 blue / 1 brown / 2 green"):
    t("越深表示换源越频繁","Darker bands indicate more switching");
}
function readout() {
  $("time").textContent=at(index).toFixed(3)+" s  ·  #"+String(index).padStart(4,"0");
  $("seek").value=index;
  $("seek").setAttribute("aria-valuetext",$("time").textContent);
  $("prev").disabled=index===0;
  $("next").disabled=index===N-1;
  $("lock").setAttribute("aria-pressed",String(pinned));
  $("lock").textContent=pinned?t("解除固定","Unpin"):t("固定读数","Pin");
  for (const chart of plots) {
    chart.marker.style.left=(chart.left+chart.width*(at(index)-at(lo-1))/(at(hi)-at(lo-1)))+"px";
    for (const line of chart.lines) {
      const value=line.read(index);
      line.output.textContent=line.label+" "+(chart.kind==="moment"?String(value):display(value));
    }
  }
  const info=pair.map((rows,j)=>{
    const row=rows[index], lane=row[LANE];
    const change=switched(rows,index)?rows[index-1][LANE]+"→"+lane:lane;
    return controllers[j]+" "+change+" ["+row[VOTES].toString(2).padStart(3,"0")+"]"+
      (clipped(row)?t(" 触限"," cap"):"")+(row[BLOCK]?t(" 受阻"," block"):"");
  });
  status.textContent=bands+"  ·  "+t("通道 [票掩码]","Lane [mask]")+"  "+info.join("  /  ");
}
function inspect(k) {
  index=clamp(k,0,N-1);
  if (index<lo || index>hi) {
    windowAt(range===3?3:0);
    draw();
  } else readout();
}
$("cases").onchange=()=>selectCase($("cases").selectedIndex);
$("lang").onclick=()=>{en=!en;rebuild();};
$("lock").onclick=()=>{pinned=!pinned;readout();};
$("seek").oninput=()=>inspect(Number($("seek").value));
$("prev").onclick=()=>inspect(index-1);
$("next").onclick=()=>inspect(index+1);
document.addEventListener("keydown",e=>{
  if (e.target.matches("select,input")||e.altKey||e.ctrlKey||e.metaKey) return;
  if (e.key==="ArrowLeft"||e.key==="ArrowRight") {
    e.preventDefault();
    inspect(index+(e.key==="ArrowLeft"?-1:1));
  }
});
let resize;
window.addEventListener("resize",()=>{cancelAnimationFrame(resize);resize=requestAnimationFrame(draw);});
selectCase(selected);
"""
