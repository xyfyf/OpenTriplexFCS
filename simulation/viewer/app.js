// SPDX-License-Identifier: GPL-3.0-or-later
(() => {
"use strict";
const [caseIndex, result, rows] = JSON.parse('/*DATA*/');
const $ = id => document.getElementById(id);
const last = rows.length - 1;
const status = ["HORIZON", "GROUND", "NUMERIC"][result];
const titles = [
  ["单个推进站选用了不同来源", "One station selects a different source"],
  ["一个接收端看到的提案不同", "One receiver sees a different set of proposals"],
  ["缺票后持续保持", "Persistent hold after missing votes"],
  ["缺票后重新核验", "Revalidation after missing votes"],
  ["缺票时通道重启", "Lane restart during a voting gap"],
  ["缺票与共同偏差", "Voting gap with shared bias"],
  ["接收时钟漂移", "Receiver clock drift"],
  ["发送时钟漂移", "Sender clock drift"],
  ["爬升中失去一个推进站", "Station loss during climb"],
  ["完整倾转任务", "Full conversion mission"],
  ["带爬升前馈的倾转任务", "Conversion with climb feedforward"],
  ["共同高度偏差", "Shared height bias"],
  ["共同偏差与高度参照", "Shared bias with a height reference"],
  ["共同偏差与参照丢失", "Shared bias with the height reference lost"],
  ["单通道高度偏差", "Height bias on one lane"],
  ["传输中的副本", "Copy in transit"],
  ["任务超时", "Late task"],
  ["暂停后重启", "Restart after suspension"],
  ["爬升中失站 · 启用爬升前馈", "Station loss with climb feedforward"],
  ["无故障对照 · 双窗监视", "Nominal climb with two time windows"],
  ["辅助参考漂移 · 原位置检查", "Drifting reference · Position check"],
  ["辅助参考漂移 · 垂速比较", "Drifting reference · Rate comparison"],
  ["辅助参考漂移 · 惯性核对", "Drifting reference · Inertial checks"],
  ["主估计漂移 · 原位置检查", "Primary drift · Position check"],
  ["主估计漂移 · 垂速比较", "Primary drift · Rate comparison"],
  ["主估计漂移 · 惯性核对", "Primary drift · Inertial checks"],
  ["切换后 P2 丢失惯导样本", "P2 misses an IMU sample after substitution"],
  ["主辅垂速同时突变", "Both vertical rates change together"],
  ["主辅同步渐变 · 100 ms", "Both rates drift · 100 ms"],
  ["主辅同步渐变 · 100 ms 和 1 s", "Both rates drift · 100 ms and 1 s"],
  ["低速参考漂移漏检", "Missed slow reference drift"],
  ["完整倾转任务 · 双窗监视", "Conversion with both time windows"],
  ["辅助参考分段漂移", "Stepped drift in the reference"],
  ["主故障恢复后辅助源漂移", "Reference drift after a primary fault"],
  ["4 号站恰好赶上锁存", "Station 4 meets the cutoff"],
  ["4 号站晚到 1 µs", "Station 4 misses the cutoff by 1 µs"],
  ["晚到后连续两帧复核", "Two clean checks after a late arrival"],
  ["P2 重启打断复核", "A P2 restart interrupts recovery"],
  ["复核漏过共同偏差", "Shared bias during revalidation"],
  ["3.5 ms 锁存 · 爬升中失站", "Station loss with a 3.5 ms latch"],
  ["3.5 ms 锁存 · 失站与前馈", "Station loss with feedforward and a 3.5 ms latch"],
  ["3.5 ms 锁存 · 完整倾转任务", "Full conversion with a 3.5 ms latch"]
];
const labels = {
  viewer:["分布式仿真回放","Distributed simulation replay"],
  offline:["离线查看","Offline report"],
  frame:["帧号","Frame"], receivers:["局部表决","Local ballots"],
  endpoint:["接收端","Receiver"], seen:["收到","Seen"], eligible:["可参投","Eligible"],
  votes:["票组","Votes"], winner:["选源","Source"], held:["保持帧数","Hold length"],
  motion:["机体运动","Aircraft motion"], chartHint:["点击曲线定位帧","Select a frame on any plot"],
  vertical:["高度与垂速","Vertical navigation"],
  reading:["当前通道 · 点击跳到首次出现帧","Current lanes · Select to jump to the first occurrence"],
  rawError:["主估计最大位置误差","Peak primary position error"],
  sentError:["已发提案最大位置误差","Peak sent position error"],
  pathError:["实际高度减目标高度","Actual minus target height"],
  interpretation:["位置误差按帧初真值计算，取通道绝对最大值。高度跟踪误差取帧末，使用仿真真值。主辅垂速都可能出错，撤销参考后仍可能使用错误的主估计。",
                  "Position errors are the largest absolute differences from simulated truth across lanes at interval start. Tracking uses truth at interval end. When both rates are wrong, rejecting the reference can leave a faulty primary in use."],
  xaxis:["帧号 · 每帧 5 ms","Frame · 5 ms per interval"],
  explain:["P1、P2、P3 是三个通道。不同接收端可以选用不同来源。只有实际拼出的整组指令与所有已发送的完整提案都不相同，且本帧确有提案时，才记为 off_vector。","P1, P2 and P3 are lanes. Receivers can choose different sources. The off_vector flag requires at least one sent proposal and an applied command vector that differs from every complete sent proposal."],
  scope:["数据核对范围与安全边界","Checks and safety limits"],
  criteria:["机体越界检查滚转、俯仰、偏航、迎角和向下速度。已发送通道的力残差超过 150 N，或滚转、俯仰、偏航力矩残差分别超过 150、150、50 N·m 时，标记分配超阈。推力请求 ≤ 1 N 或 ≥ 6999 N 时标记对应推进站。请求值与实际推力可能不同。","Aircraft limits cover roll, pitch, yaw, angle of attack and down speed. A sent lane exceeds an allocation threshold above 150 N of force residual or above 150, 150 or 50 N·m of roll, pitch or yaw moment residual respectively. The station check uses a mixed thrust request ≤ 1 N or ≥ 6999 N. Actual thrust can differ."],
  limits:["生成时对照收据检查了场景和摘要的 SHA-256、检查点及页面事件统计。摘要中的 off_vector 来自上游审计，页面没有原始指令，也没有重新执行仿真。收据未签名，哈希一致不能证明来源。","The generator checked scenario and summary SHA-256 values against the receipt, plus checkpoints and displayed event totals. The off_vector flag comes from the upstream audit. This page has no raw commands and does not repeat the simulation. The receipt is unsigned. Matching hashes cannot establish provenance."],
  risk:["GROUND 表示模型参考点达到假设平面。NUMERIC 表示下一步运动不可用，末行保留上次有效样本。HORIZON 表示时域结束。即使故障结果符合预期，也不能证明安全飞行或着陆。","GROUND marks the assumed plane. NUMERIC retains the last valid motion sample after an unusable step. HORIZON marks the end of the interval. Even an expected failure that passes regression provides no proof of safe flight or landing."]
};
const hasDiagnostics = rows[0].length >= 24;
const hasVertical = rows[0].length === 33;
const events = [
  ["视图不同","View differs"], ["选源不同","Source differs"], ["偏离全部提案","Off vector"],
  ["保持","Hold"], ["机体姿态或速度越界","Attitude / speed limit"], ["高度偏差 > 0.2 m","Height error > 0.2 m"],
  ["分配残差超阈","Allocation residual high"], ["推力请求接近边界","Thrust request near bound"]
].map((label, i) => {
  const field = i < 6 ? i+3 : i+14;
  return {label, field, recorded:i < 6 || hasDiagnostics, first:rows.findIndex(r => r[field]),
          total:rows.reduce((n,r) => n + Number(Boolean(r[field])), 0)};
});
const checks = [events[4],events[6],events[7]];
const motionBits = [
  ["滚转","Roll"],["俯仰","Pitch"],["偏航","Yaw"],["迎角","Angle of attack"],["向下速度","Down speed"]
];
const requested = /^#(en|zh-CN)(?:\/(\d{1,5}))?$/.exec(typeof location === "object" ? location.hash : "");
let lang = requested ? Number(requested[1] === "en") :
           document.documentElement.lang === "en" ? 1 : 0;
const t = pair => pair[lang];
const choose = (zh,en) => lang ? en : zh;
const set = (id,value) => { $(id).textContent = value; };
const element = (tag, parent) => parent.appendChild(document.createElement(tag));
const entries = Array.from({length:10}, (_,i) => i);
const unpack = (row,i) => {
  const v = row[10+i];
  return {seen:v&7, eligible:(v>>>3)&7, votes:(v>>>6)&7, winner:(v>>>9)&3,
          blocked:(v>>>11)&7, holds:v>>>14};
};
function lanes(mask) {
  return [0,1,2].filter(i => mask & 1<<i).map(i => "P"+(i+1)).join(" ") || "—";
}
function nodeName(i) {
  return (i < 6 ? choose("推进站 ","Station ") : choose("舵面端 ","Surface ")) + i;
}
const sourceEvents = [
  ["主垂速与惯性不符","Primary rate mismatch"],["辅助垂速与惯性不符","Doppler rate mismatch"],
  ["采用参考位置","Reference position used"],["同时替代位置和垂速","Both measurements replaced"],
  ["参考不可用","Reference unavailable"]
].map((label,i)=>({label,field:24+i,first:rows.findIndex(r => r[24+i])}));
const firstSource = rows.findIndex(row => sourceEvents.some(e => row[e.field]));
const initialEvent = firstSource >= 0 ? firstSource :
  [2,1,3,0,4,5,6,7].map(i => events[i].first).find(x => x >= 0);
let current = result ? last : initialEvent ?? 0;
if (requested && Number(requested[2]) <= last) current = Number(requested[2]);
let selected = 0;
const table = entries.map(i => {
  const tr = element("tr", $("rows"));
  const heading = element("th", tr);
  heading.scope = "row";
  const button = element("button", heading);
  const cells = Array.from({length:5}, () => element("td", tr));
  button.onclick = () => { selected = i; update(); };
  return {tr,button,cells};
});
function selectIssue() {
  const row = rows[current];
  const mask = row[4] || row[6] || row[3];
  selected = entries.find(i => mask & 1<<i) ?? 0;
}
function go(n, focus=false) {
  if (Number.isFinite(n)) current = Math.min(last,Math.max(0,Math.round(n)));
  if (focus) selectIssue();
  update();
}
function navigation() {
  if (hasVertical) {
    $("vertical").hidden = false;
    $("sources").replaceChildren();
    sourceEvents.forEach(e => {
      const b = element("button",$("sources"));
      b.type = "button";
      b.textContent = t(e.label);
      e.lanes = element("span",b);
      e.button = b;
      b.disabled = e.first < 0;
      const caption = e.first < 0 ? choose("未出现","No occurrence") :
        choose("首次 #","First #")+e.first;
      element("small",b).textContent = caption;
      b.onclick = () => go(e.first,true);
    });
  }
  $("jumps").replaceChildren();
  $("diagnostics").replaceChildren();
  $("events").setAttribute("aria-label",choose("事件与诊断","Events and diagnostics"));
  element("span",$("jumps")).textContent = choose("跳到首次出现","Jump to first");
  function jump(e,parent) {
    const b = element("button",parent);
    b.type = "button";
    const first = e.first >= 0 ? "#"+e.first : "—";
    b.textContent = t(e.label);
    element("b",b).textContent = e.recorded ? first : choose("未记录","Not recorded");
    b.disabled = e.first < 0;
    b.title = e.recorded ? choose("共 "+e.total+" 帧", e.total+" frames in total") :
                           choose("旧版摘要无此字段","Field absent in this summary");
    b.onclick = () => go(e.first,true);
    e.button = b;
  }
  events.filter(e => !checks.includes(e)).forEach(e => jump(e,$("jumps")));
  checks.forEach((e,i) => {
    e.panel = element("div",$("diagnostics"));
    e.panel.className = ["motion-check","allocation-check","thrust-check"][i];
    const head = element("div",e.panel);
    jump(e,head);
    if (e.recorded) {
      element("span",head).textContent = choose("共 "+e.total+" 帧",e.total+" frames");
      e.detail = element("p",e.panel);
      e.track = element("canvas",e.panel);
      e.track.setAttribute("aria-label",t(e.label)+choose(" · 帧分布"," · Frame distribution"));
      e.track.onclick = ev => go((ev.clientX-e.track.getBoundingClientRect().left) /
                                  e.track.clientWidth*last,true);
    } else {
      e.panel.classList.add("unrecorded");
      element("p",e.panel).textContent = choose("旧版摘要缺少此项","Unavailable in this summary");
    }
  });
  set("guide",hasDiagnostics ?
    choose("色带标出事件帧，点击可定位。分配残差与推力边界仅供诊断，不能单独判定故障。",
           "Select a point on a strip to seek. Allocation residuals and thrust bounds are diagnostic only. Neither establishes a fault.") :
    choose("旧版摘要仅提供机体越界记录。点击色带可定位帧。",
           "This earlier summary only records aircraft limits in this section. Select a point on the strip to seek."));
  checks.forEach(buildTrack);
}
function buildTrack(e) {
  if (!e.recorded) return;
  const width = Math.max(1,Math.round(e.track.clientWidth*2));
  e.track.width = width;
  e.track.height = 22;
  e.base = document.createElement("canvas");
  e.base.width = width;
  e.base.height = e.track.height;
  e.x = k => Math.round((width-1)*k/Math.max(1,last));
  const ctx = e.base.getContext("2d");
  ctx.fillStyle = "#dce6ea";
  ctx.fillRect(0,5,width,12);
  ctx.fillStyle = getComputedStyle(e.panel).getPropertyValue("--accent").trim();
  rows.forEach((row,k) => {
    if (row[e.field]) ctx.fillRect(e.x(k),5,Math.max(2,e.x(k+1)-e.x(k)),12);
  });
  drawTrack(e);
}
function drawTrack(e) {
  if (!e.recorded) return;
  const ctx = e.track.getContext("2d");
  ctx.clearRect(0,0,e.track.width,e.track.height);
  ctx.drawImage(e.base,0,0);
  ctx.fillStyle = "#102e3b";
  ctx.fillRect(Math.max(0,Math.min(e.x(current)-2,e.track.width-4)),0,4,22);
}
function diagnosticDetails(row) {
  const names = motionBits.filter((_,i) => row[7] & 1<<i).map(t);
  checks[0].detail.textContent = names.join(" · ") || choose("当前帧未越界","Within limits this frame");
  if (hasDiagnostics) {
    const sources = row[20] ? lanes(row[20]) : choose("未超阈","Within thresholds");
    checks[1].detail.textContent = row[9] ?
      sources+" · "+choose("峰值 ","Peaks ")+format(row[22])+" N / "+format(row[23])+" N·m" :
      choose("无已发送提案 · 无残差样本","No sent proposal · No residual sample");
    checks[1].detail.title = row[9] ? row[22]+" N / "+row[23]+" N·m" : "";
    const stations = entries.slice(0,6).filter(i => row[21] & 1<<i);
    checks[2].detail.textContent = stations.length ?
      choose("推进站 ","Station ")+stations.join(", ")+" · ≤1 / ≥6999 N" :
      choose("各站请求均在 (1, 6999) N 内","All requests inside (1, 6999) N");
  }
  checks.forEach(e => {
    e.panel.classList.toggle("flagged",Boolean(row[e.field]));
    drawTrack(e);
  });
}
function localDetail(row) {
  const a = unpack(row,selected);
  const blocked = choose("当前隔离","Blocked") + " " + lanes(a.blocked);
  let source;
  if (a.holds) {
    const prior = current - a.holds;
    const from = prior < 0 ? choose("初值","initial value") :
      "#"+prior+" · P"+(unpack(rows[prior],selected).winner+1);
    source = choose("保持 "+from+" 的输出，已持续 "+a.holds*5+" ms",
                    "Held output from "+from+" for "+a.holds*5+" ms");
  } else {
    source = choose("本帧采用 ","Selected ")+"P"+(a.winner+1);
  }
  return [nodeName(selected), source, blocked].join("　·　");
}
function update() {
  const row = rows[current];
  $("frame").value = $("slider").value = current;
  $("prev").disabled = current === 0;
  $("next").disabled = current === last;
  const numericEnd = result === 2 && current === last;
  set("clock", ((current+Number(!numericEnd))*.005).toFixed(3)+" s");
  events.forEach(e => e.button.classList.toggle("active",Boolean(row[e.field])));
  table.forEach(({tr,button,cells},i) => {
    const a = unpack(row,i);
    button.textContent = nodeName(i);
    button.setAttribute("aria-pressed",String(i===selected));
    tr.className = (i===selected ? "current " : "") + ((row[3]|row[6]) & 1<<i ? "marked" : "");
    [lanes(a.seen),lanes(a.eligible),lanes(a.votes),
     a.holds ? choose("保持","HOLD") : "P"+(a.winner+1), String(a.holds)]
      .forEach((text,j) => { cells[j].textContent = text; });
    cells[3].className = a.holds ? "held" : "winner";
    cells[4].className = a.holds ? "held" : "";
  });
  const holding = entries.filter(i => row[6] & 1<<i).length;
  const split = Boolean(row[4]);
  const first = holding ? choose(holding+" 个接收端保持原输出",holding+" of 10 receivers holding") :
    split ? choose("各接收端选用了不同通道","Receivers chose different lanes") :
    row[3] ? choose("局部视图有差异，选源一致","Views differ, selected source agrees") :
    choose("十个接收端选源一致","All ten receivers agree on the source");
  const second = row[5] ? choose("实际指令与所有完整提案均不同","Actual vector differs from every proposal") :
    !row[9] ? choose("没有可供比较的提案","No proposal for comparison") :
    choose("实际指令匹配至少一份完整提案","Actual vector matches a complete proposal");
  set("finding",first+" · "+second);
  set("applied",choose("更新 "+(10-holding)+" / 10　·　保持 "+holding,
                       (10-holding)+" / 10 updated　·　"+holding+" held"));
  set("detail",localDetail(row));
  if (hasVertical) {
    sourceEvents.forEach(e => {
      e.lanes.textContent = lanes(row[e.field]);
      e.button.classList.toggle("active",Boolean(row[e.field]));
    });
    const absent = choose("无样本","No sample");
    set("rawError",row[29] ? format(row[30])+" m" : absent);
    set("sentError",row[9] ? format(row[31])+" m" : absent);
    set("pathError",format(row[32])+" m");
  }
  diagnosticDetails(row);
  charts.forEach(drawCursor);
}

// Keep full-resolution samples. A cached background avoids redrawing the
// complete mission as the reader scrubs through the time series.
const charts = [["相对高度","Relative height"],["向下速度","Down speed"],["平均倾角","Mean tilt"]]
  .map((label,i) => {
    const fig = element("figure",$("charts"));
    const caption = element("figcaption",fig);
    const name = element("span",caption);
    const value = element("output",caption);
    const canvas = element("canvas",fig);
    const base = document.createElement("canvas");
    const magnitude = rows.reduce((a,r) => Math.max(a,Math.abs(r[i])),0);
    const small = magnitude < (i===2 ? .02 : .1);
    const unit = (small ? ["mm","mm/s","mrad"] : ["m","m/s","°"])[i];
    const factor = small ? 1000 : i===2 ? 180/Math.PI : 1;
    const values = rows.map(r => r[i]*factor);
  const lo = values.reduce((a,b) => Math.min(a,b),0);
  const hi = values.reduce((a,b) => Math.max(a,b),0);
    const span = Math.max(hi-lo,.01);
    const chart = {base,canvas,name,value,label,unit,values,lo,hi:lo+span,span,
                   color:["#00776e","#315a9b","#8b5427"][i]};
    canvas.onclick = e => go((e.clientX-canvas.getBoundingClientRect().left-56) /
                             (canvas.clientWidth-64)*last);
    return chart;
  });
const format = n => {
  if (n === 0) return "0";
  if (Math.abs(n) < .0001) return n.toExponential(2);
  return String(Number(n.toPrecision(4)));
};
function background(chart) {
  const {canvas,base,lo,hi,span,color,values} = chart;
  // A tab can be restored or resized before layout. Keep the bitmap
  // drawable even on that first zero-sized pass, then remeasure it.
  const width = Math.max(96,canvas.clientWidth), height = Math.max(36,canvas.clientHeight);
  const scale = Math.min(window.devicePixelRatio || 1,3);
  canvas.width = base.width = Math.round(width*scale);
  canvas.height = base.height = Math.round(height*scale);
  chart.x = k => 56 + (width-64)*k/Math.max(1,last);
  chart.y = n => 11 + (height-22)*(hi-n)/span;
  chart.scale = scale;
  const ctx = base.getContext("2d");
  ctx.scale(scale,scale);
  ctx.font = "11px monospace";
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  ctx.fillStyle = "#506975";
  for (const n of [hi,(lo+hi)/2,lo]) {
    const y = chart.y(n);
    ctx.fillText(format(n),48,y,46);
    ctx.strokeStyle="#dae5e8";
    ctx.beginPath();ctx.moveTo(56,y);ctx.lineTo(width-8,y);ctx.stroke();
  }
  ctx.beginPath();
  values.forEach((v,j) => ctx.lineTo(chart.x(j),chart.y(v)));
  ctx.lineWidth=1.7;ctx.strokeStyle=color;ctx.stroke();
  drawCursor(chart);
}
function drawCursor(chart) {
  const {values,unit,canvas,base,color,scale} = chart;
  chart.value.textContent = format(values[current])+" "+unit;
  const ctx=canvas.getContext("2d");
  ctx.clearRect(0,0,canvas.width,canvas.height);
  ctx.drawImage(base,0,0);
  ctx.save();
  ctx.scale(scale,scale);
  const x=chart.x(current);
  ctx.beginPath();ctx.moveTo(x,4);ctx.lineTo(x,canvas.clientHeight-4);
  ctx.strokeStyle="#728d96";ctx.stroke();
  ctx.fillStyle=color;
  ctx.beginPath();ctx.arc(x,chart.y(values[current]),4,0,2*Math.PI);ctx.fill();
  ctx.restore();
}
function translate() {
  document.documentElement.lang = lang ? "en" : "zh-CN";
  document.querySelectorAll("[data-t]").forEach(el => {el.textContent=t(labels[el.dataset.t]);});
  set("lang",choose("English","简体中文"));
  set("title",t(titles[caseIndex] || ["局部表决回放","Local ballot replay"]));
  document.title = $("title").textContent + " · OpenTriplexFCS";
  set("last",choose("末帧 ","Last ")+"#"+last+" · "+status);
  $("last").className = result ? "alert" : "";
  const meaning = [
    ["时域结束，不能据此判定安全。","Horizon reached. Safety remains unproven."],
    ["已穿越假设地面，不能判为安全着陆。","Assumed plane crossed. Safe landing is unproven."],
    ["积分不可用，显示最后有效状态。","Integration unavailable. Last valid state shown."]
  ];
  set("meaning",t(meaning[result]));
  $("clock").title = choose("当前机体样本时刻，首帧结束于 0.005 s","Motion sample time. Frame 0 ends at 0.005 s.");
  $("prev").setAttribute("aria-label",choose("上一帧","Previous frame"));
  $("next").setAttribute("aria-label",choose("下一帧","Next frame"));
  $("slider").setAttribute("aria-label",choose("定位帧","Seek frame"));
  charts.forEach(c => {
    c.name.textContent=t(c.label);
    c.canvas.setAttribute("aria-label",t(c.label)+" · "+c.unit);
  });
  navigation();
  update();
}
$("frame").max = $("slider").max = last;
set("of","/ "+last);
set("end",String(last));
$("frame").onchange = e => go(e.target.valueAsNumber);
$("slider").oninput = e => go(e.target.valueAsNumber);
$("prev").onclick = () => go(current-1);
$("next").onclick = () => go(current+1);
$("last").onclick = () => go(last,true);
$("lang").onclick = () => { lang = 1-lang;translate(); };
function redraw() {
  charts.forEach(background);
  checks.forEach(buildTrack);
}
window.addEventListener("resize", redraw);
window.addEventListener("pageshow", redraw);
selectIssue();
charts.forEach(background);
translate();
})();
