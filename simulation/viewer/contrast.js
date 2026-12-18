// SPDX-License-Identifier: GPL-3.0-or-later
(() => {
"use strict";
const names = /*NAMES*/[];
const cases = /*SERIES*/[];
const $ = id => document.getElementById(id);
const add = (parent, tag) => parent.appendChild(document.createElement(tag));
const set = (id, text) => { $(id).textContent = text; };
const colors = ["#006d67","#9a430e"];
const titles = [
  ["同步渐变 · 100 ms","Gradual drift · 100 ms"],
  ["同步渐变 · 双窗","Gradual drift · Both windows"],
  ["主估计漂移 · 垂速比较","Primary drift · Rate comparison"],
  ["主估计漂移 · 双窗","Primary drift · Both windows"],
  ["参考漂移 · 位置检查","Reference drift · Position check"],
  ["参考漂移 · 双窗","Reference drift · Both windows"],
  ["切换后 P2 丢样","P2 sample lost after switch"],
  ["无故障对照","Undisturbed control"],
  ["辅助垂速慢漂移","Slow reference drift"],
  ["主辅垂速同时突变","Both rates jump together"],
  ["主估计漂移 · 位置检查","Primary drift · Position check"],
  ["参考漂移 · 垂速比较","Reference drift · Rate comparison"],
  ["辅助参考分段漂移","Stepped drift in the reference"],
  ["主故障恢复后辅助源漂移","Reference drift after a primary fault"]
];
const pairs = [
  [0,1,282,["同步渐变能被发现吗？","Can the monitor see gradual drift?"],
    ["从第 200 帧起，两种垂速每隔 20 帧同时增加 10 mm/s，共八次。较长的窗口发现了短窗漏掉的变化。撤销参考后，两组仍使用同一错误主估计。",
     "Both rates gain 10 mm/s together every 20 frames from frame 200, eight times. The longer window detects the drift. With the reference vetoed, both cases still use the same faulty primary."]],
  [2,3,219,["哪一组误弃了健康参考？","Which run rejected a healthy reference?"],
    ["两组主估计的垂速都增加了 80 mm/s。仅靠两种垂速的差值无法判定谁出错。B 用惯性核对结果，在第 219 帧同时替代位置和垂速。",
     "Both primary estimates add 80 mm/s. A difference between rates cannot identify which one is faulty. In B the inertial check supports replacing both position and rate at frame 219."]],
  [4,5,362,["辅助参考也会错吗？","Can the reference itself be wrong?"],
    ["辅助位置和垂速同时漂移。A 的三个通道最终都使用了错误参考。B 在第 202 帧撤销参考。注意位置估计更差时，爬升跟踪误差也可能更小。",
     "Both reference measurements drift. All three lanes in A eventually use the faulty reference. B rejects it at frame 202. Worse position estimation can coincide with a smaller climb tracking error."]],
  [3,6,320,["一次惯导漏读改变了什么？","What changes after one missed sample?"],
    ["第 320 帧，B 的 P2 漏读一次惯导。第 340 帧重新参投，却仍无法使用参考。第 691 帧，十个接收端再次排除 P2。可在完整回放核对票组。",
     "P2 in B misses an IMU read at frame 320. It rejoins the vote at 340 without the reference. At frame 691 all ten receivers exclude P2 again. Inspect their ballots in the full replay."]],
  [7,8,530,["更慢的偏差能通过核对吗？","Can a slower bias pass the checks?"],
    ["B 的辅助垂速增加 40 mm/s，辅助位置按相同速度漂移。它通过惯性和垂速核对，三个通道到第 530 帧都已转用错误的辅助位置。",
     "B adds 40 mm/s to the auxiliary rate and drifts its position at that speed. The rate and inertial checks allow it. By frame 530 all lanes use the wrong reference position."]],
  [7,9,202,["主辅同时出错会怎样？","What if both sources fail together?"],
    ["B 的主辅垂速同时增加 80 mm/s。两条速度都与惯性读数不符。监视器拒绝了辅助参考，主估计仍带有偏差。对照无故障的 A。",
     "Both rates in B gain 80 mm/s. Both disagree with inertial measurements. The reference is vetoed while the primary remains biased. Compare with the clean control A."]],
  [10,3,362,["替代位置够不够？","Is position substitution sufficient?"],
    ["两组均遇到主估计漂移。A 只换位置，B 同时换位置与垂速。估计误差和机体跟踪误差是两个指标。",
     "Both runs encounter a drifting primary. A replaces position only. B replaces position and rate. Compare the error in the estimate with the aircraft tracking error."]],
  [11,5,202,["提前撤销参考会改变高度吗？","Does an earlier veto change height?"],
    ["同一辅助参考故障下，A 在第 219 帧撤销参考，B 在第 202 帧撤销。两者都没有实际采用错误参考，报警时间之差没有改变高度。",
     "For the same reference fault, A vetoes the reference at frame 219 and B at 202. Neither uses the faulty reference. Height is unchanged by the difference in detection times."]],
  [12,13,289,["上一次的替代许可何时结束？","When does a previous substitution end?"],
    ["B 的主估计在第 200–249 帧漂移，第 219 帧开始替代。回看第 288 和 289 帧。两组辅助源随后以相同方式漂移，第 629 帧都被否决。拖动到第 2999 帧比较最终高度。",
     "Only B has primary drift at frames 200–249. Substitution starts at 219. Compare frames 288 and 289. Both references later drift in the same way and are vetoed at 629. Compare final height at frame 2999."]]
];
const requested = /^#(en|zh-CN)(?:\/(\d{1,2})(?:\/(\d{1,5}))?)?$/.exec(location.hash);
let language = requested && requested[1] === "en" ? 1 : 0;
const initial = requested ? Number(requested[2])-1 : -1;
let selected = initial >= 0 && initial < pairs.length ? initial : 0;
let frame = selected === initial && requested[3] !== undefined ?
  Number(requested[3]) : pairs[selected][2];
const last = () => series(0).length - 1;
const tr = (zh,en) => language ? en : zh;
const lanes = bits => [1,2,3].filter(i => bits & (1<<(i-1))).map(i=>"P"+i).join(" ") || "—";
const fixed = n => Math.abs(n) < .0005 ? "0.000" : n.toFixed(3);
const mm = v => fixed(1000*v)+" mm";
const fields = [
  [1,"发出提案","Proposals sent"], [2,"主垂速与惯性不符","Primary rate mismatch"],
  [3,"辅助垂速与惯性不符","Doppler rate mismatch"], [4,"采用参考位置","Reference position used"],
  [5,"同时替代垂速","Reference rate also used"], [6,"参考不可用","Reference unavailable"],
  [8,"主估计最大位置误差","Peak primary position error"],[9,"提案最大位置误差","Peak sent position error"],
  [0,"实际相对高度","Relative height"],[10,"实际高度减目标高度","Actual minus target"]
];
const panels = [0,1].map(i=>{
  const root=add($("panels"),"article");
  const top=add(root,"div");
  const h=add(top,"h2"), link=add(top,"a");
  const dl=add(root,"dl");
  const labels=fields.map(([key])=>({key,term:add(dl,"dt"),value:add(dl,"dd")}));
  return {h,link,labels};
});
const graphs = [[9,"已发提案最大位置误差","Peak sent position error"],
                [10,"实际高度减目标高度","Actual minus target height"]].map(([key,zh,en])=>{
  const f=add($("figures"),"figure"), title=add(f,"figcaption");
  const label=add(title,"span"), readouts=[add(title,"b"),add(title,"b")];
  const canvas=add(f,"canvas"), buffer=document.createElement("canvas");
  canvas.onclick=e=>seek(Math.round((e.clientX-canvas.getBoundingClientRect().left-43)/(canvas.clientWidth-58)*last()));
  return {key,zh,en,label,readouts,canvas,buffer};
});
const series = i => cases[pairs[selected][i]];
function draw(g){
  const w = Math.max(96,g.canvas.clientWidth), h = Math.max(50,g.canvas.clientHeight);
  const scale = Math.min(window.devicePixelRatio || 1, 3);
  g.canvas.width = g.buffer.width = Math.round(w*scale);
  g.canvas.height = g.buffer.height = Math.round(h*scale);
  g.scale = scale;
  g.points = [0,1].map(i=>series(i).map(row=>row[g.key]*1000));
  const values = g.points.flat();
  const lo=Math.min(0,Math.floor(Math.min(...values)/20))*20;
  const hi=Math.max(1,Math.ceil(Math.max(...values)/20))*20;
  g.x=k=>43+(w-58)*k/last();
  g.y=v=>13+(h-41)*(hi-v)/(hi-lo);
  const ctx=g.buffer.getContext("2d");
  ctx.scale(scale,scale);
  ctx.font="11px monospace";
  ctx.fillStyle="#4d6473";
  ctx.textAlign="right";
  const drawn = [];
  for(const v of new Set([0,lo,hi,(lo+hi)/2])){
    const y=g.y(v);
    if(drawn.some(prior=>Math.abs(y-prior)<14))continue;
    drawn.push(y);
    ctx.strokeStyle=v===0?"#97acb6":"#d8e2e5";
    ctx.beginPath();ctx.moveTo(43,y);ctx.lineTo(w-15,y);ctx.stroke();
    ctx.fillText(String(v),37,y+4);
  }
  ctx.textAlign="center";
  const ticks = w < 380 ? 3 : 5;
  for(let i=0;i<=ticks;i++){
    const k=Math.min(last(),Math.round((last()+1)*i/ticks));
    ctx.fillText(String(k),g.x(k),h-7);
  }
  for(const i of [0,1]){
    ctx.strokeStyle=colors[i];ctx.lineWidth=i?2:2.3;
    ctx.setLineDash(i?[6,4]:[]);
    ctx.beginPath();g.points[i].forEach((v,k)=>ctx.lineTo(g.x(k),g.y(v)));ctx.stroke();
  }
}
function cursor(g){
  const ctx=g.canvas.getContext("2d");
  ctx.clearRect(0,0,g.canvas.width,g.canvas.height);
  ctx.drawImage(g.buffer,0,0);
  ctx.save();ctx.scale(g.scale,g.scale);
  ctx.strokeStyle="#314957";
  const x=g.x(frame);
  ctx.beginPath();ctx.moveTo(x,4);ctx.lineTo(x,g.canvas.clientHeight-24);ctx.stroke();
  for(const i of [0,1]){
    const value=g.points[i][frame];
    g.readouts[i].textContent=(i?"B ":"A ")+value.toFixed(2);
    ctx.fillStyle=colors[i];ctx.beginPath();ctx.arc(x,g.y(value),i?3:5,0,Math.PI*2);ctx.fill();
  }
  ctx.restore();
}
function seek(k){
  if(!Number.isFinite(k))k=frame;
  frame=Math.min(last(),Math.max(0,Math.round(k)));
  $("seek").value=$("frame").value=frame;
  $("previous").disabled=frame===0;
  $("next").disabled=frame===last();
  set("timing",((frame+1)*.005).toFixed(3)+" s");
  for (const [i,panel] of panels.entries()){
    panel.link.href=names[pairs[selected][i]]+".html"+tr("#zh-CN/","#en/")+frame;
    const row=series(i)[frame];
    for(const {key,value} of panel.labels){
      value.textContent = key===0 ? fixed(row[key])+" m" : key>=8 ? mm(row[key]) : lanes(row[key]);
      value.classList.toggle("flag", key>1 && key<7 && row[key]!==0);
    }
  }
  graphs.forEach(cursor);
}
function refresh(){
  const pair=pairs[selected];
  $("seek").max=$("frame").max=last();
  document.documentElement.lang=language?"en":"zh-CN";
  set("lang",tr("English","简体中文"));
  set("home",tr("实验目录","Lab index"));
  $("home").href=tr("index.html","english.html");
  set("experiment",tr("对照试验","Comparison"));
  $("pair").replaceChildren();
  pairs.forEach((p,i)=>{const o=add($("pair"),"option");o.value=i;o.textContent=(i+1)+" · "+p[3][language];});
  $("pair").value=selected;
  set("kicker",tr("三余度飞控  /  导航对照  /  合成仿真","TRIPLEX CONTROL  /  VERTICAL NAVIGATION  /  SIMULATION"));
  set("heading",pair[3][language]);
  document.title=pair[3][language]+" · OpenTriplexFCS";
  set("lesson",pair[4][language]);
  set("frameLabel",tr("帧","Frame"));
  $("previous").setAttribute("aria-label",tr("上一帧","Previous frame"));
  $("next").setAttribute("aria-label",tr("下一帧","Next frame"));
  $("seek").setAttribute("aria-label",tr("同时定位两组","Seek both runs"));
  set("focus",tr("关键帧 ","Focus ")+"#"+pair[2]);
  for(const [i,p] of panels.entries()){
    p.h.textContent=(i?"B  ·  ":"A  ·  ")+titles[pair[i]][language];
    p.link.textContent=tr("完整回放","Full replay");
    p.labels.forEach(({term},j)=>term.textContent=fields[j][1+language]);
  }
  set("plotTitle",tr("逐帧对照 · 毫米","Frame comparison · mm"));
  const delta=series(0).reduce((n,r,k)=>Math.max(n,Math.abs(r[0]-series(1)[k][0])),0);
  set("difference",tr("全程两组实际高度最大差值 ","Peak height difference between runs ")+
      (delta===0?tr("0 mm · 逐帧相同","0 mm · Identical at every frame"):mm(delta)));
  set("interpret",tr("横轴为帧号，每帧 5 ms。A 为实线，B 为虚线。点击任一曲线同步查看两组。位置误差是帧初各通道绝对误差的最大值，实际高度和跟踪误差取帧末。",
      "Horizontal axis in 5 ms frames. Solid A, dashed B. Select either plot to seek both runs. Position errors are absolute peaks across lanes at interval start. Height and tracking error refer to interval end."));
  set("scope",tr("仅供仿真研究。P1、P2、P3 表示通道。两条轨迹都来自同一合成模型，不能证明传感器独立、故障恢复或适航。",
      "Simulation research only. P1, P2 and P3 are lanes. The runs share one synthetic model. These results establish neither independence nor fault recovery or airworthiness."));
  graphs.forEach(g=>{g.label.textContent=tr(g.zh,g.en);g.canvas.setAttribute("aria-label",g.label.textContent);draw(g);});
  seek(frame);
}
$("lang").onclick=()=>{language=1-language;refresh();};
$("pair").onchange=e=>{selected=Number(e.target.value);frame=pairs[selected][2];refresh();};
$("frame").onchange=e=>seek(e.target.valueAsNumber);
$("seek").oninput=e=>seek(e.target.valueAsNumber);
$("focus").onclick=()=>seek(pairs[selected][2]);
$("previous").onclick=()=>seek(frame-1);
$("next").onclick=()=>seek(frame+1);
for(const event of ["resize","pageshow"])
  window.addEventListener(event,()=>{graphs.forEach(draw);graphs.forEach(cursor);});
refresh();
})();
