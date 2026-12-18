// SPDX-License-Identifier: GPL-3.0-or-later
(() => {
"use strict";
// Only the fixed catalog and finite numeric projections are inserted.
const runs = /*SERIES*/[];
const names = /*NAMES*/[];
const $ = id => document.getElementById(id);
const set = (id, value) => { $(id).textContent = value; };
const make = (tag, parent, value) => {
  const node = document.createElement(tag);
  if (value !== undefined) node.textContent = value;
  return parent.appendChild(node);
};
function button(parent, text, action) {
  const b = make("button", parent, text);
  b.type = "button";
  b.onclick = action;
  return b;
}
const modes = ["cut","loss","feed"];
const request = /^#(zh-CN|en)(?:\/(cut|loss|feed)(?:\/(\d{1,5}))?)?$/.exec(location.hash);
let en = Boolean(request && request[1] === "en");
let mode = request && request[2] ? modes.indexOf(request[2]) : 0;
let frame = request && request[3] ? Number(request[3]) : (mode ? 1043 : 203);
let difference = false;
const t = (zh,english) => en ? english : zh;
const label = i => [
  t("恰好赶上","On time"),t("晚到 1 µs","1 µs late"),t("连续两帧复核","Two clean frames"),
  t("复核中重启","Restart"),t("三路共同偏差","Shared bias")
][i];
const short = i => names[i].startsWith("loss-latched") ?
  t("3.5 ms 锁存","3.5 ms latch") : t("整帧用新指令","Full frame");
const pair = () => mode === 1 ? [5,6] : [7,8];
const mask = bits => [0,1,2].filter(i => (1<<i)&bits).map(i => "P"+(i+1)).join(" ") || "—";
const sum = (series,k) => series.reduce((acc,r) => acc+Number(Boolean(r[k])),0);
const first = (series,k) => series.findIndex(r => r[k]);
const status = r => r[6] ? t("重启","Boot") : r[7] ? t("恢复","Join") :
  r[3] ? t("保持","Hold") : t("全票","3/3");
function table(target, cols) {
  target.replaceChildren();
  const node = make("table",target);
  const head = make("tr",make("thead",node));
  for (const text of cols) make("th",head,text).scope = "col";
  const body = make("tbody",node);
  return (i,k,values,warnings=[]) => {
    const tr = make("tr",body);
    const link = make("a",make("td",tr),(i < 5 ? label(i) : short(i))+" ↗");
    link.href = names[i]+".html#"+t("zh-CN","en")+"/"+k;
    for (const [n,value] of values.entries()) {
      const td = make("td",tr,value);
      td.dataset.label = cols[n+1];
      if (warnings.includes(n)) td.className = "warn";
    }
  };
}
function raster() {
  $("grid").replaceChildren();
  for (let i=-1;i<5;i++) {
    const row = make("div",$("grid"));
    row.className = "track";
    make("strong",row,i<0 ? t("4 号站 · 帧号","Station 4 · frame") : label(i));
    for(let k=198;k<=206;k++) {
      if (i<0) { make("small",row,""+k); continue; }
      const data = runs[i][k];
      const b = button(row,status(data),() => go(k));
      b.className = data[6] ? "reboot" : data[7] ? "join" : data[3] ? "hold" : "";
      b.dataset.k = k;
      b.setAttribute("aria-label",label(i)+" · "+k+" · "+status(data));
    }
  }
}
function station() {
  for (const b of $("grid").querySelectorAll("button"))
    b.setAttribute("aria-current",String(+b.dataset.k === frame));
  const header = [t("试验","Run"),t("收到","Seen"),t("可参投","Eligible"),t("票组","Votes"),
    t("保持帧数","Hold length"),t("在途","In transit"),t("拒绝旧包","Old rejects"),
    t("请求 N","Request N"),t("实际 N","Actual N"),t("提案误差 m","Error m")];
  const row = table($("detail"),header);
  for(let i=0;i<5;i++){
    const r = runs[i][frame];
    row(i,frame,[mask(r[0]),mask(r[1]),mask(r[2]),r[3],r[4],r[5],r[9].toFixed(3),
                 r[10].toFixed(3),r[8].toFixed(4)],[r[3]?3:-1,r[5]?5:-1,r[8]>.09?8:-1]);
  }
  set("reading",frame < 200 ? t("此时五组都收到三路提案。选第 200 帧查看截止时间。","All five runs have three sources. Select frame 200 to inspect the cutoff.") :
    frame===200 ? t("P1 和 P2 的 B 路副本被切断。A 路在 3,400 µs 到达就能赶上，3,401 µs 到达只能留待下一帧。接收钟慢 1 µs，单看包龄仍在限内。",
      "The B copies from P1 and P2 are cut. The A copies at 3,400 µs make the cutoff. At 3,401 µs they wait. The receiver clock is 1 µs slow, so age alone would still pass.") :
    frame===201 ? t("晚到组已收到本帧的三份提案，同时拒绝两份上一帧旧包。原单帧复核因此失败。新策略只观察这一帧，旧包始终没有投票权。",
      "All three current proposals arrive. Two old copies are rejected. This cancels the one-frame check. The longer policy observes the fresh trio without counting the old copies.") :
    frame===202 ? t("连续复核进入第一帧。重启组的 P2 代次变化，结束本次尝试。",
      "The first clean check starts. In the restart run P2 has a new generation, so recovery is cancelled.") :
    t("从第 203 帧起，两组恢复了三票。最后一组有共同偏差，仍能通过复核。原单帧策略和重启组则持续保持至第 224 帧。",
      "From frame 203 two runs regain all three votes. One still has a shared error. The original one-frame policy and the restart run hold through frame 224."));
  set("legend",t("在途为全网在帧内截止时尚未处理的副本数。请求取 4 号站锁存值，实际推力取帧末。误差取本帧所有已发提案下向位置误差的绝对最大值。点试验名看十端详情。",
    "In transit counts pending copies across the network at cutoff. Thrust shows the station 4 latched request and end-of-frame response. Error is the largest absolute down-position error among sent proposals. Open a run to see all receivers."));
}
function ground(series) {
  const k = series.length-1, a=series[k-1], b=series[k];
  const f = (a[0]+.75)/(a[0]-b[0]);
  return [(k+f)*.005,a[1]+f*(b[1]-a[1])];
}
function chart(id,index) {
  const canvas=$(id), scale=Math.min(3,window.devicePixelRatio||1);
  const w=Math.max(120,canvas.clientWidth), h=Math.max(100,canvas.clientHeight);
  canvas.width=Math.round(w*scale);canvas.height=Math.round(h*scale);
  const pen=canvas.getContext("2d");
  pen.scale(scale,scale);
  const ids=pair(), lo=970, hi=+$("scrub").max;
  const curves=ids.map(i=>runs[i].map(row=>row[index]));
  const shared=Math.min(...curves.map(c=>c.length));
  const lines=difference ? [curves[1].slice(0,shared).map((v,k)=>1000*(v-curves[0][k]))] : curves;
  const values=lines.flatMap(line=>line.slice(lo));
  const low=Math.min(difference ? 0 : -.75,...values),high=Math.max(0,...values);
  const x=k=>43+(w-58)*(k-lo)/(hi-lo);
  const y=v=>10+(h-36)*(high-v)/(high-low);
  pen.font="11px monospace";pen.textAlign="right";pen.textBaseline="middle";
  pen.fillStyle="#4a6470";pen.strokeStyle="#d9e3e4";
  for(const v of [low,(low+high)/2,high]){
    pen.fillText(v.toFixed(2),37,y(v));pen.beginPath();pen.moveTo(43,y(v));pen.lineTo(w-15,y(v));pen.stroke();
  }
  pen.textAlign="center";
  for(const k of [1000,1150,1300,1450]) pen.fillText("#"+k,x(k),h-8);
  pen.beginPath();pen.moveTo(x(frame),6);pen.lineTo(x(frame),h-22);pen.strokeStyle="#234754";pen.stroke();
  lines.forEach((series,j)=>{
    pen.strokeStyle=pen.fillStyle=j ? "#b35811":"#007c70";
    pen.setLineDash(j?[6,4]:[]);pen.lineWidth=1.8;pen.beginPath();
    for(let k=lo;k<series.length;k++)pen.lineTo(x(k),y(series[k]));
    pen.stroke();pen.setLineDash([]);
    if(frame < series.length) {
      pen.beginPath();pen.arc(x(frame),y(series[frame]),j?3:5,0,2*Math.PI);pen.fill();
    }
  });
  canvas.onclick=e=>go(lo+(hi-lo)*(e.clientX-canvas.getBoundingClientRect().left-43)/(w-58));
}
function descent(){
  const [a,b]=pair();
  const delta = j => frame < Math.min(runs[a].length,runs[b].length)
    ? "  "+(1000*(runs[b][frame][j]-runs[a][frame][j])).toFixed(3) : "  —";
  set("capH",difference ? t("高度差","Height difference")+delta(0)+" mm" : t("高度 · m","Height · m"));
  set("capV",difference ? t("下沉速度差","Down speed difference")+delta(1)+" mm/s" :
      t("向下速度 · m/s","Down speed · m/s"));
  $("h").setAttribute("aria-label",$("capH").textContent);$("v").setAttribute("aria-label",$("capV").textContent);
  chart("h",0);chart("v",1);
  const row=table($("detail"),[t("时序","Timing"),t("高度 m","Height m"),t("下沉 m/s","Down m/s"),
    t("请求 N","Request N"),t("实际 N","Actual N"),t("有保持","Any hold"),t("分配超阈","Residual high"),t("近边界","Near bound")]);
  const yes=b=>b?t("是","Yes"):t("否","No");
  for(const i of pair()){
    const r=runs[i][frame];
    if(!r){row(i,runs[i].length-1,Array(7).fill("—"));continue;}
    row(i,frame,[r[0].toFixed(5),r[1].toFixed(5),r[2].toFixed(2),r[3].toFixed(2),
                 ...r.slice(4).map(yes)],r.slice(4).map((b,j)=>b?j+4:-1));
  }
  set("reading",t("第 1,000 帧起，0 号站目标推力归零，实际推力滞后衰减。锁存模型在每帧前 3.5 ms 执行上次请求，后 1.5 ms 执行新请求。物理失站从帧首先行生效。",
    "From frame 1,000 the station 0 thrust target is zero. Actual thrust decays with lag. In the latched run the old request lasts 3.5 ms, the new one 1.5 ms. The physical loss acts from the start of the frame."));
  set("legend",t("推力只看 0 号站。后三列按全部端点、已发提案和全部推进站分别统计。虚线与实线可能重合。先穿越的轨迹到终点即停止，后续格子留空。",
    "Thrust refers to station 0. The flags cover all receivers, sent proposals and stations respectively. Lines can overlap. A dash after a crossing means the run already ended."));
}
function outcome(){
  const box=$("outcome");
  box.replaceChildren();
  if(!mode){
    make("h2",box,t("恢复投票后，谁来验证高度？","Who verifies height after votes return?"));
    make("p",box,t("前四组的导航没有注入高度偏差。最后一组从第 201 帧开始给全部通道增加 0.1 m 下向偏差。提案彼此一致，4 号站仍在第 203 帧恢复。这组反例说明，票数无法独立证明测量正确。",
       "Only the last run injects a 0.1 m down-position error on all lanes from frame 201. Their proposals still agree and station 4 recovers at frame 203. A quorum cannot independently verify the measurement."));
    return;
  }
  make("h2",box,t("穿越假设平面 · 端点线性插值","Crossing the assumed plane · linear interpolation"));
  const target=make("div",box);
  const row=table(target,[t("时序","Timing"),t("穿越时刻 s","Time s"),t("穿越下沉 m/s","Down m/s"),
    t("保持帧数","Held frames"),t("首次分配超阈","First high residual"),t("首次近边界","First near bound")]);
  for(const i of pair()){
    const series=runs[i];
    row(i,series.length-1,[...ground(series).map(x=>x.toFixed(6)),sum(series,4),"#"+first(series,5),"#"+first(series,6)]);
  }
}
function go(value){
  const low=+$("scrub").min, high=+$("scrub").max;
  frame=Math.max(low,Math.min(high,Math.round(Number.isFinite(value)?value:frame)));
  $("frame").value=$("scrub").value=frame;
  $("prev").disabled=frame===low;$("next").disabled=frame===high;
  set("clock",t("帧末 ","End ")+((frame+1)/200).toFixed(3)+" s");
  set("at",t("第 "+frame+" 帧","Frame "+frame)+" · "+(mode?t("0 号站失效","Station 0 loss"):t("4 号站","Station 4")));
  for(const b of $("stops").children)b.setAttribute("aria-pressed",String(+b.dataset.k===frame));
  if(mode)descent();else station();
}
function show(){
  document.documentElement.lang=t("zh-CN","en");
  set("lang",t("English","简体中文"));
  set("home",t("← 实验室","← Lab"));
  $("home").href=t("index.html","english.html");
  $("modes").replaceChildren();
  [t("01 报文与表决","01 Votes"),t("02 失站","02 Station loss"),t("03 失站与前馈","03 With feedforward")].forEach((name,i)=>{
    const b=button($("modes"),name,()=>{ mode=i;frame=mode?1043:203;show(); });
    b.setAttribute("aria-pressed",String(i===mode));
  });
  set("title",mode?t("锁存时刻怎样改变下沉轨迹？","How does latching change the descent?"):
                   t("两份报文晚到 1 微秒","Two copies arrive 1 µs late"));
  document.title=$("title").textContent+" · OpenTriplexFCS";
  set("lede",mode?t("同一条爬升航迹，第 5 秒失去 0 号站。比较第 970 帧起的机体响应。","Same climb. Station 0 fails at 5 seconds. Compare motion from frame 970."):
    t("第 200 帧，4 号站在 3,400 µs 锁存。点选表格中的任一格，跟踪五组试验中同一帧的表决和推力。",
      "At frame 200, station 4 latches at 3,400 µs. Select a cell to compare the votes and thrust across five runs."));
  set("frameLabel",t("帧","Frame"));
  $("prev").setAttribute("aria-label",t("上一帧","Previous frame"));
  $("next").setAttribute("aria-label",t("下一帧","Next frame"));
  $("scrub").setAttribute("aria-label",t("定位帧","Seek frame"));
  $("scrub").min=$("frame").min=mode?970:0;
  $("scrub").max=$("frame").max=mode?Math.max(...pair().map(i=>runs[i].length))-1:224;
  $("grid").hidden=Boolean(mode);$("plots").hidden=!mode;
  $("stops").replaceChildren();
  const stops=mode?[1000,1039,1043,1442,+$("scrub").max]:[199,200,201,202,203,224];
  for(const k of stops)button($("stops"),"#"+k,()=>go(k)).dataset.k=k;
  if(mode){
    set("whole",difference ? t("锁存减整帧 · 仅共同区间","Latched minus full frame · shared samples") : short(5));
    set("split",short(6));$("split").hidden=difference;
    set("delta",difference ? t("显示两条轨迹","Show both runs") : t("放大差值","Plot differences"));
    $("delta").setAttribute("aria-pressed",String(difference));
  }else raster();
  set("limit",mode?t("只用仿真。锁存试验还改变了积分分段。每 5 ms 采样可能漏过帧内越界，穿越 −0.75 m 平面不代表着陆。无地效、接触和冲击模型。",
    "Simulation only. Latching also changes numerical subdivision. The 5 ms samples can miss excursions. Crossing −0.75 m is not landing. There is no ground effect, contact or impact model."):
    t("仅限软件仿真。锁存使用统一的合成物理时刻，未测量真实硬件时限。两帧复核默认关闭。", "Software simulation only. Cutoffs share a synthetic physical clock. Hardware timing is unmeasured. The two-clean policy is off by default."));
  outcome();go(frame);
}
$("prev").onclick=()=>go(frame-1);$("next").onclick=()=>go(frame+1);
$("frame").onchange=e=>go(e.target.valueAsNumber);$("scrub").oninput=e=>go(e.target.valueAsNumber);
$("lang").onclick=()=>{en=!en;show();};
$("delta").onclick=()=>{difference=!difference;show();};
window.addEventListener("resize",()=>{if(mode){chart("h",0);chart("v",1);}});
show();
})();
