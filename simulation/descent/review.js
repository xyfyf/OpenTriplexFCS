// SPDX-License-Identifier: GPL-3.0-or-later
"use strict";
const [lead, pairs, cases, samples] = /*STUDY*/[];
const $ = id => document.getElementById(id);
const byName = new Map(cases.map(row => [row[0], row]));
const color = ["#006e68", "#af480e"];
const marks = ["A", "B"];
let zh = document.documentElement.lang !== "en";
let pair = 0, station = 0, offset = 3, zoom = false, page = 0;
const t = (a,b) => zh ? a : b;
const fixed = (x,d=3) => x == null ? "—" : x.toFixed(d);
const plus = x => x > 0 ? "+"+x : String(x);
const label = (id, z, e) => $(id).textContent = t(z,e);
function node(tag, value, cls) {
  const el = document.createElement(tag);
  if (value != null) el.textContent = value;
  if (cls) el.className = cls;
  return el;
}
function options(id, values) {
  const el = $(id), old = el.value;
  el.replaceChildren(...values.map(([key,label]) => new Option(label,key)));
  if (values.some(([key]) => String(key) === old)) el.value = old;
}
function accessible(id, z, e) {
  $(id).setAttribute("aria-label", t(z,e));
  $(id).title = t(z,e);
}
function button(text, action) {
  const b = node("button",text);
  b.type = "button"; b.onclick = action;
  return b;
}
function titles() {
  return [
    t("失站后主动下降","Active descent after loss"),
    t("仅隔离会发生什么","Isolation alone"),
    t("直接分配与通道限幅","Direct allocation vs lane limits"),
    t("接收端换源跳变","Step on a source change"),
    t("限幅与混合命令","Limiting and mixed commands"),
    t("短时失站与确认长度","Short loss and persistence"),
    t("三帧与六帧失站","Three vs six frames of loss"),
    t("五帧与六帧失站","Five vs six frames of loss"),
    t("重启后误锁","False latch after restart"),
    t("三路 IMU 同时丢帧","One missing IMU frame on all lanes"),
    t("推力回读噪声","Thrust readback noise"),
    t("推进器慢响应","Slow thrust response"),
    t("高度偏差与辅助源中断","Height bias and tracker outage"),
    t("外推到期的相邻两帧","Last valid anchor vs expiry"),
    t("确认前的高度约束","Height constraint before confirmation"),
    t("左右外侧站镜像","Opposite outer stations"),
    t("倾转时失站","Loss during conversion"),
    t("帧内锁存时点","In-frame command latching")
  ];
}
function explain() {
  return [
    t("第 1000 帧失去 0 号站。比较基线与主动下降的垂速、横向速度和残差超限帧数。","Station 0 fails at frame 1000. Compare vertical and horizontal speeds and residual exceedances."),
    t("B 只把失站推力上限置零。观察穿越速度是否反而增加。","B only sets the failed station’s thrust ceiling to zero. Check whether the crossing speed increases."),
    t("B 按上一份本通道提案限制其余站。观察请求峰值与真实推力的区别。","B limits the remaining stations against its own last publication. Compare the requested step with the modeled response."),
    t("查看相对帧 +5 的 5 号站。即使通道各自限幅，换源后仍可能超过每帧 800 N。","Inspect station 5 at +5. A source change can exceed 800 N per frame even when each lane respects its own limit."),
    t("B 的每个推进端按上次实际请求再次限幅。合成后的十端命令可能与三份提案都不同。","B limits against each receiver’s last request. The ten resulting commands may match no complete proposal."),
    t("同一段三帧失站。A 使用三帧确认与通道限幅，B 使用六帧确认与接收端限幅。两个参数均有变化。","The same three-frame loss. A uses three-frame confirmation and lane limits. B uses six-frame confirmation and endpoint limits. Both settings change."),
    t("两例都使用六帧确认。观察失站撤销后锁存是否解除。","Both require six frames. Check whether a confirmation clears after the disturbance ends."),
    t("回读扰动上限 50 N，推力时间常数 45 ms。相差一帧就可能改变锁存结果。","With 50 N readback noise and a 45 ms response, one more lost frame can change a latch."),
    t("通道 0 在相对帧 +10 重启。留意第二次确认是否指向健康的 3 号站。","Lane 0 restarts at +10. Check whether its next confirmation targets healthy station 3."),
    t("相对帧 +3 同时缺失惯性输入。比较严格连续与允许单帧间断时的保持和终止状态。","All lanes lose IMU input at +3. Compare strict continuity with a single-frame gap policy."),
    t("相同的有界扰动下，对比逐样本判据与带起始读数误差界的窗口判据。","Compare the per-sample and guarded-window tests under identical bounded disturbances."),
    t("时间常数 200 ms、回读扰动上限 50 N。比较窗口和累计响应判据对三路确认时刻的影响。","At 200 ms and 50 N, compare the lane confirmation times for guarded windows and integrated response."),
    t("主向下坐标偏差 +6 m，辅助高度消失。B 使用短期惯性外推约束下降目标，注意偏航和下沉速度的交换。","A +6 m down bias coincides with tracker loss. B bounds the target using short inertial propagation. Compare yaw against vertical speed."),
    t("辅助高度分别提前 93 和 94 帧消失。确认时一个锚点刚好可用，另一个刚刚过期。","The tracker stops 93 or 94 frames early. At confirmation the first anchor just qualifies and the second has expired."),
    t("慢响应、噪声、主高度偏差和辅助源中断并发。B 在确认之前也约束本地高度副本。","Lag, noise, primary bias and tracker loss coincide. B also bounds a local height copy before confirmation."),
    t("比较 0 号与 3 号站失效时滚转和偏航的方向。选择相同站号不会自动镜像。","Compare roll and yaw signs after a station 0 or 3 loss. The station selector keeps the same physical index."),
    t("B 在第 3800 帧失站，已超出低速识别范围。曲线按各自失站帧对齐，初始状态不同。","B loses a station at frame 3800, outside the low-speed detector. Traces align by loss onset but start from different states."),
    t("B 在每个 5 ms 周期的 3500 μs 处切换请求。观察对推进器响应与分配残差的影响。","B switches requests 3500 μs into each 5 ms period. Inspect thrust response and allocation residuals.")
  ][pair];
}
function language() {
  document.documentElement.lang = zh ? "zh-CN" : "en";
  document.title = "OpenTriplexFCS · "+t("失站下降对照","Station loss and descent");
  label("lang","English","简体中文");
  label("jump","试验矩阵","Test matrix");
  label("eyebrow","软件在环  /  六倾转  /  200 Hz","Software in the loop  /  Six tilting stations  /  200 Hz");
  label("title","失去推进站后，飞行器如何下降？","What happens after a propulsion station fails?");
  label("scope","三通道、十个接收端和一个六自由度机体。全部为合成试验，模型在穿越参考面时停止。","Three lanes, ten receivers and one six-degree-of-freedom body. Synthetic runs stop at a reference plane crossing.");
  label("choice","对照试验","Comparison");
  label("hint","穿越速度在向下坐标 +0.75 m 处线性插值。角度取全程绝对峰值，保持、混合与残差按帧计数。横线表示无有效数值。","Speeds are interpolated at +0.75 m down. Angles are absolute peaks over the full run. Holds, mixed commands and residual exceedances count frames. A dash means unavailable.");
  label("time","失站相对时间","Time from loss");
  label("stationLabel","推进站","Station");
  label("snapshot","当前帧","Frame details");
  label("axis","每格 5 ms · 帧号从 0 起算","5 ms per frame · zero-based index");
  label("guide","0、1、2 为通道编号。锁存显示各通道已发送提案中的失站判定。锚龄只显示通道 0 的有效值。曲线显示每帧结束时的机体状态，数值失败帧无新状态，终止后不延长。","Lane numbers start at 0. Latches come from transmitted proposals. Anchor age is available for lane 0 only when valid. State is sampled at step end. A failed step has no new state, and traces stop at their own endpoints.");
  label("matrixTitle","试验矩阵","Test matrix");
  label("reset","重置","Reset");
  label("note","带下划线的场景可跳到相关对照。越界、保持与残差可能在同一帧出现。数值终止包含一次未提交的尝试。","Underlined cases open a comparison. Limit, hold and residual counts can overlap. Numerical termination includes one uncommitted attempt.");
  label("footer","研究用途。没有接地、起落架、地效或乘员伤害模型。这些结果不能证明安全着陆、适航符合性或实机性能。","Research only. No contact, landing gear, ground effect or occupant injury model. These results cannot establish safe landing, airworthiness or aircraft performance.");
  accessible("back","上一组","Previous pair"); accessible("forth","下一组","Next pair");
  accessible("prev","上一帧","Previous frame"); accessible("next","下一帧","Next frame");
  accessible("prior","上一页","Previous page"); accessible("later","下一页","Next page");
  accessible("scrub","按相对帧查看","Inspect relative frame"); accessible("frame","相对帧","Relative frame");
  accessible("search","按场景编号查找","Search case ID");
  $("search").placeholder = $("search").title;
  accessible("family","试验类别","Family"); accessible("terminal","终止原因","Terminal");
  accessible("filter","事件筛选","Event filter");
  options("pair",titles().map((s,i)=>[i,String(i+1).padStart(2,"0")+"  ·  "+s]));
  $("pair").value = pair;
  options("station",Array.from({length:6},(_,i)=>[i,"S"+i]));
  $("station").value = station;
  options("family",[["",t("全部类别","All families")], ...[...new Set(cases.map(r=>r[1]))].map(f=>[f,f])]);
  options("terminal",[["",t("全部终点","All results")], ...["GROUND","NUMERIC","HORIZON"].map(f=>[f,f])]);
  options("filter",[["",t("所有事件","All events")],["12",t("包线越界","Limit exceeded")],
    ["13",t("接收端保持","Receiver hold")],["14",t("混合命令","Mixed command")],
    ["15",t("分配残差超限","Residual exceeded")],["19",t("换源超步长","Step on switch")],
    ["wrong",t("误锁健康站","Wrong station")],["late",t("确认帧不一致","Unequal confirmation")]]);
  display(); matrix();
}
function group(parent, title, value, bad=false) {
  const wrap = node("div");
  wrap.append(node("dt",title),node("dd",value,bad?"bad":""));
  parent.append(wrap);
}
function header(r,i,title) {
  const box = node("article",null,"case"+(i?" second":""));
  const h = node("h3",marks[i]+"  /  "+r[0]);
  h.append(node("small",title));
  box.append(h);
  return box;
}
function outcome(name,i) {
  const r = byName.get(name), box = header(r,i,r[2]), list = node("dl");
  group(list,t("垂速 m/s","Down m/s"),fixed(r[8]));
  group(list,t("水平 m/s","Horiz. m/s"),fixed(r[9]));
  group(list,t("滚转 rad","Roll rad"),fixed(r[10],4));
  group(list,t("偏航 rad","Yaw rad"),fixed(r[11],4));
  group(list,t("越界","Limits"),r[12],r[12]);
  group(list,t("保持","Holds"),r[13],r[13]);
  group(list,t("混合","Mixed"),r[14]);
  group(list,t("残差","Residual"),r[15]);
  box.append(list);
  return box;
}
const names = () => pairs[pair];
const end = name => samples[name].length-1-lead;
const last = () => Math.max(...names().map(end));
const clip = (v,lo,hi) => Math.max(lo,Math.min(hi,v));
const at = (name,k=offset) => samples[name][lead+k];
const range = () => zoom ? [Math.max(-lead,offset-20),Math.min(last(),offset+20)] : [-lead,last()];
function lanes(mask) {
  return mask ? [0,1,2].filter(i=>mask&(1<<i)).join(" · ") : "—";
}
function detail(name,i) {
  const r = byName.get(name), row = at(name);
  const box = header(r,i,row?"#"+(r[3]+offset):t("已结束","Ended"));
  if (!row) {
    box.append(node("p",r[2]+" · #"+(r[5]-1)));
    return box;
  }
  const list = node("dl"), prev = at(name,offset-1);
  const locked = row.slice(4,7).map(v=>({"-2":t("关","off"),"-1":"×",0:"–",1:"S0",8:"S3"})[v]);
  const step = prev ? row[20+station]-prev[20+station] : null;
  const who = row[14+station];
  group(list,t("锁存 0 / 1 / 2","Latch 0 / 1 / 2"),locked.join(" / "),row.slice(4,7).some(v=>v>0&&!(r[4]&v)));
  group(list,t("请求来源","Selected lane"),who===3?t("保持","Hold"):who,who===3);
  group(list,t("请求变化 N","Step N"),fixed(step,2),Math.abs(step)>800.00001);
  group(list,t("锚龄 / 帧","Age / frames"),row[11]??"—");
  group(list,t("控制约束通道","Bounded lanes"),lanes(row[12]));
  group(list,t("目标修正通道","Target adjusted"),lanes(row[13]));
  group(list,t("保持端数","Held ends"),row[7].toString(2).split("1").length-1,!!row[7]);
  group(list,t("混合命令","Mixed"),row[8]?t("是","Yes"):t("否","No"));
  group(list,t("残差超限通道","Residual lanes"),lanes(row[10]));
  box.append(list);
  if (row[0]===null) box.append(node("p",t("数值失败，机体步未提交。","Numerical stop. No state committed."),"bad"));
  return box;
}
function plot(canvas, column, digits) {
  const [lo,hi] = range(), w = canvas.clientWidth, h = canvas.clientHeight;
  const pad = 58, right = w-10, top = 9, bottom = h-24;
  const dpi = Math.min(3,window.devicePixelRatio||1);
  canvas.width = Math.round(dpi*w); canvas.height = Math.round(dpi*h);
  const ctx = canvas.getContext("2d");
  ctx.scale(dpi,dpi);
  const x = k => pad+(k-lo)/(hi-lo)*(right-pad);
  const series = names().map(name=>{
    const values = [];
    for (let k=lo;k<=Math.min(hi,end(name));k++) {
      const value = at(name,k)[column];
      if (value!=null) values.push([k,value]);
    }
    return values;
  });
  const all = series.flat().map(p=>p[1]);
  let low = all.length ? Math.min(...all) : 0, high = all.length ? Math.max(...all) : 1;
  const span = Math.max(high-low,Math.pow(10,-digits)*4);
  const middle = (low+high)/2;
  low = middle-.55*span; high = middle+.55*span;
  const y = v => bottom-(v-low)/(high-low)*(bottom-top);
  const stroke = (x0,y0,x1,y1,c,dash=[]) => {
    ctx.beginPath(); ctx.setLineDash(dash); ctx.strokeStyle = c; ctx.lineWidth = 1;
    ctx.moveTo(x0,y0); ctx.lineTo(x1,y1); ctx.stroke();
  };
  ctx.fillStyle = "#506c78"; ctx.font = "11px system-ui";
  ctx.textAlign = "right";
  for (const v of [low,middle,high]) {
    stroke(pad,y(v),right,y(v),"#e0e9ec");
    ctx.fillText(fixed(v,digits),pad-6,y(v)+4,pad-7);
  }
  if (lo<=0 && hi>=0) stroke(x(0),top,x(0),bottom,"#829aa5",[3,3]);
  for (const k of [lo,Math.round((lo+hi)/2),hi]) {
    ctx.textAlign = k===lo?"left":k===hi?"right":"center";
    ctx.fillText(plus(k*5)+" ms",x(k),h-5);
  }
  stroke(x(offset),top,x(offset),bottom,"#203e4c");
  series.forEach((values,i)=>{
    ctx.strokeStyle = color[i]; ctx.fillStyle = color[i];
    ctx.lineWidth = 2; ctx.setLineDash(i?[5,3]:[]);
    ctx.beginPath();
    values.forEach(([k,v],j)=>j?ctx.lineTo(x(k),y(v)):ctx.moveTo(x(k),y(v)));
    ctx.stroke();
    const point = at(names()[i])?.[column];
    if (point!=null) {
      ctx.beginPath(); ctx.arc(x(offset),y(point),i?3:4,0,2*Math.PI); ctx.fill();
    }
  });
  canvas.onclick = event=>{
    const position = event.clientX-canvas.getBoundingClientRect().left;
    seek(Math.round(lo+clip((position-pad)/(right-pad),0,1)*(hi-lo)));
  };
}
function draw() {
  const specs = [
    [0,t("相对高度","Relative height")+" · m",3],
    [1,t("向下速度","Down speed")+" · m/s",3],
    [2,t("滚转","Roll")+" · rad",4],
    [3,t("偏航","Yaw")+" · rad",4],
    [20+station,"S"+station+" "+t("端侧请求","request")+" · N",1],
    [26+station,"S"+station+" "+t("模型推力","modeled thrust")+" · N",1]
  ];
  if (!$("plots").childElementCount) {
    for (const _ of specs) {
      const figure = node("figure");
      const canvas = node("canvas");
      canvas.setAttribute("role","img");
      figure.append(node("figcaption"),canvas);
      $("plots").append(figure);
    }
  }
  specs.forEach(([column,title,precision],j)=>{
    const [cap,canvas] = $("plots").children[j].children;
    cap.replaceChildren(node("strong",title));
    names().forEach((name,i)=>{
      cap.append(node("span",(i?"┄ B ":"━ A ")+fixed(at(name)?.[column],precision),i?"b":"a"));
    });
    canvas.setAttribute("aria-label",cap.innerText);
    plot(canvas,column,precision);
  });
}
function seek(raw) {
  offset = clip(Number.isFinite(raw)?Math.round(raw):0,-lead,last());
  for (const id of ["frame","scrub"]) {
    $(id).min = -lead; $(id).max = last(); $(id).value = offset;
  }
  $("prev").disabled = offset===-lead;
  $("next").disabled = offset===last();
  $("clock").textContent = plus(offset*5)+" ms";
  $("details").replaceChildren(...names().map(detail));
  $("zoom").textContent = zoom?t("全部时段","Full span"):t("局部 ±100 ms","Zoom ±100 ms");
  $("zoom").setAttribute("aria-pressed",String(zoom));
  draw();
}
function display() {
  $("pair").value = pair;
  $("back").disabled = pair===0; $("forth").disabled = pair===pairs.length-1;
  $("question").textContent = explain();
  $("endpoints").replaceChildren(...names().map(outcome));
  const events = new Map();
  const stop = (k,text) => {
    const item = events.get(k)||[];
    if (!item.includes(text)) item.push(text);
    events.set(k,item);
  };
  stop(0,t("失站","Loss"));
  names().forEach((name,i)=>{
    const r = byName.get(name);
    r.slice(20,23).forEach(k=>{if (k!=null) stop(k-r[3],marks[i]+t(" 确认"," latch"));});
    for (const [column,title] of [[7,t(" 保持"," hold")],[9,t(" 越界"," limit")]]) {
      const first = samples[name].findIndex((v,j)=>j>=lead&&v[column]);
      if (first>=0) stop(first-lead,marks[i]+title);
    }
    const wrong = samples[name].findIndex(v=>v.slice(4,7).some(s=>s>0&&!(s&r[4])));
    if (wrong>=0) stop(wrong-lead,marks[i]+t(" 误锁"," false latch"));
    stop(end(name),marks[i]+t(" 终点"," end"));
  });
  if (pair===3) stop(5,t("切换","Switch"));
  if (pair===8) stop(10,t("重启","Restart"));
  $("events").replaceChildren(...[...events].sort((a,b)=>a[0]-b[0]).map(([k,items])=>
    button(items.join(" / ")+"  "+plus(k),()=>seek(k))));
  seek(offset);
}
function select(index) {
  pair = clip(index,0,pairs.length-1);
  station = pair===3?5:0;
  $("station").value = station;
  offset = [3,3,3,5,3,3,6,6,21,3,6,6,3,6,6,3,3,3][pair];
  zoom = pair===3;
  display();
}
function matrix() {
  const query = $("search").value.trim().toLowerCase();
  const filter = $("filter").value;
  const results = cases.filter(r=>{
    if (query && !r[0].includes(query)) return false;
    if ($("family").value && $("family").value!==r[1]) return false;
    if ($("terminal").value && $("terminal").value!==r[2]) return false;
    if (filter==="wrong") return r.slice(23,26).some(x=>x>0);
    if (filter==="late") return new Set(r.slice(20,23)).size>1;
    return !filter || r[Number(filter)]>0;
  });
  const labels = [t("场景","Case"),t("终点","Result"),t("尝试","Attempts"),
    t("穿越 s","Crossing s"),t("垂速 m/s","Down m/s"),t("偏航 rad","Yaw rad"),
    t("越界","Limits"),t("保持","Holds"),t("混合","Mixed"),t("残差","Residual"),t("请求步长 N","Step N")];
  const head = node("tr");
  head.append(...labels.map(s=>node("th",s)));
  $("head").replaceChildren(head);
  const pages = Math.ceil(results.length/12);
  page = clip(page,0,Math.max(0,pages-1));
  $("count").textContent = results.length+" / "+cases.length+t(" 个场景"," cases");
  $("page").textContent = pages?(page+1)+" / "+pages:t("无匹配项","No results");
  $("prior").disabled = page===0; $("later").disabled = page+1>=pages;
  $("rows").replaceChildren(...results.slice(page*12,page*12+12).map(r=>{
    const row = node("tr");
    const data = [r[0],r[2],r[5],fixed(r[7]),fixed(r[8]),fixed(r[11]),r[12],r[13],r[14],r[15],fixed(r[16],2)];
    const index = pairs.findIndex(p=>p.includes(r[0]));
    data.forEach((value,i)=>{
      const td = node("td");
      td.dataset.label = labels[i];
      if (i===0 && index>=0) {
        td.append(button(value,()=>{select(index); $("pair").focus(); $("choice").scrollIntoView();}));
      } else td.textContent = value;
      if ((i===1&&r[2]==="NUMERIC") || ((i===6||i===7)&&value>0)) td.className = "bad";
      row.append(td);
    });
    return row;
  }));
}
$("lang").onclick = ()=>{zh=!zh;language();};
$("back").onclick = ()=>select(pair-1);
$("forth").onclick = ()=>select(pair+1);
$("pair").onchange = ()=>select(Number($("pair").value));
$("station").onchange = ()=>{station=Number($("station").value);seek(offset);};
$("prev").onclick = ()=>seek(offset-1);
$("next").onclick = ()=>seek(offset+1);
$("frame").onchange = ()=>seek($("frame").valueAsNumber);
$("scrub").oninput = ()=>seek($("scrub").valueAsNumber);
$("zoom").onclick = ()=>{zoom=!zoom;seek(offset);};
for (const control of ["search","family","terminal","filter"]) {
  $(control).oninput = ()=>{page=0;matrix();};
}
$("reset").onclick = ()=>{
  for (const id of ["search","family","terminal","filter"]) $(id).value="";
  page=0; matrix();
};
$("prior").onclick = ()=>{page--;matrix();};
$("later").onclick = ()=>{page++;matrix();};
window.addEventListener("resize",draw);
language();
