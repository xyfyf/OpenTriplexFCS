// SPDX-License-Identifier: GPL-3.0-or-later
"use strict";
const [matrix, records] = /*RECOVERY*/[];
const byName = new Map(matrix.map(v => [v.id,v]));
const $ = id => document.getElementById(id);
const sides = ["A","B"];
let zh = true, story = 0, selected = [], frame = 0, station = 0, plot = 0, full = false, page = 0;
const t = (z,e) => zh ? z : e;
const shown = value => value == null ? "—" : String(value);
const fixed = (x,d=2) => x == null ? "—" : x.toFixed(d);
const label = (id,z,e) => $(id).textContent = t(z,e);
const sample = (c,k) => records[c.id][k-c.start];
const group = c => c.id.slice(0,c.id.lastIndexOf("-"));
const first = () => Math.min(...selected.map(c=>c.start));
const last = () => Math.max(...selected.map(c=>c.attempts-1));
function node(tag,text,cls) {
  const n = document.createElement(tag);
  if (text != null) n.textContent = text;
  if (cls) n.className = cls;
  return n;
}
function button(text,fn) {
  const el = node("button",text);
  el.type = "button"; el.onclick = fn;
  return el;
}
function options(id,entries,value=$(id).value) {
  const el=$(id);
  el.replaceChildren(...entries.map(([v,s])=>new Option(s,v)));
  if (entries.some(([v])=>String(v)===String(value))) el.value=value;
}
function access(id,z,e) {
  $(id).setAttribute("aria-label",t(z,e));
  $(id).title=t(z,e);
}
function mode(c) {
  const text = {integrated:t("累计响应","Integrated"),sustained:t("持续下降","Sustained"),
                compensated:t("响应补偿","Compensated")}[c.evidence_policy];
  return text + (c.rate_backup ? t(" ＋ 垂速备份"," + rate backup") : "");
}
// Each entry specifies the group, default variants, initial frame and reviewed landmarks.
function stories() {
  return [
    ["one-slow","base","tail",518,t("一次短时失站","A one-frame loss"),
     t("0 号站只在第 507 帧失效。解除后，观察哪种判据仍锁存失站，并把请求逐步降到零。","Station 0 fails only at frame 507. After release, follow the latched diagnosis and the request down to zero."),[]],
    ["cross-restart","base","tail",559,t("误判另一侧与重启","Opposite-side diagnosis and restart"),
     t("0 号站已在第 512 帧恢复。检查第 558 帧对 3 号站的误判，以及通道 0 重启后接收端为何保持。","Station 0 recovers at frame 512. Check the station 3 diagnosis at 558 and the hold after lane 0 restarts."),
     [[559,t("通道 0 重启","Lane 0 restarts")]]],
    ["joint-restart","base","comp",924,t("失站解除后重启","Restart after release"),
     t("失站持续 5 帧。第 924 帧通道 1 重启，检查各通道发布的诊断和推进端选中的来源。","The outage lasts five frames. Lane 1 restarts at frame 924. Compare publications with propulsion selections."),
     [[924,t("通道 1 重启","Lane 1 restarts")]]],
    ["cap-release","base","tail",527,t("解除 3,500 N 限推","Release of a 3,500 N cap"),
     t("0 号站限推 20 帧。第 527 帧解除限推，观察实际推力是否跟随请求恢复。","Station 0 is capped for 20 frames. At frame 527 the cap lifts. Does modeled thrust follow the request back up?"),[]],
    ["cap-asymmetric","base","comp",564,t("持续限推与误判","Sustained derating"),
     t("0 号站仍可产生最大 1,000 N 的推力。比较 250 ms 响应时间及 50 N 回读扰动下的三路判定。","Station 0 can still deliver up to 1,000 N. Compare the lanes with a 250 ms response and 50 N readback noise."),[]],
    ["common","base","rate",923,t("共同偏置下的垂速备份","Common bias and vertical-rate backup"),
     t("两路垂速同时增加 0.9 m/s。备份于第 919 帧就绪。检查从哪一帧开始采用，哪些推进端选中了相应通道。","Both speed inputs jump by 0.9 m/s. The backup is ready at 919. Check its first use and which receivers select those lanes."),[]],
    ["delay-4","both","combined",924,t("第 921 帧的共同阶跃","Common step at frame 921"),
     t("失站 4 帧后，两路垂速共同跳变。比较第 923 帧的备份就绪与下一帧的实际采用。","Both speeds jump four frames after loss. Compare readiness at 923 with actual use on the next frame."),
     [[921,t("共同阶跃","Common step")],[924,t("下一帧","Next sample")]]],
    ["delay-pulse","both","combined",923,t("共同阶跃与短时失站","Delayed step with a short loss"),
     t("共同阶跃发生在短时失站的最后一帧。检查失站解除后，就绪的估计是否进入已发布的控制量。","The joint step arrives on the last frame of a brief outage. Check whether a ready estimate enters published control after release."),
     [[921,t("共同阶跃","Common step")]]],
    ["contrast","rate","rate",936,t("第 936 帧的相容通道组合","Compatible pairs at frame 936"),
     t("A 只给通道 0 注入多普勒偏置，B 同时给通道 1 注入。前 936 帧的报文完全一致。第 936 帧只有通道 1 的报文不同，A 的相容通道组合发生变化。","A biases Doppler on lane 0. B also biases lane 1. All packets match through frame 935. Only lane 1 differs at 936, changing the compatible pair in A."),
     [[935,t("变化前","Before")],[936,t("相容对变化","Pair changes")]]],
    ["split-sources","rate","combined",936,t("两路扰动覆盖不同通道","Different lane masks"),
     t("主速率偏置覆盖通道 0 和 1，多普勒偏置只覆盖通道 0。分开查看通道采用和推进端选中。","The primary bias covers lanes 0 and 1. Only lane 0 sees Doppler bias. Compare local use with receiver selection."),[]],
    ["paired-sources","base","rate",923,t("两路扰动覆盖相同通道","Matching lane masks"),
     t("两路偏置都覆盖通道 0 和 1。查看有多少通道采用备份，推进端实际选中了哪一路。","Both biases affect lanes 0 and 1. Check how many lanes use the backup and which lane each receiver selects."),[]],
    ["anchor-94","base","tail",923,t("高度外推的最后一步","Last valid height estimate"),
     t("辅助高度在失站前 94 帧消失，主高度偏差 6 m。比较首次确认时的外推年龄。","Tracker loss starts 94 frames before station loss with a 6 m height bias. Inspect the extrapolation age at confirmation."),[[823,t("跟踪器中断","Tracker lost")]]],
    ["anchor-95","tail","comp",925,t("外推过期","Expired height estimate"),
     t("跟踪器提前 95 帧消失。检查第 923 帧和之后各通道的确认时间、保持情况与垂速。","Tracker loss leads by 95 frames. Check confirmation, holds and speed from frame 923 onward."),[[822,t("跟踪器中断","Tracker lost")],[923,t("外推过期","Expired")]]],
    ["late-detection","tail","comp",507,t("确认迟到","Delayed confirmation"),
     t("第 401 帧失去跟踪器，100 帧后失站。比较三路首次确认和接收端保持。","The tracker drops at 401, 100 frames before station loss. Compare confirmations and receiver holds."),[[401,t("跟踪器中断","Tracker lost")]]],
    ["tracker-gap","base","rate",1000,t("跟踪器中断与失锚","Tracker gap and anchor loss"),
     t("跟踪器在第 1,000 至 1,019 帧缺失。检查恢复测量后能否重新建立启动积分。","Tracker readings are missing from 1,000 through 1,019. Check whether the cold integral returns with the measurements."),
     [[1000,t("跟踪器中断","Tracker lost")],[1020,t("测量恢复","Readings resume")]]],
    ["triple","base","rate",918,t("跟踪器也发生漂移","Drifting tracker"),
     t("两路速率和位置跟踪器同时漂移。检查备份拒绝帧，比较采用次数与最终状态。","Both speed inputs and the tracker drift together. Inspect the refusal, use count and terminal state."),[]],
    ["recover-rates","base","rate",917,t("带偏置启动后速率恢复","Biased start and joint return"),
     t("偏置在启动时已经存在。两路速率在失站时一起恢复。跳回第 0 帧检查锚点。","Both speeds are biased from launch and recover together at station loss. Inspect the anchor at frame zero."),[[0,t("启动","Startup")]]],
    ["imu-onset","base","rate",917,t("惯性测量缺失与数值中止","Missing IMU and numerical stop"),
     t("失站时三个通道均缺少惯性测量。跳到最后一次尝试。数值中止时没有新的实际推力或运动样本。","All lanes miss the IMU sample at onset. Jump to the last attempt. A numerical stop commits no new thrust or motion sample."),[]]
  ];
}
function choices(key,side) {
  if (key==="contrast") return [byName.get((side?"paired":"split")+"-sources-rate")];
  return matrix.filter(c=>group(c)===key && records[c.id]);
}
function choose(index,name) {
  story=(index+stories().length)%stories().length;
  const [key,a,b,k]=stories()[story];
  selected=[a,b].map((mode,i)=>choices(key,i).find(c=>c.id.endsWith("-"+mode)));
  if (name && !selected.some(c=>c.id===name)) selected[0]=byName.get(name);
  frame=k; full=false; station=selected[0].station;
  renderHeader();
  paint();
}
function landmarks() {
  const points=new Map();
  function add(k,text) {
    if (k==null || k<first() || k>last()) return;
    if (!points.has(k)) points.set(k,new Set());
    points.get(k).add(text);
  }
  for(const [k,text] of stories()[story][6]) add(k,text);
  const c=selected[0];
  add(c.onset_frame,c.cap_n?t("限推","Cap"):t("失站","Loss"));
  add(c.end_exclusive,t("解除","Release"));
  const marks=[
    ["confirm",t("确认","Latch")],["first_ready",t("就绪","Ready")],
    ["first_rate_use",t("采用","Use")],["first_wrong",t("误判","Wrong side")],
    ["first_post_clear_zero",t("解除后零请求","Zero after release")],
    ["first_hold",t("保持","Hold")],["first_limit",t("越界","Limit")],["first_refusal",t("拒绝","Refusal")]
  ];
  for(const [field,text] of marks) {
    const values=selected.map(c=>field==="confirm" ?
      [c.lane0_confirm_frame,c.lane1_confirm_frame,c.lane2_confirm_frame]
        .filter(v=>v!=null).sort((a,b)=>a-b)[0] : c[field]);
    values.forEach((k,i)=>add(k,(values[0]===values[1]?"":sides[i]+" ")+text));
  }
  selected.forEach(c=>{ if (c.terminal==="NUMERIC") add(c.attempts-1,t("数值中止","Numerical stop")); });
  const buttons=Array.from(points).sort((a,b)=>a[0]-b[0]).map(([k,names])=>{
    const b=button("#"+k+" "+[...names].join(" · "),()=>setFrame(k));
    b.value=k;
    return b;
  });
  $("events").replaceChildren(...buttons);
}
function compareWindows() {
  const stop=Math.min(...selected.map(c=>c.steps)), panel=$("overlap");
  const span="#0–"+(stop-1)+" · "+(stop*.005).toFixed(3)+" s";
  panel.replaceChildren(node("strong",t("两例均已提交的区间 ","Shared committed interval ")+span));
  const events=[["first_hold",t("首次保持","First hold")],["first_limit",t("首次越界","First limit")]];
  let after=false;
  for(const [key,title] of events) {
    const line=node("div");
    line.append(node("b",title));
    selected.forEach((c,i)=>{
      const k=c[key];
      let value=k==null?t("未出现","None"):"#"+k;
      if(k!=null && k>=c.steps) value+=t(" · 未提交"," · Rejected step");
      else if(k!=null && k>=stop) {
        value+=t(" · 另一例已结束"," · Other case ended");
        after=true;
      }
      line.append(node("span",sides[i]+"  "+value,k!=null&&k>=stop?"request":""));
    });
    panel.append(line);
  }
  if(after) panel.append(node("p",t("较长轨迹单独出现的事件无法在同一时刻对照。","An event in the longer trace alone has no simultaneous observation in the other case.")));
  if(group(selected[0])!==group(selected[1])) panel.append(node("p",t("两例的多普勒输入不同。这里只比较时间，不能把差异归于算法。","Doppler inputs differ. Compare timing only. This pair cannot isolate a policy effect.")));
}
function renderHeader(){
  const all=stories(), [key,,,,,description]=all[story];
  options("pair",all.map((s,i)=>[i,s[4]]),story);
  $("position").textContent=(story+1)+" / "+all.length;
  $("question").textContent=description;
  sides.forEach((letter,i)=>{
    const c=selected[i], opts=choices(key,i);
    const bias=i?t("多普勒偏置 · 0、1","Doppler · L0 + L1"):t("多普勒偏置 · 0","Doppler · L0");
    options("case"+letter,opts.map(v=>[v.id,key==="contrast" ? bias : mode(v)]),c.id);
    $("case"+letter).disabled=opts.length===1;
    $("out"+letter).textContent=c.terminal;
    $("out"+letter).className=c.terminal==="NUMERIC"?"bad":"";
  });
  options("station",Array.from({length:6},(_,i)=>[i,t("站 ","Station ")+i]),station);
  options("metric",[[0,t("推力 · N","Thrust · N")],[1,t("向下速度 · m/s","Down speed · m/s")],
                    [2,t("高度 · m","Height · m")]],plot);
  $("frame").min=$("scrub").min=first();
  $("frame").max=$("scrub").max=last();
  landmarks();
  compareWindows();
  legend();
}
function legend(){
  const labels=plot ? [[t("运动样本","Committed motion"),"actual"]] :
    [[t("接收端请求","Receiver request"),"request"],[t("实际推力","Modeled thrust"),"actual"]];
  if (!plot && selected[0].cap_n && station===selected[0].station)
    labels.push([t("限推上限","Thrust cap"),"cap"]);
  labels.push([t("外站退化期间","Propulsion fault"),"fault"]);
  $("legend").replaceChildren(...labels.map(([s,c])=>node("span",s,c)));
}
function bounds(){
  const low=first(), high=last();
  if (full) return [low,high];
  const left=Math.max(low,Math.min(high-80,frame-30));
  return [left,Math.min(left+80,high)];
}
function seriesKeys() {
  return plot ? [plot===1?1:0] : [4+station,10+station];
}
function graphScale(lo,hi) {
  let min=Infinity, max=-Infinity;
  const keys=seriesKeys();
  for (const c of selected) {
    for(let k=lo;k<=hi;k++) {
      const r=sample(c,k);
      if (!r) continue;
      for(const j of keys) if(r[j]!=null) {
        min=Math.min(min,r[j]); max=Math.max(max,r[j]);
      }
    }
  }
  if (!Number.isFinite(min)) return [0,1];
  const pad=Math.max((max-min)*.12,plot ? .01 : 50);
  return [plot ? min-pad:Math.max(0,min-pad),max+pad];
}
function draw(canvas,c,lo,hi,scale) {
  const w=canvas.clientWidth,h=canvas.clientHeight,ratio=window.devicePixelRatio||1;
  if(w<80) return;
  canvas.width=w*ratio; canvas.height=h*ratio;
  const ctx=canvas.getContext("2d");
  ctx.scale(ratio,ratio);
  const left=54,top=23,bottom=h-25,right=w-22;
  const x=k=>left+(k-lo)*(right-left)/(hi-lo);
  const y=v=>bottom-(v-scale[0])*(bottom-top)/(scale[1]-scale[0]);
  canvas.onclick=event=>{
    const mx=event.clientX-canvas.getBoundingClientRect().left;
    if(mx>=left && mx<=right) setFrame(Math.round(lo+(mx-left)*(hi-lo)/(right-left)));
  };
  function line(a,b,p,q,color,width=1) {
    ctx.strokeStyle=color;ctx.lineWidth=width;
    ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(p,q);ctx.stroke();
  }
  ctx.font="11px system-ui, sans-serif";
  ctx.textAlign="right";ctx.fillStyle="#4e6b76";
  for(let j=0;j<=3;j++){
    const n=scale[0]+(scale[1]-scale[0])*j/3;
    ctx.fillText(fixed(n,plot?2:0),left-8,y(n)+4);
    line(left,y(n),right,y(n),"#e0eaed");
  }
  ctx.textAlign="center";
  const steps=w<400?3:5;
  for(let j=0;j<=steps;j++) {
    const k=Math.round(lo+(hi-lo)*j/steps);
    ctx.fillText(k,x(k),bottom+17);
  }
  ctx.save();ctx.beginPath();ctx.rect(left,top,right-left,bottom-top+2);ctx.clip();
  const begin=x(c.onset_frame-.5),end=x(Math.min(c.end_exclusive,c.attempts)-.5);
  ctx.fillStyle="rgba(234,165,44,.15)";
  ctx.fillRect(begin,top,Math.max(1,end-begin),bottom-top);
  line(begin,top,begin,bottom,"#c68327");
  if(c.end_exclusive<c.attempts) line(end,top,end,bottom,"#c68327");
  if(!plot && c.cap_n && station===c.station) {
    ctx.setLineDash([2,3]);
    line(begin,y(c.cap_n),end,y(c.cap_n),"#755495",2);
    ctx.setLineDash([]);
  }
  if (hi>=c.attempts) {
    ctx.fillStyle="#edf1f3";ctx.fillRect(x(c.attempts-.5),top,right-x(c.attempts-.5),bottom-top);
  }
  const keys=seriesKeys();
  for(const j of keys) {
    const request=!plot && j===4+station;
    ctx.lineWidth=request?1.9:2.3;
    ctx.strokeStyle=request?"#b05012":"#03776c";
    ctx.setLineDash(request?[6,4]:[]);
    ctx.beginPath();
    let lastValue;
    for(let k=lo;k<=hi;k++) {
      const r=sample(c,k),v=r?.[j];
      if (v!=null) {
        if(lastValue==null) ctx.moveTo(x(k),y(v));
        else {
          if(request) ctx.lineTo(x(k),y(lastValue));
          ctx.lineTo(x(k),y(v));
        }
      }
      lastValue=v;
    }
    ctx.stroke();
  }
  ctx.restore();
  line(x(frame),top-4,x(frame),bottom+2,"#294f63",1.2);
  const r=sample(c,frame);
  for(const j of keys) if(r?.[j]!=null){
    ctx.beginPath();ctx.arc(x(frame),y(r[j]),4.2,0,2*Math.PI);
    ctx.fillStyle=!plot && j===4+station?"#b05012":"#03776c";
    ctx.fill();ctx.strokeStyle="white";ctx.lineWidth=1.5;ctx.stroke();
  }
  ctx.fillStyle="#123443";ctx.font="bold 12px system-ui, sans-serif";
  ctx.fillText("#"+frame,x(frame),14);
  if(!r || r[0]==null) {
    const msg=!r?t("该场景已结束","Trace ended"):t("未提交运动样本","No committed motion");
    const mid=(left+right)/2,box=ctx.measureText(msg).width+20;
    ctx.fillStyle="#f3f6f8";ctx.fillRect(mid-box/2,top+12,box,25);
    ctx.fillStyle="#86422e";ctx.fillText(msg,mid,top+29);
  }
}
function datum(title,value,cls) {
  const div=node("div");div.append(node("dt",title),node("dd",value,cls));return div;
}
function linkState(row,c,i) {
  const [code,active,source,age,disposition,speed]=row[22+i];
  const chosen=row[16+station]===i;
  const tr=node("tr",null,chosen?"selected":null);
  const lane=node("td",t("通道 ","L")+i);
  if(row[3] & (1<<i)) lane.append(node("small",t("重启","Restart")));
  const absent=["",t("缺测","No reading"),t("计算失败","Rejected"),t("被否决","Vetoed"),"",t("暂停","Paused")];
  const diagnosis=active===-1 ? t("未发","Unsent") : active===0?t("未锁存","Clear"):t("锁存站 ","Latched S")+(active===1?0:3);
  const cell=node("td",diagnosis,active===-1 || active>0 && active!==(1<<c.station)?"bad":"");
  if(code) cell.append(node("small",absent[code]));
  const src=node("td",code===1||code===5?"—":[t("主源","Primary"),t("参考","Reference"),t("不可用","Lost")][source]);
  if(age!=null && age>0) src.append(node("small",t("外推 ","Age ")+age));
  const states=[t("关闭","Off"),t("无锚点","No anchor"),t("已锚定","Anchored"),t("积累中","Pending"),
    t("就绪未用","Ready, idle"),t("已采用","Used"),t("拒绝","Refused"),t("已恢复","Recovered")];
  const rate=node("td",states[disposition],disposition===5?"on":disposition===6?"bad":"");
  if(speed!=null) rate.append(node("small",fixed(speed,3)+" m/s"));
  const wins=row.slice(16,22).filter(n=>n===i).length;
  const taken=node("td",wins+" / 6",chosen?"on":"");
  if(chosen) taken.append(node("small",t("本站选中","Selected")));
  tr.append(lane,cell,src,rate,taken);
  return tr;
}
function snapshot(c,letter) {
  const r=sample(c,frame), state=$("state"+letter),signals=$("signals"+letter);
  const channels=$("channels"+letter), graph=$("graph"+letter);
  state.replaceChildren();signals.replaceChildren();channels.replaceChildren();graph.replaceChildren();
  if (!r) {
    state.append(node("span",t("已结束","Ended")),node("span","#"+(c.attempts-1)));
    return;
  }
  const phase=frame<c.onset_frame?t("注入前","Before fault"):frame>=c.end_exclusive?
    t("退化已解除","Fault cleared"):c.cap_n?t("限推中","Capped")+" "+c.cap_n+" N":t("失站中","Station lost");
  const fault=frame>=c.onset_frame && frame<c.end_exclusive;
  state.append(node("span",t("站 ","Station ")+c.station+" · "+phase,fault?"bad":""),
    node("strong",r[0]==null?t("数值中止","Numerical stop"):t("保持端 ","Held ")+countBits(r[2])+" / 10",r[0]==null||r[2]?"bad":""));
  const win=r[16+station];
  signals.append(datum(t("请求 · N","Request · N"),fixed(r[4+station],1),"request"),
    datum(t("实际 · N","Actual · N"),fixed(r[10+station],1),"actual"),
    datum(t("站 ","S")+station+t(" 来源"," source"),win===3?t("保持","Hold"):t("通道 ","Lane ")+win,win===3?"bad":""),
    datum(plot===2?t("高度 · m","Height · m"):t("向下 · m/s","Down · m/s"),fixed(r[plot===2?0:1],3)));
  const table=node("table"), head=table.createTHead().insertRow(),body=table.createTBody();
  for(const text of [t("通道","Lane"),t("发布诊断","Published"),t("高度源","Height"),t("垂速备份","Backup"),t("推进端选中","Selected")]) head.append(node("th",text));
  for(let i=0;i<3;i++) body.append(linkState(r,c,i));
  channels.append(table);
  if(r[25]!=null) {
    const pairs=["0–1","0–2","1–2"].filter((_,i)=>r[25]&(1<<i)).join(" · ")||"—";
    const blocked=[0,1,2].filter(i=>r[26]&(1<<i)).join(", ")||"—";
    graph.append(node("strong",t("相容通道 ","Compatible ")+pairs),
      node("span",t("屏蔽通道 ","Blocked ")+blocked),
      node("span",win===3?t("无可用组合，保持","No eligible pair, hold"):t("选中通道 ","Selected lane ")+win,win===3?"bad":"on"));
  }
}
function countBits(mask) {
  let n=0;
  while(mask) {n+=mask&1;mask>>=1;}
  return n;
}
function summary(c,letter) {
  const list=node("dl"), id=node("p");
  if(c.rate_backup) {
    list.append(datum(t("就绪 · 路帧","Ready · lane frames"),c.rate_ready_lane_frames),
      datum(t("采用 · 路帧","Used · lane frames"),c.rate_used_lane_frames),
      datum(t("采用 · 帧","Used · frames"),c.rate_used_frames),
      datum(t("采用且选中 · 帧","Used & picked · frames"),c.rate_selected_frames));
  } else {
    list.append(datum(t("解除后零请求","Zero after release"),c.post_clear_frames?c.post_clear_zero_frames:"—"),
      datum(t("保持帧","Held frames"),c.held_frames),
      datum(t("误判 · 路帧","Wrong · lane frames"),c.wrong_lane_frames),
      datum(t("实际限推步","Capped steps"),c.cap_n?c.derated_steps:"—"));
  }
  const confirm=[c.lane0_confirm_frame,c.lane1_confirm_frame,c.lane2_confirm_frame].map(shown).join(" / ");
  id.textContent=c.id+"  ·  "+t("首次锁存帧 ","First latches ")+confirm+"  ·  "+t("穿越垂速 ","Crossing ")+fixed(c.down_mps,3)+" m/s";
  $("stats"+letter).replaceChildren(list,id);
}
function paint(){
  $("frame").value=$("scrub").value=frame;
  $("prev").disabled=frame<=first(); $("next").disabled=frame>=last();
  $("clock").textContent="#"+frame+" · "+(frame*.005).toFixed(3)+" s";
  $("zoom").textContent=full?t("局部","Detail"):t("全段","Full span");
  $("zoom").setAttribute("aria-pressed",String(full));
  for (const b of $("events").children) b.setAttribute("aria-pressed",String(+b.value===frame));
  const [lo,hi]=bounds(), scale=graphScale(lo,hi);
  selected.forEach((c,i)=>{
    const letter=sides[i], canvas=$("plot"+letter);
    canvas.setAttribute("aria-label",c.id+" · "+$("metric").selectedOptions[0].text+" · "+lo+"–"+hi);
    draw(canvas,c,lo,hi,scale);
    snapshot(c,letter);
    summary(c,letter);
  });
}
function setFrame(value) {
  if(Number.isFinite(value)) frame=Math.max(first(),Math.min(last(),Math.round(value)));
  paint();
}
function matrixRows() {
  const query=$("search").value.trim().toLowerCase(), family=$("family").value, status=$("terminal").value;
  const tests={
    any:()=>true,zero:c=>c.post_clear_zero_frames,wrong:c=>c.wrong_lane_frames,hold:c=>c.held_frames,
    ready:c=>c.rate_ready_lane_frames>c.rate_used_lane_frames,used:c=>c.rate_used_frames,
    lost:c=>c.rate_used_frames>c.rate_selected_frames,plots:c=>records[c.id]
  };
  const rows=matrix.filter(c=>c.id.includes(query) && (!family || c.family===family)
    && (!status || c.terminal===status) && tests[$("filter").value](c));
  const headings=[t("场景","Case"),t("终点","Stop"),t("尝试帧","Attempts"),t("穿越 · m/s","Down · m/s"),
    t("保持帧","Held"),t("解除后零请求","Zero after release"),t("误判路帧","Wrong lanes × frames"),
    t("就绪路帧","Ready × lanes"),t("采用路帧","Used × lanes"),t("采用且选中帧","Used & picked")];
  const head=node("tr");
  for(const title of headings) head.append(node("th",title));
  $("head").replaceChildren(head);
  const total=Math.ceil(rows.length/10);
  page=Math.min(Math.max(0,total-1),Math.max(0,page));
  $("prior").disabled=page===0; $("later").disabled=page+1>=total;
  $("page").textContent=(total?page+1:0)+" / "+total;
  $("count").textContent=rows.length+" / "+matrix.length;
  const contents=rows.slice(page*10,page*10+10).map(c=>{
    const tr=node("tr"),id=node("td");
    if(records[c.id]) id.append(button(c.id,()=>{
      choose(stories().findIndex(s=>s[0]===group(c)),c.id);
      $("pair").focus({preventScroll:true});$("review").scrollIntoView();
    }));
    else id.textContent=c.id;
    tr.append(id);
    const stats=[c.terminal,c.attempts,fixed(c.down_mps,3),c.held_frames,
      c.post_clear_frames?c.post_clear_zero_frames:null,c.wrong_lane_frames,
      ...(c.rate_backup?[c.rate_ready_lane_frames,c.rate_used_lane_frames,c.rate_selected_frames]:[null,null,null])];
    stats.forEach((value,i)=>{
      const td=node("td",shown(value),value==="NUMERIC"?"bad":"");
      td.dataset.label=headings[i+1];tr.append(td);
    });
    return tr;
  });
  if(!contents.length) {
    const tr=node("tr"),td=node("td",t("没有匹配的场景。","No matching cases."));
    td.colSpan=headings.length;tr.append(td);contents.push(tr);
  }
  $("rows").replaceChildren(...contents);
}
function language(){
  document.documentElement.lang=zh?"zh-CN":"en";
  document.title="OpenTriplexFCS · "+t("故障与恢复","Faults and recovery");
  label("lang","English","简体中文");label("jump","结果矩阵","Results");
  label("eyebrow","三通道仿真  /  恢复试验","Triplex simulation  /  Recovery study");
  label("title","外站故障与恢复","Outer-station faults and recovery");
  label("scope","同一时间轴对照两组结果。每帧 5 ms，所有推力和运动数据均来自合成仿真。",
        "Two runs share one timeline. Each frame spans 5 ms. All thrust and motion values come from synthetic simulation.");
  label("choice","对照场景","Comparison");label("matrixTitle","试验结果矩阵","Experiment results");
  label("guide","单击曲线或拖动滑块定位。阴影标记故障注入区间，解除只表示停止注入。实际推力取自该步提交后的模型状态。灰区表示该组已结束。",
        "Click a plot or drag the slider. Shading marks fault injection. Release ends the injection. Actual thrust is the committed model response. Gray marks the end of a run.");
  label("glossary","如何解读通道和终点","Reading lane states and outcomes");
  const notes=[
    t("限推约束模型的目标推力。实际推力存在响应滞后，解除后也可能低于请求值。图示数值经过舍入。",
      "A cap limits the thrust target. Modeled thrust responds with a lag and can stay below the request after release. Displayed values are rounded."),
    t("未发表示本帧没有发布诊断。重启会清空该通道的锁存。外推年龄以帧计。",
      "Unsent means no published diagnosis on that frame. A restart clears the lane latch. Extrapolation age is in frames."),
    t("就绪表示本地估计可用。采用表示通道已将它用于发布的下降控制。选中数只统计 6 个推进端，保持数覆盖全部 10 个接收端。",
      "Ready means a local estimate is available. Used means the published descent control uses it. Wins cover six propulsion receivers. Holds cover all ten receivers."),
    t("路帧按通道累加。一帧中任一推进端选中采用备份的通道，采用且选中帧数就加一。接收端还可能限幅。",
      "Lane frames count each sender separately. Used and picked counts a frame once if any propulsion receiver selects a lane using backup. Receivers can still limit requests."),
    t("GROUND 表示穿越仿真地面，HORIZON 表示到达时限，NUMERIC 表示数值中止。穿越速度在相邻运动样本之间插值。破折号表示没有适用的值。",
      "GROUND marks the simulated crossing, HORIZON the time limit and NUMERIC a numerical stop. Crossing speeds are interpolated between samples. A dash indicates an unavailable or inapplicable value.")
  ];
  $("terms").replaceChildren(...notes.map(text=>node("p",text)));
  label("note","带下划线的场景可打开逐帧曲线。零请求只统计故障解除后原站的零推力请求。保持帧按至少一个接收端保持计数。",
        "Underlined cases open the frame viewer. Zero after release counts zero requests at the affected station after the fault ends. A held frame has at least one receiver on hold.");
  label("footer","仅供核对合成试验。结果不能证明实机安全或适航性。",
        "For synthetic study review only. These results cannot establish flight safety or airworthiness.");
  $("search").placeholder=t("搜索场景编号","Search case ID");
  const families={pulse:t("短时失站","Pulse"),restart:t("通道重启","Restart"),derate:t("限推","Derating"),
    timeout:t("外推时限","Timeout"),rates:t("速率偏置","Rate bias"),continuity:t("测量连续性","Continuity"),
    response:t("响应时间","Response"),nominal:t("标称任务","Nominal")};
  options("family",[["",t("全部场景组","All families")],...Object.entries(families).filter(([f])=>matrix.some(c=>c.family===f))]);
  options("terminal",[["",t("全部终点","All outcomes")],...["GROUND","HORIZON","NUMERIC"].map(v=>[v,v])]);
  options("filter",[["any",t("全部现象","All observations")],["zero",t("解除后零请求","Zero after release")],
    ["wrong",t("误判另一侧","Wrong station")],["hold",t("接收端保持","Receiver hold")],["ready",t("存在就绪未用","Ready but unused")],
    ["used",t("采用垂速备份","Backup used")],["lost",t("存在采用但未选中","Used but unselected")],["plots",t("可逐帧查看","Has plots")]],$("filter").value||"any");
  label("reset","重置筛选","Reset filters");
  for(const [id,z,e] of [
    ["back","上一对照","Previous comparison"],["forth","下一对照","Next comparison"],["frame","帧号","Frame number"],
    ["prev","前一帧","Previous frame"],["next","后一帧","Next frame"],["scrub","按帧查看","Frame scrubber"],
    ["caseA","A 组方案","Run A"],["caseB","B 组方案","Run B"],["metric","图示量","Plot signal"],
    ["station","推进站","Propulsion station"],["search","场景编号","Case ID"],["family","场景组","Family"],
    ["filter","观察现象","Observation"],["terminal","终点","Outcome"],["prior","上一页","Previous page"],["later","下一页","Next page"]
  ]) access(id,z,e);
  matrixRows();
}
$("pair").onchange=e=>choose(+e.target.value);
$("back").onclick=()=>choose(story-1); $("forth").onclick=()=>choose(story+1);
$("prev").onclick=()=>setFrame(frame-1); $("next").onclick=()=>setFrame(frame+1);
$("frame").onchange=e=>setFrame(e.target.valueAsNumber);
$("scrub").oninput=e=>setFrame(+e.target.value);
$("zoom").onclick=()=>{full=!full;paint();};
$("station").onchange=e=>{station=+e.target.value;legend();paint();};
$("metric").onchange=e=>{plot=+e.target.value;legend();paint();};
$("lang").onclick=()=>{zh=!zh;language();renderHeader();paint();};
sides.forEach((letter,i)=>{
  $("case"+letter).onchange=e=>{
    const other=1-i;
    const next=byName.get(e.target.value);
    if(next===selected[other]) selected[other]=selected[i];
    selected[i]=next;renderHeader();setFrame(frame);
  };
});
for(const id of ["family","terminal","filter","search"]) $(id).oninput=()=>{page=0;matrixRows();};
$("prior").onclick=()=>{page--;matrixRows();};$("later").onclick=()=>{page++;matrixRows();};
$("reset").onclick=()=>{
  for(const id of ["family","terminal","filter","search"]) $(id).value=id==="filter"?"any":"";
  page=0;matrixRows();
};
window.addEventListener("resize",()=>paint());
language();
choose(0);
