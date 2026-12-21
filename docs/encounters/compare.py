#!/usr/bin/env python3
"""Build an offline, paired C3_P3 oncoming replay. Uses only Python's standard library.

    python3 compare.py BEFORE AFTER OUTPUT.html

Each input is a batch containing oncoming-01-C3_P3 through oncoming-20-C3_P3.
The scored results are read verbatim, never recomputed from visual interpolation.
"""
import argparse
import base64
import bisect
import json
import math
from pathlib import Path
import statistics

SCALE = (1_000_000, 100_000, 100_000, 100_000, 10_000)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def checked(condition, label):
    if not condition:
        raise ValueError(label)


def number(x):
    return isinstance(x, (int, float)) and math.isfinite(x)


def ordered(data, n, label):
    rows = []
    for row in data:
        checked(len(row) == n and all(map(number, row)), f"{label} invalid sample")
        if rows and row[0] == rows[-1][0]:
            rows[-1] = row   # Last sample on a repeated tick, as in score_trial.
        else:
            checked(not rows or row[0] > rows[-1][0], f"{label} backwards time")
            rows.append(row)
    checked(len(rows) >= 2, f"{label} missing samples")
    return rows


def window(data, n, origin, end, offset, gap_limit, label):
    """Retain every distinct tick and interpolate only the score boundaries."""
    source = ordered(data, n, label)
    clock = [row[0] for row in source]
    checked(clock[0] <= origin and clock[-1] >= end, f"{label} outside recording")
    start = max(0, bisect.bisect_right(clock, origin)-1)
    stop = bisect.bisect_left(clock, end)
    rows = []
    for i in range(start, stop + 1):
        time, x, y, *tail = source[i]
        if rows:
            checked(time-source[i-1][0] <= gap_limit+1e-9, f"{label} time gap at {time}")
            if n == 5:
                tail[0] = rows[-1][3] + math.remainder(tail[0]-rows[-1][3], 2*math.pi)
        rows.append([time-origin, x-offset[0], y-offset[1], *tail])

    def interp(a, b, t):
        ratio = (t-a[0])/(b[0]-a[0])
        return [t] + [x + (y-x)*ratio for x, y in zip(a[1:], b[1:])]

    rows[0] = interp(rows[0], rows[1], 0.)
    rows[-1] = interp(rows[-2], rows[-1], end-origin)
    return rows


def pack(rows):
    """Base64 delta/zigzag varints. Keep original sample times within 0.5 µs."""
    payload = bytearray()
    previous = [0] * len(rows[0])
    for i, row in enumerate(rows):
        for k, sample in enumerate(row):
            value = round(sample*SCALE[k])
            delta = value-previous[k]
            checked(k or not i or delta > 0, "sub-microsecond timestamps")
            previous[k] = value
            bits = delta*2 if delta >= 0 else -delta*2-1
            checked(bits < 2**31, "data exceeds encoding range")
            while bits >= 128:
                payload.append((bits & 127) | 128)
                bits >>= 7
            payload.append(bits)
    return base64.b64encode(payload).decode("ascii")


def trial(folder, seed):
    rec, score, spec = (read(folder/f"{name}.json") for name in ("record", "score", "spec"))
    checked(spec["seed"] == seed and spec["scene"] == "oncoming" and spec["group"] == "C3_P3"
            and len(spec["actors"]) == 1, f"{folder} wrong trial type")
    geom = {k: spec[k] for k in ("walls", "start", "goal", "body", "actors", "offset")}
    checked(len(geom["body"]) == len(geom["goal"]) == len(geom["offset"]) == 2
            and all(x > 0 for x in geom["body"]) and geom["actors"][0]["radius"] > 0,
            f"{folder} invalid geometry")
    t0, duration = rec["t0"], score["evaluation_end_s"]
    checked(number(t0) and number(duration) and duration > 0, f"{folder} invalid timing")
    odom = window(rec["odom"], 5, t0, t0+duration, (0, 0), .1, f"{folder}/odom")
    truth = window(rec["truth"], 3, t0, t0+duration, spec["offset"], .2, f"{folder}/truth")
    checked(math.dist(odom[0][1:3], spec["start"][:2]) <= .1, f"{folder} start mismatch")
    checked(rec["goals"] and math.dist(rec["goals"][0][1][0], spec["goal"]) < .001,
            f"{folder} goal mismatch")
    contact = score.get("first_contact_s")
    checked((contact is None and score["collision"] is not True)
            or (number(contact) and 0 <= contact <= duration+1e-6 and score["collision"] is True),
            f"{folder} inconsistent contact")
    states = [[round(t-t0, 6), mode] for t, mode in rec.get("control", []) if t <= t0+duration]
    time = score["time_s"] if score["arrived"] else None
    checked(time is None or abs(time-duration) < 1e-5, f"{folder} inconsistent arrival")
    result = dict(seed=seed, origin=t0, end=round(duration, 6), hit=contact, arrival=time,
                  collision=score["collision"], complete=score["complete"], reason=score["reason"],
                  gap=score["clearance_m"], length=score["length_m"], states=states,
                  version=spec.get("version", "")[:10], n=[len(odom), len(truth)],
                  odom=pack(odom), truth=pack(truth))
    return result, geom


def build(before, after):
    pairs = []
    for seed in range(1, 21):
        name = f"oncoming-{seed:02d}-C3_P3"
        a, left = trial(before/name, seed)
        b, right = trial(after/name, seed)
        checked(left == right, f"{name} paired scenario mismatch")
        geom = {k: left[k] for k in ("walls", "goal", "body", "offset")}
        geom["radius"] = left["actors"][0]["radius"]
        pairs.append(dict(geom=geom, runs=[a, b]))
    batches = []
    for index, folder in enumerate((before, after)):
        runs = [pair["runs"][index] for pair in pairs]
        arrivals = [r["arrival"] for r in runs if r["arrival"] is not None]
        batches.append(dict(name=folder.resolve().name, arrived=len(arrivals),
                            contacts=sum(r["collision"] is True for r in runs),
                            unknown=sum(r["collision"] is None for r in runs),
                            complete=sum(r["complete"] for r in runs),
                            median=statistics.median(arrivals) if arrivals else None))
    return dict(pairs=pairs, batches=batches, scale=SCALE)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("before", "after", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    checked(args.output.suffix.lower() in (".html", ".htm"), "Output must be an HTML file")
    doc = build(args.before, args.after)
    raw = json.dumps(doc, ensure_ascii=True, allow_nan=False, separators=(",", ":"))
    # Prevent a filesystem label from closing the JSON script element.
    html = TEMPLATE.replace("@@DATA@@", raw.replace("<", "\\u003c"))
    args.output.write_text(html, encoding="utf-8")
    print(f"{len(doc['pairs'])} pairs · {len(html.encode('utf-8')):,} bytes · {args.output}")
    for batch in doc["batches"]:
        print(batch)


TEMPLATE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; base-uri 'none'; form-action 'none'">
<title>迎面会车轨迹对比 · TGH Planner</title>
<style>
:root{--ink:#112c39;--muted:#56707a;--paper:#f1f5f5;--line:#d5e0e1;--old:#375d85;--new:#00796b;--red:#c04338;--gold:#dc8513;--mono:"SFMono-Regular",Consolas,"Liberation Mono",monospace;--sans:Inter,-apple-system,BlinkMacSystemFont,"Segoe UI","PingFang SC","Noto Sans CJK SC","Microsoft YaHei",Arial,sans-serif}
*{box-sizing:border-box}
body{margin:0;background:var(--paper);font-family:var(--sans);color:var(--ink);font-size:14px;font-variant-numeric:tabular-nums}
main{max-width:1300px;padding:20px 26px 24px;margin:auto}
header,.row,.controls,.tools,.legend,.eventbar,.chooser,.metrics,.batch,.caption{display:flex;align-items:center}
header{justify-content:space-between;margin-bottom:17px;gap:12px}
.tag{font:600 11px var(--mono);letter-spacing:1.5px;color:var(--new)}
h1{font-size:clamp(23px,2.4vw,31px);line-height:1.35;margin:5px 0 0;font-weight:700;letter-spacing:.01em}
.tools{gap:12px;color:var(--muted);font-size:13px}
button,select{background:white;color:var(--ink);font:600 13px var(--sans);border:1px solid var(--line);border-radius:8px;padding:7px 12px;cursor:pointer;line-height:1.35}
button:hover,select:hover{border-color:#78949c;background:#f3f9fa}
button:focus-visible,select:focus-visible,input:focus-visible,summary:focus-visible{outline:3px solid #248fbb;outline-offset:3px}
button:active{transform:translateY(1px)}
#lang{font-size:12px;white-space:nowrap}
.two{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}
.card,.dock{overflow:hidden;background:#fff;border:1px solid var(--line);border-radius:14px;box-shadow:0 2px 4px rgba(22,59,71,.025)}
.card{--accent:var(--old)}
.card:last-child{--accent:var(--new)}
.batch{justify-content:space-between;padding:14px 18px 11px;gap:6px;flex-wrap:wrap}
h2{display:flex;align-items:center;gap:10px;line-height:1;margin:0;font-weight:680;font-size:18px}
h2::before{content:"";display:inline-block;width:4px;height:18px;border-radius:2px;background:var(--accent)}
#label0,#label1{font-size:11px;font-family:var(--mono);letter-spacing:.09em;color:var(--muted)}
.tally{display:flex;gap:15px;font-size:13px;color:var(--muted);align-items:center}
.tally b{font:700 16px var(--mono);color:var(--ink);margin-left:5px}
.metrics{border-top:1px solid #e7eded;padding:12px 18px;justify-content:space-between;gap:10px}
.metric{display:flex;flex-direction:column;gap:5px}
.metric span,.caption,.legend,.states{font-size:12px;color:var(--muted)}
.metric b{font:600 18px var(--mono);white-space:nowrap}
.metric small{font:500 12px var(--mono);color:var(--muted)}
.result{border-radius:6px;padding:6px 10px;font-weight:650;font-size:13px;line-height:1.4;background:#f1f4f6;color:var(--muted)}
.bad{color:var(--red);background:#fdf0ed}
.good{color:var(--new);background:#e3f6f1}
.map{position:relative;background:#f8fbfc;border-block:1px solid #e7eded}
canvas{width:100%;height:auto;aspect-ratio:16/9.7;display:block}
.states{position:absolute;right:5%;top:13%;display:flex;align-items:center;gap:6px;background:rgba(255,255,255,.92);padding:4px 7px;border:1px solid #dce6e8;border-radius:5px;font:600 11px var(--mono);letter-spacing:.02em}
.stateDot{width:7px;height:7px;display:inline-block;border-radius:50%;background:var(--accent)}
.caption{padding:10px 18px;gap:8px;justify-content:space-between;flex-wrap:wrap}
.caption b{font:600 13px var(--mono);color:var(--ink);white-space:nowrap}
.legend{justify-content:center;gap:20px;flex-wrap:wrap;padding:12px 0 14px}
.legend>span{display:flex;align-items:center;gap:7px}
.legend em{font-style:normal}
.legend i{display:inline-block;flex:0 0 auto}
.car{background:var(--ink);border-radius:3px;width:15px;height:12px;position:relative}
.car::after{content:"";position:absolute;top:3px;left:6px;width:0;height:0;border-block:3px solid transparent;border-left:5px solid white}
.actor{border:1px solid #ac650f;background:#f8b444;width:13px;height:13px;border-radius:50%}
.goal{border:2px solid var(--ink);box-shadow:inset 0 0 0 2px white;background:var(--ink);width:13px;height:13px;border-radius:50%}
.path,.dash{width:24px;border-top:3px solid #486880}
.dash{border-top:2px dashed #698799}
.dock{padding:15px 20px}
.controls{gap:11px}
#play,#home{display:inline-flex;align-items:center;justify-content:center;height:38px}
#play{background:var(--ink);color:white;border-color:var(--ink);gap:8px;min-width:87px}
#play:hover{background:#275160}
#home{padding:8px;width:38px}
svg{width:15px;height:15px;display:block}
.clock{font:600 16px var(--mono);white-space:nowrap;min-width:154px}
.clock small{color:var(--muted);font-size:13px;font-weight:400}
#rate{height:38px;font:600 14px var(--mono);padding-inline:10px}
.rail{flex:1;position:relative;min-width:80px;height:36px;display:flex;align-items:center}
#cursor{appearance:none;-webkit-appearance:none;background:none;width:100%;height:28px;cursor:pointer;z-index:1;margin:0;padding:0;min-width:0}
#cursor::-webkit-slider-runnable-track{background:transparent;height:6px}
#cursor::-moz-range-track{background:transparent;height:6px}
#cursor::-webkit-slider-thumb{appearance:none;-webkit-appearance:none;width:17px;height:17px;background:var(--ink);border:3px solid white;border-radius:50%;box-shadow:0 0 0 1px var(--ink);margin-top:-5.5px}
#cursor::-moz-range-thumb{box-sizing:border-box;width:17px;height:17px;background:var(--ink);border:3px solid white;border-radius:50%;box-shadow:0 0 0 1px var(--ink)}
#track{position:absolute;left:8.5px;right:8.5px;top:15px;height:6px;background:#dee7e9;border-radius:4px}
#fill{position:absolute;inset:0 auto 0 0;background:#577485;border-radius:4px}
#pins i{display:block;position:absolute;height:17px;width:3px;top:-5px;border-radius:2px;transform:translateX(-50%);box-shadow:0 0 0 1px #fff}
.eventbar{margin-top:11px;gap:9px;flex-wrap:wrap}
.eventbar button{font-size:12px;border:1px solid transparent;padding:5px 9px}
.eventbar button:hover{border-color:currentColor}
.eventbar button b{font-family:var(--mono);margin-left:7px}
.eventbar .plain{color:var(--muted);background:var(--paper)}
.eventbar>span{font-size:12px;color:var(--muted)}
.chooser{border-top:1px solid #e5ebec;padding-top:13px;margin-top:13px;gap:14px}
#seedlabel{font-size:13px;font-weight:650;white-space:nowrap}
#seeds{display:grid;grid-template-columns:repeat(20,1fr);gap:5px;flex:1}
#seeds button{font:600 13px var(--mono);height:32px;padding:3px;min-width:0;border-radius:6px}
#seeds [aria-pressed=true]{background:var(--ink);color:white;border-color:var(--ink)}
details{color:var(--muted);font-size:12px;line-height:1.75;margin:14px 4px 0}
summary{cursor:pointer;width:fit-content}
details p{margin:5px 0 0}
#meta{font-family:var(--mono);overflow-wrap:anywhere}
@media(max-width:1030px){
 main{padding:16px}.two{gap:10px}.batch{padding:12px}.metrics,.caption{padding:9px 12px}.caption{gap:5px}.caption b{font-size:12px}.metric b{font-size:16px}.tally{gap:8px}.tally b{font-size:14px}.legend{gap:15px}#label0,#label1{display:none}
 #seeds{grid-template-columns:repeat(10,1fr)}.metrics{flex-wrap:wrap}
}
@media(max-width:770px){
 main{padding:12px}.two{grid-template-columns:1fr}header{margin-bottom:10px}.tools>span{display:none}.controls{flex-wrap:wrap;gap:8px}.rail{flex-basis:100%;order:5;height:30px}#track{top:12px}
 .dock{padding:11px 12px}.chooser{display:block}#seedlabel{display:block;margin-bottom:7px}.legend{font-size:11px;gap:8px 13px;padding:10px}.clock{min-width:0;margin-right:auto}.eventbar{margin-top:3px}.eventbar>span{display:none}
 .metrics{gap:7px}.metric b{font-size:15px}.metric small{font-size:10px}.result{padding:4px 6px}.caption{font-size:11px}
}
@media(max-width:420px){
 .tag{letter-spacing:.6px;font-size:10px}.caption b{font-size:11px}.caption{column-gap:3px}#rate{font-size:12px;padding:4px}#play{min-width:70px;padding:6px}.clock{font-size:14px}.clock small{font-size:11px}
 .tally{font-size:12px}.batch h2{font-size:16px}#seeds{gap:3px}.states{font-size:10px}.caption{text-align:center;justify-content:space-around}
}
</style>
</head>
<body>
<main>
<header>
 <div><div class="tag">TGH PLANNER &nbsp; / &nbsp; C3 + P3 &nbsp; / &nbsp; ONCOMING</div><h1 id="title"></h1></div>
 <div class="tools"><span id="context"></span><button id="lang" type="button">English</button></div>
</header>
<section class="two" id="cards"></section>
<div class="legend" id="legend"></div>
<section class="dock">
 <div class="controls">
  <button id="play" type="button"></button>
  <button id="home" type="button"><svg viewBox="0 0 16 16" fill="currentColor"><path d="M2 2h2v12H2zM14 2L5 8l9 6z"/></svg></button>
  <div class="clock"><span id="elapsed"></span><small id="total"></small></div>
  <div class="rail"><div id="track"><div id="fill"></div><div id="pins"></div></div>
   <input id="cursor" type="range" min="0" step="0.001" value="0"></div>
  <select id="rate"><option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select>
 </div>
 <div id="events" class="eventbar"></div>
 <div class="chooser"><span id="seedlabel"></span><div id="seeds"></div></div>
</section>
<details><summary id="notes"></summary><p id="method"></p><p id="stats"></p><p id="meta"></p></details>
</main>
<script id="data" type="application/json">@@DATA@@</script>
<script>
"use strict";
const el=id=>document.getElementById(id);
const data=JSON.parse(el("data").textContent);
const histories=["#375d85","#00796b"], red="#c04338", ink="#112c39";
let en=false, index=0, runs=[], geom, total=0, time=0, playing=false, last=0, raf;
const L=(cn,eng)=>en?eng:cn;
const batchName=i=>i===0?L("历史批次","Historical"):L("当前复测","Retest");
const fmt=(x,n=2)=>x==null?"—":x.toFixed(n);
const num=i=>String(i).padStart(2,"0");
const safe=s=>String(s).replace(/[&<>"]/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));
function unpack(text, fields) {
  const binary=atob(text), prev=Array(fields).fill(0), rows=[];
  let pos=0;
  while (pos<binary.length) {
    const row=[];
    for (let k=0;k<fields;k++) {
      let bits=0, shift=0, byte;
      do { byte=binary.charCodeAt(pos++); bits|=(byte&127)<<shift; shift+=7; } while(byte&128);
      prev[k]+=(bits>>>1)^-(bits&1);
      row.push(prev[k]/data.scale[k]);
    }
    rows.push(row);
  }
  return rows;
}
function sample(rows,t) {
  let lo=0,hi=rows.length-1;
  while(hi>lo+1) {
    const mid=(hi+lo)>>1;
    if(rows[mid][0]<=t) lo=mid; else hi=mid;
  }
  const a=rows[lo], b=rows[hi], u=Math.min(1,Math.max(0,(t-a[0])/(b[0]-a[0])));
  return [lo,a.map((v,k)=>v+u*(b[k]-v))];
}
function load(i, reset=true) {
  stop();
  index=i;
  const pair=data.pairs[i];geom=pair.geom;
  runs=pair.runs.map(r=>Object.assign({},r,{path:unpack(r.odom,5),actor:unpack(r.truth,3)}));
  total=Math.max(...runs.map(r=>r.end));
  if(reset) time=runs[0].hit==null ? total/2 : runs[0].hit;
  el("cursor").max=total;
  document.documentElement.lang=en?"en":"zh-CN";
  el("lang").textContent=L("English","中文");
  el("title").textContent=L("迎面会车轨迹对比","Oncoming encounter");
  document.title=el("title").textContent+" · TGH Planner";
  el("context").textContent=L("Gazebo 仿真 · 20 对同种子记录","Gazebo simulation · 20 matched seeds");
  el("home").title=L("回到起点","Back to start");
  el("home").setAttribute("aria-label",el("home").title);
  el("cursor").setAttribute("aria-label",L("发出目标后的秒数","Seconds after the goal was sent"));
  el("rate").setAttribute("aria-label",L("回放速度","Playback speed"));
  el("cards").innerHTML=runs.map((r,i)=>{
    const group=data.batches[i], collided=r.collision===true, success=r.arrival!=null;
    const outcome=collided?L("碰撞","Collision"):success?L("到达","Arrived"):safe(r.reason||L("未到达","No arrival"));
    const event=collided?L("首次接触","First contact"):success?L("到达时刻","Arrival"):L("计分结束","End");
    const metric=(label,value,unit)=>'<div class="metric"><span>'+label+'</span><b>'+value+' <small>'+unit+'</small></b></div>';
    return '<article class="card"><div class="batch"><h2>'+batchName(i)+'<span id="label'+i+'">'+(i===0?"HISTORY":"RETEST")+'</span></h2>'+
      '<div class="tally"><span>'+L("到达","Arrived")+'<b>'+group.arrived+'/20</b></span><span>'+L("碰撞","Collisions")+'<b>'+group.contacts+'/20</b></span></div></div>'+
      '<div class="map"><canvas id="map'+i+'" role="img" aria-label="'+batchName(i)+' '+num(index+1)+' · '+outcome+'"></canvas><span class="states"><i class="stateDot"></i><span id="state'+i+'"></span></span></div>'+
      '<div class="metrics"><span class="result '+(collided?"bad":success?"good":"")+'">#'+num(index+1)+' · '+outcome+'</span>'+
      metric(event,fmt(collided?r.hit:success?r.arrival:r.end,3),"s")+
      metric(L("最小净距","Min. clearance"),fmt(r.gap,3),"m")+
      metric(L("行驶距离","Distance"),fmt(r.length),"m")+'</div>'+
      '<div class="caption"><span>'+L("车辆位置","Ego (x, y)")+' <b id="position'+i+'"></b></span><span>'+L("航向","Heading")+' <b id="yaw'+i+'"></b></span><span>'+L("车速","Speed")+' <b id="speed'+i+'"></b></span></div></article>';
  }).join("");
  el("legend").innerHTML=[["car",L("车辆与朝向","Ego and heading")],["actor",L("迎面障碍物","Oncoming obstacle")],["goal",L("目标","Goal")],["path",L("已行驶轨迹","Travelled path")],["dash",L("后续实录","Later samples")]].map(([cls,word])=>'<span><i class="'+cls+'"></i><em>'+word+'</em></span>').join("");
  el("seedlabel").textContent=L("选择种子","Select seed");
  [...el("seeds").children].forEach((b,k)=>{b.setAttribute("aria-pressed",k===index?"true":"false");b.title=L("种子 ","Seed ")+num(k+1);});
  el("events").innerHTML="<span>"+L("跳至事件","Jump to")+"</span>";
  el("pins").innerHTML="";
  runs.forEach((r,i)=>{
    const at=r.hit!=null?r.hit:r.arrival!=null?r.arrival:r.end;
    const label=r.hit!=null?L("首次接触","first contact"):r.arrival!=null?L("到达","arrival"):L("计分结束","end");
    const b=document.createElement("button");b.className=r.hit!=null?"bad":r.arrival!=null?"good":"plain";
    b.innerHTML=batchName(i)+" · "+label+"<b>"+fmt(at,3)+" s</b>";
    b.onclick=()=>seek(at);el("events").appendChild(b);
    const pin=document.createElement("i");pin.style.left=100*at/total+"%";
    pin.style.background=r.hit!=null?red:histories[i];el("pins").appendChild(pin);
  });
  el("notes").textContent=L("数据来源、采样与统计口径","Sources, sampling and scoring");
  const offset=geom.offset.join(", "), body=geom.body.join(" × ");
  el("method").textContent=L(
    "以各次发送目标的 t₀ 为零点。矩形按里程计位置和航向绘制，车身尺寸 "+body+" m。圆形障碍物半径 "+geom.radius+" m，取 Gazebo 真值减去场景偏移 ("+offset+") m。两侧等比例，单位为米。游标在相邻采样间线性插值，先结束的一侧停在最后一个计分时刻。虚线仅用于回看。碰撞、到达和全程最小净距均取自 score.json，负值表示重叠。图中时间不含失败罚时。",
    "Time starts at the goal command in each run. The "+body+" m body uses odometry position and yaw. The obstacle has a "+geom.radius+" m radius. Gazebo truth is shifted by subtracting ("+offset+") m. Both views use the same metric scale and linear interpolation. Each run freezes at its scoring endpoint. Dashed paths show later recorded samples. Outcomes and minimum clearance come from score.json. Negative clearance indicates overlap. Penalty time is excluded from playback.");
  el("stats").textContent=data.batches.map((b,i)=>batchName(i)+" · "+L("完整记录 ","Complete ")+b.complete+"/20 · "+L("碰撞未知 ","Unknown collision ")+b.unknown+" · "+L("成功用时中位数 ","Median arrival ")+(b.median==null?"—":fmt(b.median,3)+" s")).join("    /    ");
  el("meta").textContent=runs.map((r,i)=>data.batches[i].name+"/oncoming-"+num(index+1)+"-C3_P3 · "+r.version+" · t₀ "+fmt(r.origin,3)+" s · odom "+r.n[0]+" · truth "+r.n[1]).join("    /    ");
  showPlay();render();
}
function draw(i) {
  const canvas=el("map"+i), rect=canvas.getBoundingClientRect(), dpr=Math.max(1,window.devicePixelRatio||1);
  const w=rect.width,h=rect.height;
  if(w<1||h<1)return;
  const width=Math.round(w*dpr),height=Math.round(h*dpr);
  if(canvas.width!==width||canvas.height!==height){canvas.width=width;canvas.height=height;}
  const c=canvas.getContext("2d"); c.setTransform(width/w,0,0,height/h,0,0);
  c.clearRect(0,0,w,h);
  const r=runs[i],t=Math.min(time,r.end), accent=histories[i];
  const [k,car]=sample(r.path,t),obstacle=sample(r.actor,t)[1];
  const minX=Math.min(...geom.walls.map(q=>q[0]-q[2]/2)),maxX=Math.max(...geom.walls.map(q=>q[0]+q[2]/2));
  const minY=Math.min(...geom.walls.map(q=>q[1]-q[3]/2)),maxY=Math.max(...geom.walls.map(q=>q[1]+q[3]/2));
  const scale=Math.min((w-46)/(maxX-minX),(h-36)/(maxY-minY));
  const X=x=>w/2+(x-(minX+maxX)*.5)*scale+4, Y=y=>h/2-(y-(minY+maxY)*.5)*scale-4;
  function line(x1,y1,x2,y2,color,size=1) {
    c.beginPath();c.moveTo(x1,y1);c.lineTo(x2,y2);c.strokeStyle=color;c.lineWidth=size;c.stroke();
  }
  function text(str,x,y,color=ink,align="center",size=11,bold=500) {
    c.fillStyle=color;c.textAlign=align;c.textBaseline="middle";
    c.font=bold+" "+size+'px "Segoe UI","Noto Sans CJK SC","Microsoft YaHei",sans-serif';c.fillText(str,x,y);
  }
  function circle(x,y,r,bg,border=null,size=1){
    c.beginPath();c.arc(x,y,r,0,2*Math.PI);if(bg){c.fillStyle=bg;c.fill();}
    if(border){c.strokeStyle=border;c.lineWidth=size;c.stroke();}
  }
  c.fillStyle="#fff";c.fillRect(X(minX),Y(maxY),scale*(maxX-minX),scale*(maxY-minY));
  for(let x=Math.ceil(minX);x<=maxX;x++){
    line(X(x),Y(minY),X(x),Y(maxY),x===0?"#c6d6db":"#e7edef");
    if(x%2===0)text(String(x),X(x),Y(minY)+11,"#647e87","center",10);
  }
  for(let y=Math.ceil(minY);y<=maxY;y++){
    line(X(minX),Y(y),X(maxX),Y(y),y===0?"#c6d6db":"#e7edef");
    if(y%2===0)text(String(y),X(minX)-6,Y(y),"#647e87","right",10);
  }
  text("m",X(maxX),Y(minY)+11,"#647e87","right",10);
  for(const [x,y,dx,dy] of geom.walls) {
    c.fillStyle="#afc1c8";c.fillRect(X(x-dx/2),Y(y+dy/2),dx*scale,dy*scale);
  }
  c.lineCap="round";c.lineJoin="round";
  const sx=X(r.path[0][1]),sy=Y(r.path[0][2]),gx=X(geom.goal[0]),gy=Y(geom.goal[1]);
  function trace(end, dashed) {
    c.save();c.strokeStyle=accent;c.globalAlpha=dashed ? .55 : 1;
    c.lineWidth=dashed?2:3;c.setLineDash(dashed?[5,5]:[]);
    c.beginPath();c.moveTo(sx,sy);
    for(let j=1;j<=end;j++) c.lineTo(X(r.path[j][1]),Y(r.path[j][2]));
    if(!dashed)c.lineTo(X(car[1]),Y(car[2]));
    c.stroke();c.restore();
  }
  trace(r.path.length-1,true);trace(k,false);
  circle(sx,sy,4,"white",ink,1.5);
  circle(gx,gy,7,"white",ink,1.6);circle(gx,gy,3,ink);
  const lift=Math.max(22,.68*scale);
  text(L("起点","Start"),sx,sy-lift,ink,"center",w<410?10:12,600);
  text(L("目标","Goal"),gx,gy-lift,ink,"center",w<410?10:12,600);
  if(r.hit!=null && t>=r.hit-1e-6) {
    const cp=sample(r.path,r.hit)[1], x=X(cp[1]),y=Y(cp[2]);
    circle(x,y,.42*scale,"rgba(192,67,56,.09)",red,1.5);
    line(x,y-.42*scale,x,y-1.23*scale,red,1.1);
    circle(x,y-1.23*scale,2.5,red);
    text(L("首次接触","First contact")+"  "+fmt(r.hit,3)+" s",x,y-1.23*scale-12,red,"center",w<440?10:12,650);
  }
  const ax=X(obstacle[1]),ay=Y(obstacle[2]),ar=geom.radius*scale;
  circle(ax,ay,ar,"#f9b44a","#94570b",1.5);
  circle(ax,ay,ar*.48,null,"#fff4d4",1.3);
  circle(ax,ay,1.6,"#92560b");
  const body=geom.body[0]*scale,breadth=geom.body[1]*scale;
  c.save();c.translate(X(car[1]),Y(car[2]));c.rotate(-car[3]);
  c.fillStyle=accent;c.fillRect(-body/2,-breadth/2,body,breadth);
  c.strokeStyle=ink;c.lineWidth=1;c.strokeRect(-body/2,-breadth/2,body,breadth);
  c.fillStyle="white";c.beginPath();c.moveTo(.34*body,0);c.lineTo(-.21*body,-.31*breadth);
  c.lineTo(-.09*body,0);c.lineTo(-.21*body,.31*breadth);c.closePath();c.fill();c.restore();
  const mode=r.states.filter(v=>v[0]<=t).pop();
  el("state"+i).textContent=t>=r.end-1e-6?L("已停帧","END")+" · "+fmt(r.end,3)+" s":mode?mode[1]:"—";
  const fixed=x=>fmt(Math.abs(x)<.005?0:x);
  el("position"+i).textContent="("+fixed(car[1])+", "+fixed(car[2])+") m";
  el("yaw"+i).textContent=fmt(Math.abs(car[3])<.00085 ? 0 : Math.atan2(Math.sin(car[3]),Math.cos(car[3]))*180/Math.PI,1)+"°";
  el("speed"+i).textContent=fixed(car[4])+" m/s";
}
function showPlay() {
  const label=playing?L("暂停","Pause"):time>=total?L("重播","Replay"):L("播放","Play");
  el("play").innerHTML='<svg viewBox="0 0 16 16" fill="currentColor"><path d="'+(playing?"M3 2h4v12H3zM9 2h4v12H9z":"M3 1l12 7-12 7z")+'"/></svg>'+label;
}
function render() {
  el("cursor").value=time;el("elapsed").textContent=fmt(time,3);
  el("total").textContent=" / "+fmt(total,3)+" s";
  el("fill").style.width=100*time/total+"%";draw(0);draw(1);
}
function stop(){playing=false;cancelAnimationFrame(raf);showPlay();}
function seek(t){stop();time=Math.min(total,Math.max(0,t));render();showPlay();}
function frame(now) {
  if(!playing)return;
  time=Math.min(total,time+Math.max(0,now-last)*Number(el("rate").value)/1000);last=now;
  render();if(time>=total)stop();else raf=requestAnimationFrame(frame);
}
function toggle(){
  if(playing){stop();return;}
  if(time>=total) time=0;
  playing=true;last=performance.now();showPlay();raf=requestAnimationFrame(frame);
}
el("cursor").oninput=e=>seek(Number(e.target.value));
el("home").onclick=()=>seek(0);
el("play").onclick=toggle;
el("lang").onclick=()=>{en=!en;load(index,false);};
data.pairs.forEach((pair,i)=>{
  const b=document.createElement("button");b.textContent=num(i+1);b.onclick=()=>load(i);el("seeds").appendChild(b);
});
window.addEventListener("resize",render);
document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
document.addEventListener("keydown",e=>{
  if(e.target.matches("select,input,button,summary")||e.ctrlKey||e.metaKey||e.altKey)return;
  if(e.code==="Space"){e.preventDefault();toggle();}
  if(e.key==="ArrowLeft"||e.key==="ArrowRight"){
    e.preventDefault();seek(time+(e.key==="ArrowLeft"?-.1:.1));
  }
});
load(0);
</script>
</body></html>
'''

if __name__ == "__main__":
    main()

