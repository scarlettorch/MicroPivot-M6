"""Build a self-contained, offline view of a replay_v1.py simulator report."""

import argparse
import json
import math
from pathlib import Path


def require(condition):
    if not condition:
        raise ValueError(
            "需要 replay_v1.py 生成的完整仿真报告，含三段轨迹和被拒的 5 mm 请求"
        )


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def vector(values):
    require(isinstance(values, list) and len(values) == 6 and all(map(number, values)))
    return [round(x, 9) for x in values]


def timeline(data):
    """Keep sampled poses and summary values only, never the command stream."""
    start, final, moves = data["start"], data["final"], data["moves"]
    require(
        data["source"] == "simulator"
        and data["profile"] == "m6-v1-virtual"
        and data["actuation"] is False
        and data["zone"] == "example_only"
        and isinstance(data["snapshot"], str)
        and data["sample_ms"] == 5
        and data["trace_ms"] == 50
        and start["at_ms"] == 0
        and start["locked"] is True
        and final["locked"] is True
        and final["enabled"] is False
        and len(moves) == 3
    )
    q, tcp = vector(start["q_deg"]), vector(start["tcp"])
    reject = data["rejected"]
    require(reject["ok"] is False and reject["error"] == "line_failed")
    require(
        any(
            req.get("op") == "PLAN"
            and row.get("reply") == reject
            and req["args"]["kind"] == "MOVEL"
            and math.dist(req["args"]["xyz_mm"], [tcp[0], tcp[1], tcp[2] + 5]) < 1e-6
            for row in data["transactions_without_heartbeats_or_state_events"]
            if (req := row.get("request"))
        )
    )
    frames = [[0, q, None, tcp]]
    segments = []
    for kind, move in zip(("MOVEL", "MOVEP", "MOVEJ"), moves, strict=True):
        target = move["target"]
        require(target["kind"] == kind)
        prev = frames[-1][3]
        if kind == "MOVEL":
            require(
                "rpy_deg" not in target
                and math.dist(target["xyz_mm"], [prev[0], prev[1], prev[2] + 1]) < 1e-6
            )
        elif kind == "MOVEP":
            require(
                math.dist(target["xyz_mm"], prev[:3]) < 1e-6
                and math.dist(target["rpy_deg"], [prev[3], prev[4], prev[5] + 0.25])
                < 1e-6
            )
        else:
            require(math.dist(target["q_deg"], q) < 1e-6)
        begin = frames[-1][0]
        for row in move["trace"]:
            require(
                row["at_ms"] == frames[-1][0] + data["trace_ms"]
                and row["fault"] is None
            )
            frames.append(
                [
                    row["at_ms"],
                    vector(row["q_deg"]),
                    vector(row["target_deg"]),
                    vector(row["tcp"]),
                ]
            )
        end = frames[-1][0]
        steps = move["transitions"]
        require(
            end > begin
            and end - begin == move["elapsed_ms"]
            and [step["status"] for step in steps]
            == ["ACCEPTED", "RUNNING", "SETTLING", "DONE"]
            and steps[0]["at_ms"] == begin
            and steps[-1]["at_ms"] == end
            and begin < steps[2]["at_ms"] <= end
        )
        metrics = [
            move[k]
            for k in (
                "tcp_error_mm",
                "angle_error_deg",
                "max_tracking_deg",
                "peak_speed_deg_s",
            )
        ]
        require(all(number(x) and x >= 0 for x in metrics))
        segments.append([kind, begin, steps[2]["at_ms"], end, *metrics])
    require(frames[-1][0] == final["at_ms"])
    return dict(frames=frames, segments=segments, snapshot=data["snapshot"])


PAGE = r"""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; base-uri 'none'; form-action 'none'">
<title>MicroPivot M6 · 六轴仿真回放</title>
<style>
*{box-sizing:border-box}
:root{--ink:#163245;--teal:#006f69;--faint:#526c7d;--line:#d9e5e9;--blue:#315fa9}
body{margin:0;color:var(--ink);background:#f0f5f6;font:15px/1.6 system-ui,sans-serif;font-variant-numeric:tabular-nums}
main,header>div{width:min(1180px,94%);margin:auto}
header{background:#102d40;color:white;padding:22px 0}
.row{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.brand{font-size:17px;letter-spacing:.02em}header b{color:#71e1d1}
.badge{font-size:13px;font-weight:600;border-radius:6px;background:#29495c;padding:4px 10px;color:#dbf1f4}
h1{font-size:clamp(22px,3vw,31px);margin:13px 0 4px;line-height:1.35}
h2{font-size:17px;margin:0}p{margin:0}header p{color:#d0e2eb;font-size:14px}
small,footer,.sub{color:var(--faint);font-size:13px}
.warn{margin:16px 0;background:#fff2db;color:#79451a;padding:11px 16px;border-radius:10px;font-size:14px}
.warn b{margin-right:12px}code{font-family:monospace}
button,select{cursor:pointer;padding:8px 14px;font:inherit;border:1px solid var(--line);border-radius:8px;color:inherit;background:white}
button:hover{background:#eef8f7}button:focus-visible,select:focus-visible,input:focus-visible{outline:3px solid #368bcb;outline-offset:1px}
button[aria-pressed=true]{background:#e6f7f3;color:#005d58;border-color:#31887f}
#segments,.panel{display:grid;gap:14px}#segments{grid-template-columns:repeat(3,1fr)}
.card,.segment{border:1px solid var(--line);border-radius:14px;background:white;min-width:0;padding:16px}
.segment{text-align:left;display:block;font-size:14px}
.segment strong{font-size:17px}.segment b{font:600 13px monospace;color:var(--teal)}
.segment .sub{display:flex;justify-content:space-between;gap:5px}
.segment .metrics{display:grid;grid-template-columns:1fr 1fr;gap:6px;margin-top:10px;color:var(--ink)}
.metrics span{display:block;font-size:12px;color:var(--faint)}
#controls{display:flex;align-items:center;gap:10px;margin:14px 0;flex-wrap:wrap}
#play{background:var(--teal);color:white;min-width:105px;border:0}
#time{min-width:116px;font:600 14px monospace;text-align:right}#phase{font-size:13px;color:var(--teal);min-width:96px}
#seek{min-width:0;flex:1;accent-color:var(--teal);height:28px;cursor:pointer;margin:0}
.panel{grid-template-columns:minmax(0,1.16fr) minmax(0,1fr)}
#chart{display:block;width:100%;height:236px;margin:8px 0;cursor:crosshair;touch-action:pan-y}
#metric{font-size:14px;max-width:100%;padding:5px}
#legend{font-size:14px;color:var(--teal);min-height:24px;font-weight:600}
#tcp{display:grid;grid-template-columns:repeat(3,1fr);gap:7px;margin-top:10px}
#tcp>div{background:#f4f8f9;padding:6px 9px;border-radius:6px}#tcp span{display:block;font-size:12px;color:var(--faint)}
#joints{width:100%;border-collapse:collapse;margin:8px 0 10px}
th,td{text-align:right;padding:8px 3px;border-bottom:1px solid var(--line);white-space:nowrap}
th{font-size:12px;color:var(--faint);font-weight:500}
th:first-child,td:first-child{text-align:left}
td button{font:600 14px system-ui;padding:5px 10px;color:var(--teal)}
tr.chosen{background:#f0faf7}
footer{padding:16px 0 26px;overflow-wrap:anywhere}
@media(max-width:880px){
 .panel{grid-template-columns:1fr}.segment,.card{padding:12px}.segment strong{font-size:15px}
 #segments{gap:8px}.segment .metrics{grid-template-columns:1fr 1fr;font-size:12px}
}
@media(max-width:670px){
 header{padding:14px 0}.brand{font-size:15px}.badge{font-size:12px}header p,.warn{font-size:13px}
 .warn{margin:10px 0;padding:8px 11px}
 #segments{grid-template-columns:1fr;gap:6px}
 .segment{padding:9px 11px}.segment .metrics{display:flex;flex-wrap:wrap;gap:1px 14px;margin-top:3px}
 .metrics span{display:inline;margin-right:5px}
 #controls{gap:6px;margin:10px 0}#seek{order:5;flex-basis:100%}#phase{order:6}
 #play,select{padding:6px 10px}#play{min-width:92px}
 #time{margin-left:auto;font-size:13px}.panel{gap:10px}#chart{height:180px}
 th,td{font-size:clamp(10px,3vw,13px);padding:7px 1px}td button{font-size:12px;padding:6px}
 #tcp>div{font-size:13px;padding:5px}#legend{font-size:13px}
}
</style>
<header><div><div class="row"><strong class="brand">MicroPivot <b>M6</b></strong>
<span class="badge">MuJoCo　/　离线回放</span></div>
<h1>六轴仿真 · 从实测姿态出发</h1>
<p>起始关节角来自实机记录。三段动作均由仿真执行，使用示例工作区。实机未运动，结果不能用于现场安全放行。</p>
</div></header>
<main>
<div class="warn"><b>5 mm 上抬已拒绝</b>保持朝向的直线规划失败（<code>line_failed</code>），该请求未进入执行阶段。下方为另外三段完成的仿真动作。</div>
<div id="segments" aria-label="点击查看各段终点"></div>
<div class="card" id="controls">
<button id="play" type="button">播放回放</button>
<select id="speed" aria-label="播放速度"><option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select>
<input id="seek" type="range" min="0" step="1" value="0" aria-label="拖动仿真时间轴">
<output id="time"></output><span id="phase"></span>
</div>
<div class="panel">
<section class="card">
<div class="row"><h2>仿真轨迹</h2><select id="metric" aria-label="选择轨迹">
<option value="z">TCP 高度变化 · mm</option><option value="yaw">TCP 偏航变化 · °</option>
<option value="joint">关节目标与跟踪 · °</option><option value="error">关节跟踪误差 · °</option>
</select></div>
<canvas id="chart" role="img" aria-label="拖动轨迹图定位，或用键盘调整上方时间轴"></canvas>
<div id="legend"></div>
<div id="tcp"></div>
</section>
<section class="card">
<div class="row"><h2>六轴关节　<small>单位 °</small></h2><small>选择轴号查看曲线</small></div>
<table id="joints"><thead><tr><th>轴</th><th>仿真角</th><th>相对起点</th><th>目标增量</th><th>跟踪误差</th></tr></thead><tbody></tbody></table>
<p class="sub">角度增量均以整次回放的起点为基准。跟踪误差为仿真角减去当前目标角。首帧尚无目标。末端的 XYZ 使用基座坐标，Rx、Ry、Rz 为欧拉角。</p>
</section></div>
<footer>回放采样间隔 50 ms，峰值统计间隔 5 ms，分段时长包含稳定等待。选中动作卡片可定位到该段终点。虚拟控制器最终已锁定。<br>实测起点文件　<span id="source"></span></footer>
</main>
<script>
const {frames:F,segments:S,snapshot}=__DATA__;
const $=id=>document.getElementById(id), seek=$("seek"), metric=$("metric"), play=$("play"), chart=$("chart");
const ctx=chart.getContext("2d"), last=F.length-1, duration=F[last][0];
const num=(x,n=4)=>x===null?"—":(Math.abs(x)<.5*10**-n?0:x).toFixed(n);
const titles=["定姿上抬 1 mm","偏航增加 0.25°","关节回到起点"];
const labels=["TCP 末点误差","姿态误差","最大跟踪误差","关节峰速"];
let axis=2,index=0,playing=false,token,previous,clock=0;
seek.max=last;
$("source").textContent=snapshot;
const cards=S.map(([kind,begin,settle,end,...values],i)=>{
 const button=document.createElement("button");
 button.type="button";button.className="segment";
 button.innerHTML='<span class="row"><strong>'+titles[i]+'</strong><b>'+kind+' · '+num((end-begin)/1000,2)+' s</b></span>'+
   '<span class="metrics">'+values.map((v,k)=>'<bdi><span>'+labels[k]+'</span>'+(v>0&&v<.000005?"&lt;0.00001":num(v,k===3?4:5))+[" mm","°","°","°/s"][k]+'</bdi>').join("")+'</span>';
 button.onclick=()=>jump(end/50);
 $("segments").append(button);return button;
});
const values=["X · mm","Y · mm","Z · mm","Rx · °","Ry · °","Rz · °"].map(k=>{
 const cell=document.createElement("div"), value=document.createElement("strong");
 cell.innerHTML="<span>"+k+"</span>";cell.append(value);$("tcp").append(cell);return value;
});
const joints=F[0][1].map((_,j)=>{
 const row=$("joints").tBodies[0].insertRow(), key=document.createElement("button");
 key.textContent="J"+(j+1);key.type="button";row.insertCell().append(key);
 key.onclick=()=>{axis=j;if(metric.value!=="error")metric.value="joint";render()};
 return {row,key,cells:Array.from({length:4},()=>row.insertCell())};
});
function point(f){
 const [,q,t,p]=f;
 switch(metric.value){
  case "z":return [p[2]-F[0][3][2]];
  case "yaw":return [p[5]-F[0][3][5]];
  case "joint":return [q[axis]-F[0][1][axis],t&&t[axis]-F[0][1][axis]];
  case "error":return [t&&q[axis]-t[axis]];
 }
}
const inset=66;
function plot(){
 const w=chart.clientWidth,h=chart.clientHeight,r=window.devicePixelRatio||1;
 if(w<=inset+10)return;
 chart.width=Math.round(w*r);chart.height=Math.round(h*r);ctx.scale(r,r);
 const data=F.map(point), a=data.flat().filter(Number.isFinite);
 const low=Math.min(0,...a), high=Math.max(0,...a), spread=Math.max(high-low,.0001);
 const x=i=>inset+(w-inset-10)*i/last,y=v=>h-25-(h-42)*(v-low)/spread;
 ctx.font="12px system-ui";ctx.textAlign="right";ctx.lineWidth=1;
 function line(x0,y0,x1,y1,color){ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(x0,y0);ctx.lineTo(x1,y1);ctx.stroke()}
 for(let i=0;i<=4;i++){
   const v=low+spread*i/4;
   line(inset,y(v),w-10,y(v),"#dae5e8");
   ctx.fillStyle="#506a7b";ctx.fillText(num(v,spread<.1?5:3),inset-8,y(v)+4);
 }
 ctx.textAlign="center";
 for(const ms of [0,...S.map(s=>s[3])]){
   const px=x(ms/50);
   line(px,17,px,h-25,"#ccdce0");
   ctx.fillText(num(ms/1000,2)+" s",Math.min(w-24,px),h-5);
 }
 for(let k=0;k<data[0].length;k++){
   ctx.beginPath();ctx.setLineDash(k?[4,5]:[]);
   ctx.strokeStyle=k?"#315fa9":"#00877e";ctx.lineWidth=k?2:3;
   data.forEach((v,i)=>{if(v[k]!==null)ctx.lineTo(x(i),y(v[k]))});
   ctx.stroke();
 }
 ctx.setLineDash([]);ctx.lineWidth=1.3;
 line(x(index),8,x(index),h-25,"#173146");
 if(data[index][0]!==null){
   ctx.beginPath();ctx.arc(x(index),y(data[index][0]),5,0,Math.PI*2);
   ctx.fillStyle="#fff";ctx.fill();ctx.strokeStyle="#006f69";ctx.lineWidth=3;ctx.stroke();
 }
 const [v,t]=data[index], j="J"+(axis+1);
 $("legend").textContent=metric.value==="joint"?j+" 仿真 "+num(v,5)+"°　┄ 目标 "+num(t,5)+"°":
   metric.value==="error"?j+" 跟踪误差 "+num(v,5)+"°":metric.value==="z"?"ΔZ  "+num(v,5)+" mm":"ΔRz  "+num(v,5)+"°";
}
function render(){
 const [ms,q,t,p]=F[index], part=S.findIndex(s=>ms<=s[3]);
 cards.forEach((b,i)=>b.setAttribute("aria-pressed",i===part));
 seek.value=index;$("time").textContent=num(ms/1000,2)+" / "+num(duration/1000,2)+" s";
 seek.setAttribute("aria-valuetext",num(ms/1000,2)+" 秒");
 $("phase").textContent=ms===0?"起始姿态":S[part][0]+" · "+(ms===S[part][3]?"完成":ms>=S[part][2]?"稳定中":"模拟执行");
 values.forEach((cell,k)=>cell.textContent=num(p[k],4));
 joints.forEach(({row,key,cells},j)=>{
   const active=axis===j&&["joint","error"].includes(metric.value);
   row.classList.toggle("chosen",active);key.setAttribute("aria-pressed",active);
   [q[j],q[j]-F[0][1][j],t&&t[j]-F[0][1][j],t&&q[j]-t[j]].forEach((v,k)=>cells[k].textContent=num(v,k===3?5:4));
 });
 plot();
}
function pause(){
 playing=false;play.textContent="播放回放";cancelAnimationFrame(token);
}
function jump(i){
 pause();index=Math.min(last,Math.max(0,Math.round(i)));render();
}
function frame(now){
 if(!playing)return;
 clock+=(now-previous)*Number($("speed").value);previous=now;
 const i=Math.min(last,Math.floor(clock/50));
 if(index!==i){index=i;render()}
 if(i===last)pause();else token=requestAnimationFrame(frame);
}
play.onclick=()=>{
 if(playing)return pause();
 if(index===last)jump(0);
 playing=true;play.textContent="暂停回放";clock=F[index][0];previous=performance.now();
 token=requestAnimationFrame(frame);
};
seek.oninput=()=>jump(Number(seek.value));metric.onchange=render;
function locate(e){jump(last*(e.clientX-chart.getBoundingClientRect().left-inset)/(chart.clientWidth-inset-10))}
chart.onpointerdown=e=>{chart.setPointerCapture(e.pointerId);locate(e)};
chart.onpointermove=e=>{if(chart.hasPointerCapture(e.pointerId))locate(e)};
window.addEventListener("resize",plot);
document.addEventListener("visibilitychange",()=>{if(document.hidden)pause()});
render();
</script></html>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("html", type=Path)
    args = parser.parse_args()
    try:
        if args.report.suffix.lower() != ".json" or not args.report.is_file():
            parser.error("请选择离线 JSON 文件")
        if args.html.suffix.lower() != ".html":
            parser.error("输出应为 .html 文件")
        payload = timeline(json.loads(args.report.read_text(encoding="utf-8")))
        embedded = json.dumps(payload, allow_nan=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        )
        with args.html.open("x", encoding="utf-8") as out:
            out.write(PAGE.replace("__DATA__", embedded))
    except (
        OSError,
        ValueError,
        KeyError,
        IndexError,
        TypeError,
        AttributeError,
    ) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
