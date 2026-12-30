"""Reproduce the two 2026-12-23 J6 traces offline. No firmware or USB transport."""

from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
STEM = "j6-trace-review-20261223"
CAPTURES = {
    "hold": "7817130e6dd9622bd1135e8d4db2d99de0b79773a32c0c5b223025a04d60c83c",
    "jog": "9897ffc5f07b962932814fcb943f7010753f4322c06047f6afa8a426c5676992",
}
INTERVAL_US = 5000
STEP = math.degrees(25 / 65535)
MIN_JOG_DEG = 0.06
MAX_RETURN_DEG = 0.10

# Compare target fields only. The host executable never links a CAN driver.
CHECK = r"""
#include "wrist_guard.h"
#include <stdio.h>

int main(void) {
    struct m6_dm_axis a = m6_dm_reference[WRIST_J6];
    a.mode = DM_MIT;
    a.mapping = (struct dm_limits){12.5f, 30, 10};
    a.timeout_ticks = 2000;
    const float origin[] = {PM_ORIGINS};
    for (unsigned jog = 0; jog <= 1; jog++) {
        unsigned duration = jog ? WRIST_JOG_MS : WRIST_HOLD_MS;
        for (unsigned ms = 0; ms < duration; ms += 5) {
            uint8_t data[8];
            if (!wrist_pack(&a, origin[jog], jog, ms, data)) return 1;
            unsigned p = (data[0] << 8) | data[1];
            unsigned v = (data[2] << 4) | (data[3] >> 4);
            unsigned kp = ((data[3] & 15) << 8) | data[4];
            unsigned kd = (data[5] << 4) | (data[6] >> 4);
            unsigned t = ((data[6] & 15) << 8) | data[7];
            if (v != 2047 || t != 2047 || kp != 65 || kd != 122) return 2;
            printf("%u %u\n", jog, p);
        }
    }
}
"""


def load_capture(trial):
    name = f"j6-trace-{trial}-20261223.json"
    raw = (DOCS / name).read_bytes()
    if hashlib.sha256(raw).hexdigest() != CAPTURES[trial]:
        raise ValueError(f"归档与本次试验不符 {name}")
    return json.loads(raw)


def expected_codes(captures):
    # wrist.c uses the index on a nominal 5 ms grid. t_us is recorded later,
    # after the target transfer and reply. It does not drive wrist_pack.
    origins = [captures[k]["trace"]["samples"][0]["pm0_rad"] for k in ("hold", "jog")]
    source = CHECK.replace("PM_ORIGINS", ", ".join(f"{v:.8f}f" for v in origins))
    with tempfile.TemporaryDirectory() as folder:
        exe = Path(folder) / "review"
        subprocess.run(
            [
                "cc",
                "-std=c11",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-Imotor",
                "-I../../VectorSpin/src",
                "motor/wrist_guard.c",
                "motor/dm.c",
                "../../VectorSpin/src/damiao_protocol.c",
                "-x",
                "c",
                "-",
                "-lm",
                "-o",
                exe,
            ],
            input=source,
            text=True,
            cwd=ROOT,
            check=True,
            timeout=15,
        )
        lines = subprocess.check_output(
            [exe], stdin=subprocess.DEVNULL, text=True, timeout=3
        )
    result = {"hold": [], "jog": []}
    for line in lines.splitlines():
        jog, code = map(int, line.split())
        result["jog" if jog else "hold"].append(code)
    return result


def review(trial, capture, expected):
    trace = capture["trace"]
    rows = trace["samples"]
    result = trace["result"]
    if len(rows) != len(expected) or len(rows) != {"hold": 60, "jog": 160}[trial]:
        raise ValueError("周期数不符")
    if result["trial"] != trial or not result["disabled"]:
        raise ValueError("试验轮次或停机记录异常")
    if any(p["axes"][5]["pvt_max"] != [12.5, 30, 10] for p in capture["post"]):
        raise ValueError("J6 量程不符")

    pm0, xout0 = rows[0]["pm0_rad"], rows[0]["xout0_rad"]
    samples = []
    for i, (row, code) in enumerate(zip(rows, expected, strict=True)):
        t = row["t_us"]
        if (
            row["trial"],
            row["index"],
            row["count"],
            row["pm0_rad"],
            row["xout0_rad"],
        ) != (trial, i, len(rows), pm0, xout0):
            raise ValueError(f"周期或基准异常 {trial} #{i}")
        if not i * INTERVAL_US <= t < (i + 1) * INTERVAL_US:
            raise ValueError(f"回包时间异常 {trial} #{i}")
        if row["target_code"] != code:
            raise ValueError(f"wrist_pack 目标码不符 {trial} #{i}")
        # Replies are stored after floating point decoding, so infer the nearest code.
        mit = row["mit_rad"]
        torque = row["torque_nm"]
        samples.append(
            {
                "t_us": t,
                "target_code": code,
                "target_deg": round(math.degrees(code * 25 / 65535 - 12.5 - pm0), 8),
                "mit_code": round((mit + 12.5) * 65535 / 25),
                "mit_deg": round(math.degrees(mit - pm0), 8),
                "xout_deg": round(math.degrees(row["xout_rad"] - xout0), 8),
                "torque_code": round((torque + 10) * 4095 / 20),
                "torque_nm": torque,
            }
        )

    times = [s["t_us"] for s in samples]
    gaps = [b - a for a, b in zip(times, times[1:])]
    xout = [s["xout_deg"] for s in samples]
    maximum = max(0.0, max(xout))
    unresolved = trial == "jog" and maximum < MIN_JOG_DEG
    within_return = abs(xout[-1]) <= MAX_RETURN_DEG
    if (
        abs(maximum - result["peak_deg"]) > 0.000006
        or not within_return
        or (trial == "hold" and max(map(abs, xout)) > MAX_RETURN_DEG)
    ):
        raise ValueError("XOUT 峰值或回位与本次记录不符")
    if result["reason"] != ("response_unresolved" if unresolved else "complete"):
        raise ValueError("记录判据不符")

    levels = sorted(set(expected))
    by_code = {}
    for code in levels:
        group = [s["torque_nm"] for s in samples if s["target_code"] == code]
        by_code[str(code)] = {
            "n": len(group),
            "mean_nm": round(statistics.mean(group), 9),
        }
    return {
        "archive": f"j6-trace-{trial}-20261223.json",
        "sha256": CAPTURES[trial],
        "closed_at": capture["panel"]["closed_at"],
        "controller": result,
        "pm0_rad": pm0,
        "xout0_rad": xout0,
        "verified_targets": len(samples),
        "first_last_us": [times[0], times[-1]],
        "interval_range_us": [min(gaps), max(gaps)],
        "target_code_range": [levels[0], levels[-1]],
        "target_span_deg": round((levels[-1] - levels[0]) * STEP, 8),
        "mit_code_counts": dict(
            sorted(Counter(str(s["mit_code"]) for s in samples).items())
        ),
        "torque_by_target_code": by_code,
        "min_max": {
            key: [min(s[key] for s in samples), max(s[key] for s in samples)]
            for key in ("target_deg", "mit_deg", "xout_deg", "torque_nm")
        },
        "xout_last_target_deg": xout[-1],
        "xout_peak_index": xout.index(max(xout)),
        "xout_peak_t_us": times[xout.index(max(xout))],
        "jog_peak_reached": not unresolved if trial == "jog" else None,
        "samples": samples,
    }


def response_detail(jog):
    """Describe the recorded response. No independent angle reference was logged."""
    frames = jog["samples"]
    edge = 100_000 // INTERVAL_US
    ends = frames[:edge] + frames[-edge:]
    top = [s for s in frames if s["target_code"] == jog["target_code_range"][1]]
    baseline = statistics.mean(s["xout_deg"] for s in ends)
    midpoint = statistics.mean(s["xout_deg"] for s in top)
    # Gain and zero setpoint codes checked in the C replay. The drive's actual
    # internal position and velocity at torque calculation time were not captured.
    kp, kd = 65 * 500 / 4095, 122 * 5 / 4095
    estimate = kp * math.radians(top[0]["target_deg"]) - kd * 30 / 4095 - 10 / 4095
    return {
        "edge_frames_per_end": edge,
        "top_frames": len(top),
        "edge_xout_mean_deg": round(baseline, 8),
        "top_xout_mean_deg": round(midpoint, 8),
        "mean_difference_deg": round(midpoint - baseline, 8),
        "peak_to_peak_deg": round(max(s["xout_deg"] for s in frames)
                                  - min(s["xout_deg"] for s in frames), 8),
        "stationary_estimate_nm": round(estimate, 8),
        "assumption": "假设转子折算角保持在 PM₀，速度为零，按量化后的 MIT 给定估算最高目标码对应的转矩。不是实测值或转矩上限。",
    }


def build_report():
    captures = {trial: load_capture(trial) for trial in CAPTURES}
    codes = expected_codes(captures)
    trials = {k: review(k, captures[k], codes[k]) for k in CAPTURES}
    return {
        "date": "2026-12-23",
        "mode": "offline",
        "time": "横轴使用 MIT 回包后记录的 t_us。XOUT 稍后读取，共用本周期横坐标，未记录独立时间。",
        "method": "wrist_pack 按周期序号 × 5 ms 复算目标码。目标和 MIT 减去 PM0，XOUT 减去 XOUT0。MIT 回复码由解码值反推。",
        "torque": "曲线只含即时 MIT 转矩读数，主控 peak_nm 还包括后续 STATUS。转矩不等于实测电流。",
        "position_step_deg": round(STEP, 10),
        "jog_min_peak_deg": MIN_JOG_DEG,
        "return_limit_deg": MAX_RETURN_DEG,
        "zero_request": {
            "code": 2047,
            "velocity_rad_s": -30 / 4095,
            "feedforward_nm": -10 / 4095,
        },
        "trials": trials,
        "response_detail": response_detail(trials["jog"]),
    }


PAGE = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'">
<title>MicroPivot M6 · J6 实机记录复核</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f3f6f8;color:#183043;font:15px/1.6 system-ui,"Noto Sans CJK SC",sans-serif;
font-variant-numeric:tabular-nums;--target:#2359b1;--mit:#ab5000;--out:#007964;--tau:#773fb3;--fault:#b32a35}
main{max-width:1160px;margin:auto;padding:24px}
header,.row,nav,.legend{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
header,.row{justify-content:space-between}
h1,h2,p{margin:0}h1{font-size:25px;letter-spacing:.02em}h2{font-size:16px}
small,#clock,footer,.note{font-size:13px;color:#50697a}
button{font:inherit;border:1px solid #ccd6e0;background:white;border-radius:7px;
padding:5px 15px;color:inherit;cursor:pointer}
button[aria-pressed=true]{color:white;background:#173856;border-color:#173856}
section{background:white;border:1px solid #d8e0e7;border-radius:12px;margin-top:15px;padding:16px 20px}
#verdict{border-left:4px solid var(--status);background:#fff;line-height:1.7;padding:10px 16px}
#verdict strong{color:var(--status)}
#verdict p{font-size:14px}
.legend{gap:16px;font-size:13px}
label{cursor:pointer;white-space:nowrap}
label input{vertical-align:-2px;accent-color:currentColor;color:inherit;margin:0 5px 0 0}
#values{display:grid;grid-template-columns:repeat(5,1fr);margin-top:8px;gap:3px}
#values b{display:block;font-size:18px;font-weight:600}
#values div{font-size:13px;line-height:1.5}
svg{display:block;width:100%;overflow:visible;touch-action:pan-y;cursor:crosshair;font:12px system-ui,sans-serif}
#angles{height:250px}#torque{height:142px}#cursor{margin:8px 0 14px;width:100%;accent-color:#29445c}
.plot{padding-bottom:12px}
.notes{display:grid;grid-template-columns:1fr 1fr;gap:6px 24px;font-size:14px}
.notes h2{margin-bottom:5px}.notes p{margin-bottom:6px}
footer{padding:12px 0;overflow-wrap:anywhere}
@media(max-width:720px){main{padding:12px}section{padding:12px}h1{font-size:21px}
#values{grid-template-columns:repeat(2,1fr);gap:6px}#values div:first-child{grid-column:1/-1}
#values b{font-size:16px;display:inline;margin-left:6px}
.legend{gap:8px}.notes{display:block}.notes h2{margin-top:8px}#angles{height:220px}}
@media print{body{background:white}main{padding:0}section{break-inside:avoid}#cursor{display:none}}
</style>
<main>
<header>
<div><small>MICROPIVOT M6　/　2026.12.23　/　离线只读</small><h1>J6 实机记录复核</h1></div>
<nav aria-label="试验记录">
<button id="hold" aria-pressed="false">原位保持</button><button id="jog" aria-pressed="true">往返试验</button>
</nav>
</header>
<section id="verdict" aria-live="polite"></section>
<section id="detail">
<h2>这次有没有动</h2><p id="window"></p><p id="estimate"></p>
</section>
<section class="plot">
<div class="row"><h2>相对角度 · °</h2>
<div class="legend">
<label style="color:var(--target)"><input type="checkbox" checked id="target_deg">目标 − PM₀</label>
<label style="color:var(--mit)"><input type="checkbox" checked id="mit_deg">MIT − PM₀</label>
<label style="color:var(--out)"><input type="checkbox" checked id="xout_deg">XOUT − XOUT₀</label>
</div></div>
<svg id="angles" role="img" aria-label="相对角度曲线和试验判据"></svg>
<div class="row"><h2 style="color:var(--tau)">MIT 回复转矩 · N·m</h2><span id="clock"></span></div>
<svg id="torque" role="img" aria-label="MIT 回复转矩曲线"></svg>
<div class="row note"><span>沿曲线移动或用滑块逐帧查看</span><span>回包时间 / ms</span></div>
<div id="values"></div>
<input type="range" min="0" step="1" id="cursor" aria-label="选择试验帧">
<p class="note" id="timing"></p>
</section>
<section class="notes">
<div><h2>位置与判据</h2><p id="position"></p><p id="result"></p></div>
<div><h2>转矩与编码</h2><p id="effect"></p><p id="zero"></p></div>
</section>
<footer id="source"></footer>
</main>
<script type="application/json" id="data">REPORT_JSON</script>
<script>
"use strict";
const $ = id => document.getElementById(id);
const report = JSON.parse($("data").textContent);
const sign = (n,d=5) => (n>0?"+":"") + n.toFixed(d);
const colors = {target_deg:"var(--target)",mit_deg:"var(--mit)",xout_deg:"var(--out)",torque_nm:"var(--tau)"};
let trial, record, rows;
const slider = $("cursor");
const left=54, right=16;
function draw(id, keys, ticks, digits, limits) {
  const svg=$(id), width=svg.clientWidth, height=svg.clientHeight, last=rows.length*5;
  const x=ms=>left+(width-left-right)*ms/last;
  const y=n=>height-27-(height-41)*(n-ticks[0])/(ticks.at(-1)-ticks[0]);
  const text=(xx,yy,s,anchor="end",fill="#546977")=>
    `<text x="${xx}" y="${yy}" text-anchor="${anchor}" fill="${fill}">${s}</text>`;
  const line=(x0,y0,x1,y1,c="#e1e8ed",dash="")=>
    `<line x1="${x0}" x2="${x1}" y1="${y0}" y2="${y1}" stroke="${c}" stroke-dasharray="${dash}"/>`;
  let html="";
  const step=(last===800?100:50)*(width<480?2:1);
  for(let ms=0;ms<=last;ms+=step) {
    html+=line(x(ms),14,x(ms),height-27)+text(x(ms),height-7,ms,"middle");
  }
  for(const n of ticks) {
    html+=line(left,y(n),width-right,y(n),n===0?"#9aacb9":"#e1e8ed")+text(left-7,y(n)+4,n.toFixed(digits));
  }
  for(const [v,label] of limits) {
    html+=line(left,y(v),width-right,y(v),"#b32a35","6 5")+text(width-right-3,y(v)-5,label,"end","#a7262d");
  }
  let dots="";
  for(const key of keys) {
    if($(key) && !$(key).checked) continue;
    const path=rows.map((r,i)=>{
      const xx=x(r.t_us/1000).toFixed(2), yy=y(r[key]).toFixed(2);
      return !i ? "M"+xx+" "+yy : key==="target_deg" ? "H"+xx+"V"+yy : "L"+xx+" "+yy;
    }).join("");
    html+=`<path d="${path}" fill="none" stroke="${colors[key]}" stroke-width="${key==="target_deg"?2.5:1.7}" stroke-linejoin="round"/>`;
    dots+=`<circle data-key="${key}" r="4.5" stroke="white" fill="${colors[key]}"/>`;
  }
  svg.innerHTML=html+'<g>'+line(0,14,0,height-27,"#32485b","3 2")+dots+'</g>';
  svg.onpointermove=svg.onpointerdown=e=>{
    const us=(e.clientX-svg.getBoundingClientRect().left-left)*last*1000/(width-left-right);
    let nearest=0;
    rows.forEach((r,i)=>{if(Math.abs(r.t_us-us)<Math.abs(rows[nearest].t_us-us))nearest=i});
    slider.value=nearest;
    select();
  };
  return r=>{
    svg.lastElementChild.setAttribute("transform",`translate(${x(r.t_us/1000)} 0)`);
    svg.querySelectorAll("circle").forEach(dot=>dot.setAttribute("cy",y(r[dot.dataset.key])));
  };
}
let anglesAt, torqueAt;
function redraw(){
  const jog=trial==="jog";
  anglesAt=draw("angles",["target_deg","mit_deg","xout_deg"],
    jog?[-.04,0,.04,.08,.12,.16]:[-.12,-.08,-.04,0,.04,.08,.12],2,
    jog?[[report.jog_min_peak_deg,"XOUT 正峰 ≥ 0.06°"]]:[[.10,"保持上限 +0.10°"],[-.10,"保持下限 −0.10°"]]);
  torqueAt=draw("torque",["torque_nm"],[-.015,-.01,-.005,0,.005,.01,.015],3,[]);
  select();
}
function select(){
  const i=Number(slider.value),r=rows[i];
  anglesAt(r);torqueAt(r);
  const item=(color,title,value)=>`<div style="color:${color}">${title}<b>${value}</b></div>`;
  $("values").innerHTML=item("inherit","序号 "+i+" / "+(rows.length-1),(r.t_us/1000).toFixed(3)+" ms")+
    item(colors.target_deg,"目标码 "+r.target_code,sign(r.target_deg)+"°")+
    item(colors.mit_deg,"MIT 码 ≈ "+r.mit_code,sign(r.mit_deg)+"°")+
    item(colors.xout_deg,"XOUT 偏移",sign(r.xout_deg)+"°")+
    item(colors.torque_nm,"转矩码 ≈ "+r.torque_code,sign(r.torque_nm,6)+" N·m");
}
function openTrial(name){
  trial=name;record=report.trials[name];rows=record.samples;
  const jog=name==="jog",r=record, outcome=r.controller, peak=r.min_max.xout_deg[1];
  for(const id of ["jog","hold"])$(id).setAttribute("aria-pressed",id===name);
  slider.max=rows.length-1; slider.value=r.xout_peak_index;
  $("verdict").style.setProperty("--status",jog?"var(--fault)":"var(--out)");
  const [lo,hi]=r.target_code_range, means=Object.values(r.torque_by_target_code);
  const holdPeak=report.trials.hold.min_max.xout_deg[1];
  const detail=report.response_detail;
  $("detail").hidden=!jog;
  $("window").textContent=`输出轴正峰在约 ${Math.round(r.xout_peak_t_us/1000)} ms，接近 400 ms 的目标峰值时刻。最高目标码的 ${detail.top_frames} 帧与首尾各 100 ms 相比，输出轴均值相差 ${sign(detail.mean_difference_deg)}°。全程最大值与最小值只差 ${detail.peak_to_peak_deg.toFixed(5)}°。有微动迹象，无法确认完成了 0.15° 往返。`;
  $("estimate").textContent=`静止假设下，最高目标码对应约 ${sign(detail.stationary_estimate_nm)} N·m，反馈峰值为 ${report.trials.jog.controller.peak_nm.toFixed(5)} N·m。`+detail.assumption;
  const verdict=jog?"往返未通过 · 正向位移未达判据":"保持通过 · 试验结束后已确认失能";
  $("verdict").innerHTML=`<div class="row"><strong>${verdict}</strong><small>${r.closed_at.slice(11,19)}　${outcome.phase} / ${outcome.reason}</small></div>
    <p>XOUT 正峰 ${sign(peak)}°，${jog?`低于 ${report.jog_min_peak_deg.toFixed(2)}°，也低于保持时的 ${sign(holdPeak)}°。主控已确认 J6 失能。`:"各帧偏移均在 ±0.10° 内。"} 目标码复算一致 ${r.verified_targets} / ${rows.length} 帧。</p>`;
  $("clock").textContent="实测帧间隔 "+r.interval_range_us.join(" – ")+" μs";
  $("timing").textContent=report.time+" 初始光标位于 XOUT 正峰。";
  $("position").textContent=`PM₀ ${r.pm0_rad} rad，XOUT₀ ${r.xout0_rad} rad。${jog?
    `目标码从 ${lo} 升至 ${hi} 后返回，跨度 ${r.target_span_deg.toFixed(5)}°。相对 PM₀ 的峰值为 ${sign(r.min_max.target_deg[1])}°。`:
    `保持目标固定在 ${lo}。编码截断使目标相对 PM₀ 偏移 ${sign(r.min_max.target_deg[0])}°。`}
    MIT 回复位置仅有 ${Object.keys(r.mit_code_counts).join(" 和 ")} 两码，各 ${Object.values(r.mit_code_counts).join("、")} 帧。`;
  $("result").textContent=`XOUT 末帧 ${sign(r.xout_last_target_deg)}°，失能复核后 ${sign(outcome.last_deg)}°，均在 ±0.10° 回位范围内。${jog?"转矩随目标变化，现有记录无法确认输出端完成往返，也无法确定原因。":""}`;
  $("effect").textContent=(jog?`按目标码分组，平均反馈转矩从 ${sign(means[0].mean_nm,6)} 逐级升至 ${sign(means.at(-1).mean_nm,6)} N·m。`:
    `保持期间反馈转矩在 ${r.min_max.torque_nm.map(n=>sign(n,6)).join(" 与 ")} N·m 两档间变化。`)+report.torque;
  $("zero").textContent="12 位零速与零前馈给定截断为 2047 码，映射约 −0.007326 rad/s 与 −0.002442 N·m。记录未包含逐帧速度，不能据此推断实测零漂。";
  $("source").textContent=r.archive+"　·　"+report.method;
  redraw();
}
$("hold").onclick=()=>openTrial("hold");
$("jog").onclick=()=>openTrial("jog");
slider.oninput=select;
document.querySelectorAll("input[type=checkbox]").forEach(box=>box.onchange=redraw);
window.addEventListener("resize",redraw);
openTrial("jog");
</script>
</html>
"""


def render(report):
    data = json.dumps(
        report, ensure_ascii=False, allow_nan=False, separators=(",", ":")
    )
    return PAGE.replace("REPORT_JSON", data.replace("<", r"\u003c"))


def main():
    if len(sys.argv) != 1:
        raise SystemExit("仅接受固定的两份离线归档")
    report = build_report()
    text = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)
    html = render(report)
    (DOCS / f"{STEM}.json").write_text(text + "\n", encoding="utf-8")
    (DOCS / f"{STEM}.html").write_text(html, encoding="utf-8")


if __name__ == "__main__":
    main()
