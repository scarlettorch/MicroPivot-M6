"""Render cached bench feedback without connecting to the arm."""

import argparse
import json
import math
from html import escape
from pathlib import Path
from encoder_log import trace_capacity


def velocity_plot(report):
    """Compare two joints only at ticks with both replies, including a partial trip tick."""
    info, samples = report["info"], report["samples"]
    active, passive = info["axis"] - 1, info["failed_axis"] - 1
    if not (
        info["disabled"] is True
        and info["phase"] == "fault"
        and info["reason"] == "velocity"
        and 0 <= active < 6
        and 0 <= passive < 6
        and active != passive
        and 1 < len(samples) <= trace_capacity(info)
        and len(samples) == info["trace_count"] == info["cycles"] + 1
    ):
        raise ValueError("expected a disabled passive-axis speed fault")
    mask = (1 << active) | (1 << passive)
    for n, s in enumerate(samples):
        if not (
            s["ms"] == 8 * n
            and s["n"] == n
            and s["mask"] & mask == mask
            and (s["mask"] == 63 or n == info["cycles"])
            and len(s["v"]) == 6
            and all(math.isfinite(s["v"][i]) for i in (active, passive))
        ):
            raise ValueError("incomplete or invalid velocity data")
    last = samples[-1]
    if abs(last["v"][passive]) <= 0.05 or any(
        abs(s["v"][passive]) > 0.05 for s in samples[:-1]
    ):
        raise ValueError("trip not represented in the trace")
    rows = samples[-61:]

    def x(t):
        return 94 + 756 * (t - rows[0]["ms"]) / (last["ms"] - rows[0]["ms"])

    def y(v):
        return 363 - abs(v) * 1530

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1040 472" font-family="system-ui,sans-serif" fill="#193449" role="img" aria-label="实测速度与停机阈值">',
        '<rect width="1040" height="472" rx="12" fill="#fff"/>',
        f'<text x="30" y="40" font-size="23" font-weight="bold">J{active + 1} 运动时 J{passive + 1} 触发速度保护</text>',
        '<text x="31" y="71" font-size="15">速度绝对值（rad/s）　·　两轴反馈按 8 ms 控制周期对齐</text>',
    ]
    for v in (0, 0.025, 0.05, 0.075, 0.10, 0.125, 0.15, 0.16):
        color = "#b43b24" if v == 0.05 else "#d4dee6"
        svg.extend(
            [
                f'<path d="M94 {y(v)}H850" stroke="{color}" stroke-dasharray="5,3"/>',
                f'<text x="80" y="{y(v) + 5}" text-anchor="end" font-size="14">{v:.3f}</text>',
            ]
        )
    for k, (j, label, color) in enumerate(
        ((active, "运动轴", "#2462a4"), (passive, "失能轴", "#087c6d"))
    ):
        path = " ".join(f"{x(s['ms']):.1f},{y(s['v'][j]):.1f}" for s in rows)
        svg.extend(
            [
                f'<polyline points="{path}" fill="none" stroke="{color}" stroke-width="2.2"/>',
                f'<text x="{580 + k * 190}" y="43" fill="{color}" font-size="17">━　J{j + 1} {label}</text>',
            ]
        )
    for s in rows[::10]:
        svg.append(
            f'<text x="{x(s["ms"])}" y="391" text-anchor="middle" font-size="14">{s["ms"]} ms</text>'
        )
    peak = abs(last["v"][passive])
    svg.extend(
        [
            f'<circle cx="850" cy="{y(peak)}" r="5" fill="#b43b24"/>',
            f'<text x="865" y="{y(peak) - 7}" fill="#b43b24" font-size="17" font-weight="bold">{peak:.5f}</text>',
            f'<text x="865" y="{y(0.05) + 18}" fill="#b43b24" font-size="15">J{passive + 1} 限值 0.050</text>',
            f'<text x="865" y="{y(0.16) + 5}" font-size="15">J{active + 1} 限值 0.160</text>',
            f'<text x="31" y="433" font-size="16">停机前一周期，J{active + 1} 速度为 {abs(samples[-2]["v"][active]):.5f} rad/s。末帧只计入已收到的反馈。</text>',
            '<text x="31" y="458" fill="#50687c" font-size="14">图中为驱动器回报的速度。各轴按顺序读取，采样时序不能单独证明机械干涉或信号误差。</text>',
            "</svg>",
        ]
    )
    return "\n".join(svg)


def render(report):
    info = report["info"]
    samples = report["samples"]
    j = info["axis"] - 1
    if not (
        0 <= j < 6
        and info["disabled"]
        and len(samples) == info["trace_count"]
        and 1 < len(samples) <= trace_capacity(info)
    ):
        raise ValueError("invalid trace")
    valid = []
    for n, sample in enumerate(samples):
        if sample["n"] != n or sample["ms"] != n * 8:
            raise ValueError("sample gap")
        if not (sample["mask"] & (1 << j)):
            if n != len(samples) - 1 or n < info["cycles"]:
                raise ValueError("incomplete sample")
            break
        row = [sample["ms"], sample["ref"], sample["motor"][j], sample["out"][j]]
        if not all(math.isfinite(x) for x in row):
            raise ValueError("invalid position")
        valid.append(row)
    if len(valid) < 2:
        raise ValueError("no complete samples")
    settled = info["last_deg"]
    if not math.isfinite(settled):
        raise ValueError("invalid final position")
    vals = [v for t, *qs in valid for v in qs] + [settled, 0.0]
    lo, hi = math.floor(min(vals) * 5) / 5, math.ceil(max(vals) * 5) / 5
    if hi <= lo:
        hi = lo + 0.2

    def y(a):
        return 366 - (a - lo) * 288 / (hi - lo)

    def x(t):
        return 88 + 706 * t / valid[-1][0]

    colors = ["#5a687d", "#2563cb", "#008877"]
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" role="img" aria-label="实测角位移" viewBox="0 0 1000 478" font-family="system-ui,sans-serif" fill="#183049">',
        '<rect width="1000" height="478" fill="white" rx="16"/>',
        f'<text x="30" y="39" font-size="22" font-weight="bold">J{j + 1}　实测相对位移（°）</text>',
    ]
    for n, name in enumerate(("位置指令", "电机侧反馈", "输出端反馈")):
        a = 436 + n * 170
        svg.extend(
            [
                f'<path stroke="{colors[n]}" stroke-width="4" d="M{a},32 h30"/>',
                f'<text x="{a + 40}" y="38" font-size="16">{name}</text>',
            ]
        )
    for k in range(8):
        v = lo + (hi - lo) * k / 7
        b = y(v)
        svg.extend(
            [
                f'<path d="M88 {b}H794" stroke="#e0e6ed"/>',
                f'<text x="70" y="{b + 5}" text-anchor="end" font-size="15">{v:.2f}</text>',
            ]
        )
    for k in range(6):
        t = valid[-1][0] * k / 5
        a = x(t)
        svg.append(
            f'<text x="{a}" y="395" text-anchor="middle" font-size="15">{t / 1000:.2f} s</text>'
        )
    for k, c in enumerate(colors):
        points = " ".join(f"{x(row[0]):.1f},{y(row[k + 1]):.1f}" for row in valid)
        svg.append(
            f'<polyline stroke="{c}" points="{points}" stroke-width="2.7" fill="none" stroke-linejoin="round"/>'
        )
    svg.extend(
        [
            '<rect x="814" y="62" width="165" height="310" rx="12" fill="#f0f5f9"/>',
            '<text x="897" y="397" font-size="15" text-anchor="middle">失能后复查</text>',
            f'<circle cx="897" cy="{y(settled)}" r="6" fill="{colors[2]}"/>',
            f'<text x="897" y="{y(settled) + (32 if y(settled) < 290 else -21)}" text-anchor="middle" font-size="19" fill="{colors[2]}">{settled:+.3f}°</text>',
            f'<text x="30" y="437" font-size="16">有效采样 {len(valid)} 次　·　指令周期 8 ms　·　终止原因 {escape(info["reason"])}</text>',
            '<text x="30" y="462" fill="#5a687d" font-size="14">左侧为运行期间的反馈。右侧为失能后独立复查的输出端位移，中间没有连续采样。</text>',
            "</svg>",
        ]
    )
    return "\n".join(svg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--velocity", action="store_true", help="对比运动轴和超速的失能轴"
    )
    args = parser.parse_args()
    svg = (velocity_plot if args.velocity else render)(
        json.loads(args.trace.read_text())
    )
    with args.out.open("x") as f:
        f.write(svg)
