"""Offline comparison of signed relative MIT and XOUT travel in wrist trials."""

import argparse
import json
from pathlib import Path
from statistics import median
from math import degrees, isfinite

from bench_feedback import analyze
from encoder_log import drive_replies, trace_capacity
from jog import require, FIRMWARE, stop_description
from twin_workspace import strict_loads


def read_window(path):
    with path.open() as f:
        rows = [strict_loads(line) for line in f]
    report = analyze(rows)
    require(report["observed_still"], "观测期间未停稳")
    return rows, report


def compare_rest(j6_start, j5_start, settled):
    """Compare synchronized PM and XOUT readings with each axis' own baseline."""
    rows, report = read_window(settled)
    summaries = []
    for j, path in ((5, j6_start), (4, j5_start)):
        first, initial = read_window(path)
        require(
            report["revision"] == initial["revision"]
            and initial["phase"] in ("done", "idle"),
            "基线工位或状态错误",
        )

        def offsets(data):
            sign = -1 if j == 4 else 1
            return [
                a["q_deg"] - sign * degrees(a["pm_rad"])
                for a in (row["axes"][j] for row in data)
            ]

        base = median(offsets(first))
        values = [abs(value - base) for value in offsets(rows)]
        summaries.append(
            dict(
                axis=j + 1,
                baseline=base,
                median=median(values),
                above=sum(x > 0.45 for x in values),
                values=values,
                low=min(values),
                high=max(values),
            )
        )
    return dict(seconds=report["seconds"], count=len(rows), axes=summaries)


def progress_detail(window):
    """Describe a signed-window stop using the firmware's evaluation order."""
    if not window["signed"] or not window["confirm"]:
        return ""
    if window.get("confirm_ms") == 1024:
        minimum = window.get("minimum", 0.06)
        for key, label in (("longer_motor", "电机侧"), ("longer", "输出轴")):
            longer = window[key]
            if longer is None:
                return "缺少完整的 1024 毫秒记录。"
            if longer < minimum - 1e-5:
                return (
                    f"{label}在 1024 毫秒内净前进 {longer:.5f}°，低于 {minimum:.5f}°。"
                )
            if longer <= minimum + 1e-5:
                return "长窗净位移接近判定边界，回放精度不足。"
        return ""
    for key, label in (("motor", "电机侧"), ("output", "输出轴")):
        delta = window[key]
        if delta > 0.06001:
            continue
        if delta >= 0.05999:
            return "净位移接近判定边界，回放精度不足。"
        longer = window["longer_motor" if key == "motor" else "longer"]
        if longer is None:
            return f"{label}净前进不足，尚无完整的 768 毫秒记录。"
        if longer < 0.05999:
            return f"{label}在 768 毫秒内净前进 {longer:.5f}°，低于 0.06000°。"
        if longer <= 0.06001:
            return "长窗净位移接近判定边界，回放精度不足。"
        span = window["motor_span" if key == "motor" else "span"]
        if span < 0.05999:
            return (
                f"{label}在 512 毫秒内的最大值与最小值相差 {span:.5f}°，低于 0.06000°。"
            )
        if span <= 0.06001:
            return "极差接近判定边界，回放精度不足。"
    return ""


def read_trial(path):
    trial = strict_loads((path / "trial.json").read_text())
    trace = strict_loads((path / "trace.json").read_text())
    info = trace["info"]
    require(
        info == trial["result"]
        and info["firmware"] == FIRMWARE
        and info["axis"] in (5, 6)
        and info["disabled"] is True
        and info["phase"] in ("done", "fault")
        and 1 <= len(trace["samples"]) == info["trace_count"] <= trace_capacity(info),
        "非同一次腕部测试或失能未确认",
    )
    j = info["axis"] - 1
    sign = -1 if j == 4 else 1
    positions = []
    for name in ("before", "after"):
        rows, report = read_window(path / f"{name}.jsonl")
        require(
            report["observed_still"] and report["revision"] == info["zone_revision"],
            "失能窗口或工位有变化",
        )
        if name == "after":
            require(rows[0]["info"] == info, "结果与失能扫描不一致")
        positions.append(
            [median(row["axes"][j][key] for row in rows) for key in ("q_deg", "pm_rad")]
        )
    output = positions[1][0] - positions[0][0]
    motor = sign * degrees(positions[1][1] - positions[0][1])
    data, replies = [], []
    missing = None
    for n, s in enumerate(trace["samples"]):
        require(
            s["n"] == n
            and s["ms"] == 8 * n
            and type(s["mask"]) is int
            and 0 <= s["mask"] <= 63
            and (s["mask"] == 63 or n == info["cycles"] == len(trace["samples"]) - 1),
            "采样顺序或有效位异常",
        )
        if not s["mask"] & (1 << j):
            missing = s["ms"]
            continue
        row = [s["ms"], s["ref"], s["motor"][j], s["out"][j]]
        require(all(type(x) in (int, float) and isfinite(x) for x in row), "采样无效")
        reply = drive_replies(info, s)
        if reply:
            replies.append(reply)
        row.append(round(max(abs(m - row[3]) for m in (reply[:2] or [row[2]])), 5))
        data.append(row)
    require(data and info["cycles"] <= len(data) <= info["cycles"] + 1, "缺少有效采样")
    progress = None
    if (
        info["reason"] in ("no_progress", "rapid_motion")
        and info["axis"] == info.get("failed_axis") == 5
        and info.get("entry_active") is True
        and info.get("progress_ms") == 512
        and missing is None
        and len(data) == len(replies) >= 65
        and len(replies[-1]) == len(replies[-65]) == 3
        and data[-1][0] - data[-65][0] == 512
    ):
        # Match sweep_progress: use the PM reply, not the plotted STATUS value.
        limit = info.get("window_limit_deg", 0.80)
        minimum = info.get("min_progress_deg", 0.06)
        require(
            type(minimum) in (float, int) and isfinite(minimum) and minimum > 0,
            "无效的最低进度",
        )
        require(
            type(limit) in (float, int) and isfinite(limit) and limit > 0,
            "无效的窗口上限",
        )
        window_output = data[-1][3] - data[-65][3]
        window_motor = replies[-1][2] - replies[-65][2]
        confirm = info.get("confirm_ms") in (768, 1024)
        confirm_ms = 1024 if info.get("confirm_ms") == 1024 else 768
        length = confirm_ms // 8 + 1
        signed = info.get("window_signed") is True
        # The board checks direction before consulting the longer window.
        # Do not infer that branch within one unit of printed precision.
        negative_output_stop = (
            confirm
            and not signed
            and info["reason"] == "no_progress"
            and window_output < -0.00001
            and window_motor > 0.06001
        )
        progress = dict(
            limit=limit,
            minimum=minimum,
            signed=signed,
            confirm_ms=confirm_ms,
            motor_span=max(r[2] for r in replies[-65:])
            - min(r[2] for r in replies[-65:]),
            longer_motor=replies[-1][2] - replies[-length][2]
            if len(replies) >= length
            else None,
            start_ms=data[-65][0],
            ref=data[-1][1] - data[-65][1],
            motor=window_motor,
            output=window_output,
            span=max(r[3] for r in data[-65:]) - min(r[3] for r in data[-65:]),
            longer=data[-1][3] - data[-length][3] if len(data) >= length else None,
            confirm=confirm,
            negative_output_stop=negative_output_stop,
        )
        progress["detail"] = (
            progress_detail(progress) if info["reason"] == "no_progress" else ""
        )
    response = ""
    trip = None
    if (
        info["phase"] == "done"
        and info["reason"] == "complete"
        and trial.get("target_deg")
        and not info.get("advance")
        and all(k in info for k in ("out_deg", "pm_deg", "back_deg"))
    ):
        # These are means from the board's two 160 ms dwell windows.
        # The optional panel reading uses the separate post-window snapshots.
        trip = dict(
            motor=info["pm_deg"],
            output=info["out_deg"],
            reverse=info["back_deg"] - info["out_deg"],
        )
        snaps = [path / f"{name}.json" for name in ("before", "after")]
        if all(p.exists() for p in snaps):
            a, b = (strict_loads(p.read_text()) for p in snaps)
            if all(
                s.get("revision") == info["zone_revision"]
                and s.get("drive_state") == [0] * 6
                and len(s.get("q_deg", [])) == 6
                and abs(s["q_deg"][j] - pose[0]) < 0.1
                for s, pose in zip((a, b), positions)
            ):
                trip["panel_delta"] = b["q_deg"][j] - a["q_deg"][j]
    if (
        trial.get("complete")
        and trial.get("roundtrip") is False
        and trial.get("target_deg")
        and not info.get("advance")
    ):
        from bench_probe import response_text

        response = response_text(trial)
    return dict(
        trip=trip,
        response=response,
        axis=info["axis"],
        progress=progress,
        segment_log_only=info.get("entry_gap_log_only") is True
        and info.get("entry_active") is True,
        segment_limit=info.get("gap_limit_deg", 0.45),
        entry_limit=info.get("entry_limit_deg", info.get("gap_limit_deg", 0.45)),
        tracking_limit=info.get("entry_track_deg")
        if info.get("entry_active")
        else None,
        advance=info.get("advance", False),
        cumulative_peak=info.get("entry_peak_deg")
        if j == 4
        and info.get("entry_guard")
        and info.get("glide")
        and (info.get("entry_active") is True or positions[0][0] < -1)
        else None,
        end=positions[1][0],
        target=trial["target_deg"],
        samples=data,
        drive=replies,
        failed_axis=info.get("failed_axis"),
        missing=missing,
        paired=info.get("paired_xout", False),
        reason=info["reason"],
        stop_text=stop_description(info) if info["phase"] == "fault" else "",
        post_stop_error=trial.get("post_stop_error"),
        off_delta=info.get("last_deg"),
        peak=info["gap_deg"],
        after_motor=motor,
        after_output=output,
        after_gap=abs(output - motor),
    )


def page(records, rest=None):
    template = Path(__file__).with_suffix(".html").read_text()
    data = json.dumps(records, ensure_ascii=False, allow_nan=False).replace(
        "<", r"\u003c"
    )
    require(records and template.count("/*DATA*/[]") == 1, "页面模板或记录无效")
    summary = json.dumps(rest, allow_nan=False).replace("<", r"\u003c")
    return template.replace("/*DATA*/[]", data).replace("/*REST*/null", summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument(
        "--rest", type=Path, nargs=3, metavar=("J6_START", "J5_START", "SETTLED")
    )
    args = parser.parse_args()
    rest = compare_rest(*args.rest) if args.rest else None
    report = page([read_trial(path) for path in args.trials], rest)
    with args.out.open("x") as out:
        out.write(report)
