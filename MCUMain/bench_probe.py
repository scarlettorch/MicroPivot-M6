"""One attended wrist diagnostic with disabled observations on both sides."""

import argparse
import json
from pathlib import Path

import numpy as np

from approach import Check, STAGE, STATION, SYNC_STAGE
from bench_feedback import analyze, capture, validate_snapshot
import jog
import j6_cable
from twin_workspace import strict_loads


def check_pose(sample, expected):
    validate_snapshot(sample)
    jog.require(
        sample["phase"] in ("idle", "done") and sample["revision"] == STATION,
        "主控未就绪或工作区不同",
    )
    q = np.array(sample["q_deg"])
    jog.require(np.max(np.abs(q - expected)) < 0.1, "起点已发生变化")
    return q


def encoder_offset(path):
    """Signed output minus motor, in degrees, for six disabled axes."""
    rows = [strict_loads(line) for line in path.read_text().splitlines()]
    scan = analyze(rows)
    jog.require(
        scan["observed_still"]
        and scan["revision"] == STATION
        and scan["phase"] in ("idle", "done"),
        "失能窗口无效",
    )
    return np.median(
        [
            [
                a["q_deg"] - np.degrees(a["pm_rad"]) * (-1 if a["id"] == 5 else 1)
                for a in row["axes"]
            ]
            for row in rows
        ],
        axis=0,
    )


def check_entry(q, level):
    parked = np.array([-92.96, 34.29, 47.99])
    jog.require(
        max(abs(q[:3] - parked)) < 0.35
        and abs(q[5] - STAGE[5]) < 0.65
        and (
            (level == jog.J5_SWEEP_LEVEL and jog.j5_sweep_start(q[4], q[3]))
            or (
                level in (1, 2, 3)
                and abs(q[3] - 5.21) < 0.35
                and -6.5 <= q[4] < -1
                and q[4] + jog.DEGREES[level] <= 1
            )
        ),
        "当前姿态不适用 J5 起始段",
    )


def entry_limits_match(info, level=1):
    sweep = level == jog.J5_SWEEP_LEVEL
    if sweep and not (
        info.get("sweep_track_deg") == jog.J5_SWEEP_TRACK_DEG
        and info.get("progress_ms") == jog.J5_PROGRESS_MS
        and info.get("window_limit_deg") == jog.J5_WINDOW_LIMIT_DEG
        and info.get("window_signed") is True
        and info.get("confirm_ms") == jog.J5_CONFIRM_MS
        and info.get("min_progress_deg") == jog.J5_MIN_PROGRESS_DEG
        and info.get("sweep_ms") == jog.J5_SWEEP_MS
        and info.get("brake_factor") == jog.JOG_BRAKE_FACTOR
        and (info.get("phase") != "idle" or info.get("j5_brake_nm") == jog.J5_BRAKE_NM)
    ):
        return False
    active = sweep and info.get("entry_active") is True
    return (
        info.get("entry_guard") is True
        and info.get("entry_gap_log_only") is True
        and info.get("gap_limit_deg") == jog.JOG_GAP_DEG
        and info.get("entry_limit_deg") == jog.J5_ENTRY_LIMIT_DEG
        and info.get("entry_track_deg")
        == (jog.J5_SWEEP_TRACK_DEG if active else jog.J5_ENTRY_TRACK_DEG)
    )


def offsets_ok(delta):
    return bool(
        abs(delta[4]) <= jog.J5_ENTRY_LIMIT_DEG
        and max(abs(np.delete(delta, 4))) <= jog.JOG_GAP_DEG
    )


def response_text(report):
    """Distinguish completed command cycles from confirmed shaft travel."""
    r = report["result"]
    sign = -1 if report["target_deg"] < 0 else 1
    if not report["moved"]:
        return f"J{r['axis']} 指令执行完毕，去程未确认。电机侧 {r['pm_deg']:+.3f}°，输出轴 {r['out_deg']:+.3f}°"
    delta = sign * (r["out_deg"] - r["back_deg"])
    return (
        f"J{r['axis']} 指令执行完毕，输出轴回程未确认。回程 {delta:.3f}°，"
        f"需超过 {jog.MIN_RESPONSE_DEG:g}°"
    )


def probe(
    usb,
    reference,
    output,
    *,
    level=0,
    sign=-1,
    wrist_home=False,
    cable_test=False,
    entry=None,
    model=None,
):
    """Never retry, clear faults or chain moves. Entry uses a fixed J5 baseline."""
    entering = entry is not None
    if cable_test:
        jog.require(
            not entering and not wrist_home and level == 2 and sign == -1,
            "J6 线束检查参数不符",
        )
    j = 4 if entering else 5
    advance = entering or wrist_home
    jog.require(
        type(level) is int
        and (0 <= level <= 3 or (entering and level == jog.J5_SWEEP_LEVEL)),
        "无效的测试档位",
    )
    jog.require(type(sign) is int and sign in (-1, 1), "无效方向")
    jog.require(
        not entering or (not wrist_home and level and sign == 1), "J5 只支持正向段"
    )
    jog.require(
        not wrist_home or (level in (2, 3) and sign == -1), "腕部复位只支持固定负向段"
    )
    validate_snapshot(reference)
    expected = check_pose(reference, np.array(reference["q_deg"]))
    if model is None:
        model = Check()
    with (output / "before.jsonl").open("x") as log:
        before = capture(usb, 5, log)
    with (output / "before.json").open("x") as f:
        print(json.dumps(before, allow_nan=False), file=f)
    q = check_pose(before, expected)
    if entering:
        check_entry(q, level)
        anchor = strict_loads((entry / "after.json").read_text())
        check_entry(
            check_pose(
                anchor,
                np.array([-92.948, 34.27261, 47.97999, 5.2197, -6.10474, -92.33218]),
            ),
            1,
        )
        origin = encoder_offset(entry / "after.jsonl")
        jog.require(
            STATION == jog.J5_ENTRY_STATION
            and abs(origin[4] - jog.J5_ENTRY_OFFSET_DEG) < 0.00001,
            "J5 编码器基准与固件不符",
        )
        start = encoder_offset(output / "before.jsonl")
        jog.require(offsets_ok(start - origin), "累计编码器位移差超限")
        info = jog.ask(usb, "info")
        jog.require(
            info.get("wrist_trim") is True
            and info.get("paired_xout") is True
            and entry_limits_match(info, level),
            "固件版本不匹配",
        )
        jog.require(jog.j5_park_matches(info, q[4]), "主控未配置当前腕部起点")
        model.path(q, STAGE)
    if wrist_home:
        remaining = q[5] - jog.DEGREES[level] - STAGE[5]
        jog.require(
            abs(q[5] + (89.82 if level == 3 else 91.56)) < 0.25
            and (remaining > 0 if level == 3 else abs(remaining) < 0.65),
            "该位置不适用腕部复位段",
        )
        model.path(q, STAGE)
    sweep = entering and level == jog.J5_SWEEP_LEVEL
    pad = jog.J5_SWEEP_TRACK_DEG if sweep else 0.65
    for delta in (sign * (pad + jog.DEGREES[level]), -sign * pad):
        goal = q.copy()
        goal[j] += delta
        if cable_test:
            j6_cable.check(goal[5])
        model.path(q, goal)
    report = jog.trial(
        usb,
        j + 1,
        sign,
        level,
        previous=q,
        advance=advance,
        glide=entering,
        cable_test=cable_test,
    )

    def save(name, data):
        with (output / name).open("x") as f:
            print(json.dumps(data, allow_nan=False), file=f)

    save("trial.json", report)
    r = report["result"]
    jog.require(r["disabled"] is True, "未确认失能")
    cached = report.get("encoder_log")
    if cached:
        trace = strict_loads((Path(cached) / "trace.json").read_text())
        jog.require(trace["info"] == r, "波形与本段不符")
    else:
        trace = jog.trace(usb)
    save("trace.json", trace)
    with (output / "after.jsonl").open("x") as log:
        after = capture(usb, 5, log)
    save("after.json", after)
    jog.require("post_stop_error" not in report, report.get("post_stop_error"))
    jog.require(report["complete"], r)
    if level and not report["moved" if advance else "roundtrip"]:
        raise RuntimeError(response_text(report))
    check_pose(after, np.array(report["after"]["q_deg"]))
    delta = np.array(after["q_deg"]) - q
    jog.require(max(abs(np.delete(delta, j))) < 0.1, "未使能轴停稳后偏移超限")
    cumulative = None
    if entering:
        end = encoder_offset(output / "after.jsonl")
        cumulative = end - origin
        limit = jog.J5_SWEEP_TRACK_DEG if sweep else jog.J5_ENTRY_TRACK_DEG
        jog.require(
            r.get("paired_xout") is True
            and r.get("wrist_trim") is True
            and entry_limits_match(r, level)
            and r.get("entry_active") is True
            and 0 <= r["entry_peak_deg"] <= jog.J5_ENTRY_LIMIT_DEG
            and 0 <= r["max_lag_deg"] <= limit
            and offsets_ok(cumulative)
            and max(abs(np.delete(end - start, j))) <= jog.JOG_GAP_DEG
            and delta[j] > 0.06
            and abs(delta[j] - jog.DEGREES[level]) <= limit
            and abs(delta[j] - r["last_deg"]) < 0.1,
            "J5 停稳位置或累计编码器差异常",
        )
        model.path(np.array(after["q_deg"]), STAGE)
    if wrist_home:
        jog.require(
            abs(delta[5] + jog.DEGREES[level]) <= 0.65
            and abs(delta[5] - r["last_deg"]) < 0.1
            and (level != 2 or abs(after["q_deg"][5] - STAGE[5]) < 0.65),
            "腕部复位段停稳位置异常",
        )
        model.path(np.array(after["q_deg"]), STAGE)
    result = dict(
        complete=True,
        returned_within_0_15_deg=None if advance else bool(abs(delta[5]) < 0.15),
        remaining_home_deg=STAGE[j] - after["q_deg"][j],
        remaining_stage_deg=(SYNC_STAGE if cable_test else STAGE)[j]
        - after["q_deg"][j],
        axis=j + 1,
        cumulative_gap_deg=None if cumulative is None else cumulative.tolist(),
        target_deg=report["target_deg"],
        cycles=r["cycles"],
        out_deg=r["out_deg"],
        pm_deg=r["pm_deg"],
        peak_gap_deg=r["gap_deg"],
        delta_deg=delta.tolist(),
        disabled=after["drive_state"] == [0] * 6,
    )
    save("assessment.json", result)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("reference", type=Path)
    p.add_argument(
        "action",
        choices=("hold", "roundtrip", "wrist-home", "wrist-trim", "wrist-entry"),
    )
    p.add_argument("--entry-baseline", type=Path)
    p.add_argument(
        "--level",
        type=int,
        choices=(1, 2, 3, jog.J5_SWEEP_LEVEL),
        help="1/2/3 分别为 0.5°/1°/2°，6 仅用于 J5 从指定起点正向 10°",
    )
    p.add_argument("--positive", action="store_true")
    p.add_argument("output", type=Path)
    args = p.parse_args()
    entering = args.action == "wrist-entry"
    if args.level == jog.J5_SWEEP_LEVEL and not entering:
        p.error("10° 仅适用于 J5 正向复位起始段")
    if entering != bool(args.entry_baseline):
        p.error("J5 起始段须指定 --entry-baseline 为 J6 到位记录目录")
    if args.action != "roundtrip" and (
        args.positive or (args.level is not None and not entering)
    ):
        p.error("只有往返测试接受方向，只有往返或 J5 起始段接受档位")
    ref = strict_loads(args.reference.read_text())
    args.output.mkdir(exist_ok=False)
    usb = jog.USB(jog.DEVICE)
    try:
        result = probe(
            usb,
            ref,
            args.output,
            level={
                "hold": 0,
                "wrist-home": 3,
                "wrist-trim": 2,
                "wrist-entry": args.level or 1,
                "roundtrip": args.level or 1,
            }[args.action],
            wrist_home=args.action in ("wrist-home", "wrist-trim"),
            sign=1 if args.positive or entering else -1,
            entry=args.entry_baseline,
        )
    finally:
        usb.port.close()
    print(json.dumps(result, allow_nan=False))
    if result["returned_within_0_15_deg"] is False:
        raise SystemExit("往返执行完成，停稳后回程误差超过 0.15°")


if __name__ == "__main__":
    main()
