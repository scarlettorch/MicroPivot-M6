"""离线复核 arm-review JSON 中 J6 的保持或往返。只读本地文件，不提供运动许可。"""

import argparse
import json
import math
from pathlib import Path
from statistics import fmean
import struct
import sys


PERIOD_US = 5000
WINDOW = 100_000 // PERIOD_US
THRESHOLD_DEG = 0.06
PM_ENCODING = "nearest-p-pd24-v1"
FLOAT = struct.Struct("=f")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def expect(row, label, **fields):
    require(isinstance(row, dict) and not row.get("error") and not row.get("fault"), f"{label} 无效")
    for key, value in fields.items():
        require(type(row.get(key)) is type(value) and row[key] == value, f"{label} 的 {key} 异常")


def number(row, key):
    value = row.get(key)
    require(type(value) in (int, float) and math.isfinite(value), f"{key} 数值异常")
    return value


def check_scans(scans):
    require(isinstance(scans, list) and len(scans) == 2, "需要两次完整的失能复读")
    for scan in scans:
        expect(scan, "复读")
        state = scan.get("state")
        expect(state, "整臂状态", ok=True, source="can_readonly", mode="readonly", estop=True)
        states = state.get("drive_state")
        require(
            isinstance(states, list) and len(states) == 6
            and all(type(v) is int and v == 0 for v in states),
            "未确认六轴失能",
        )
        axes = scan.get("axes")
        require(isinstance(axes, list) and len(axes) == 6, "逐轴复读缺失")
        for i, axis in enumerate(axes, 1):
            expect(axis, f"J{i}", ok=True, source="can_readonly", id=i, drive_state=0,
                   mode_id=1, timeout_ticks=2000)
        require(axes[5].get("pvt_max") == [12.5, 30, 10], "J6 量程异常")


def f32(value):
    return FLOAT.unpack(FLOAT.pack(value))[0]


def target_code(pm0, index, jog, nearest):
    # Match the board's float arithmetic at code boundaries. Use the cycle
    # index, not the later timestamp of the MIT reply.
    t = f32(min(index, 160 - index) / 80) if jog else 0.0
    scale = f32(f32(0.15) * f32(math.pi / 180))
    delta = f32(f32(f32(scale * t) * t) * f32(3 - 2 * t))
    shifted = f32(f32(f32(pm0) + delta) + 12.5)
    if nearest:
        return math.floor(f32(shifted * f32(65535 / 25)) + 0.5)
    return int(f32(f32(shifted / 25) * 65535))


def channels(rows, trial, encoding):
    jog = trial == "jog"
    n = 160 if jog else 60
    require(isinstance(rows, list) and len(rows) == n, f"需要完整的 {n} 帧")
    expect(rows[0], "首帧")
    pm0, xout0 = (number(rows[0], key) for key in ("pm0_rad", "xout0_rad"))
    require(abs(pm0) < 12 and abs(xout0) <= math.pi, "起点角度异常")
    has_pm = "pm_rad" in rows[0]
    require(encoding != PM_ENCODING or has_pm, "本版需要逐帧 PM")
    angles = {"target": [], "xout": [], "mit": []}
    if has_pm:
        angles["pm"] = []
    torque = []
    for i, row in enumerate(rows):
        label = f"第 {i} 帧"
        code = target_code(pm0, i, jog, encoding is not None)
        expect(row, label, ok=True, source="wrist_trace", actuation=False, trial=trial,
               count=n, index=i, target_code=code)
        t = row.get("t_us")
        require(type(t) is int and t // PERIOD_US == i, f"{label} 时间异常")
        require(number(row, "pm0_rad") == pm0 and number(row, "xout0_rad") == xout0,
                f"{label} 起点不一致")
        require(("pm_rad" in row) == has_pm, f"{label} PM 记录不完整")
        angles["target"].append(math.degrees(code * 25 / 65535 - 12.5 - pm0))
        angles["xout"].append(math.degrees(number(row, "xout_rad") - xout0))
        angles["mit"].append(math.degrees(number(row, "mit_rad") - pm0))
        if has_pm:
            angles["pm"].append(math.degrees(number(row, "pm_rad") - pm0))
        torque.append(number(row, "torque_nm"))
    for name, values in angles.items():
        # The board prints radians to 8 decimal places, peaks to 5 degrees
        # after the decimal point. Allow rounding only for integrity checks.
        limit = 0.10 if not jog and name in ("xout", "pm") else 0.30
        require(min(values) >= -0.10002 and max(values) <= limit + 0.00002,
                f"{name} 偏差超出试验范围")
    if has_pm:
        require(all(abs(x - p) <= 0.12002 for x, p in zip(angles["xout"], angles["pm"])),
                "PM 和 XOUT 增量不一致")
    return angles, torque


def windows(values):
    start = (len(values) - WINDOW) // 2
    return [fmean(values[:WINDOW]), fmean(values[start:start + WINDOW]), fmean(values[-WINDOW:])]


def metrics(values, jog):
    first, middle, last = windows(values)
    forward, backward = middle - first, middle - last
    note = "原位保持"
    if jog:
        if min(forward, backward) >= THRESHOLD_DEG:
            note = "往返均达标"
        elif forward >= THRESHOLD_DEG:
            note = "去程达标，回程不足"
        elif backward >= THRESHOLD_DEG:
            note = "去程不足，回程达标"
        elif abs(last - first) >= THRESHOLD_DEG:
            note = "首末偏移，未见往返"
        elif max(values) >= THRESHOLD_DEG:
            note = "峰值达标，窗口均值差不足"
        else:
            note = "往返不足"
    return dict(
        means_deg=[first, middle, last],
        forward_deg=forward,
        return_deg=backward,
        drift_deg=last - first,
        min_deg=min(values),
        max_deg=max(values),
        both_legs=(min(forward, backward) >= THRESHOLD_DEG) if jog else None,
        assessment=note,
    )


def analyze(report):
    expect(report, "复核", review_complete=True, actuation=False, motion_permitted=False)
    check_scans(report.get("scans"))
    info, result = report.get("info"), report.get("wrist_result")
    expect(info, "主控", ok=True, source="can_readonly", firmware="wrist-v13", api=9,
           wrist_axis=6, wrist_trace=True, estop=True, bus_error=0)
    encoding = info.get("wrist_encoding")
    require(encoding in (None, "nearest-p-v1", PM_ENCODING), "未知目标编码")
    expect(result, "试验终态", ok=True, source="wrist", seq=0, disabled=True)
    trial, reason = result.get("trial"), result.get("reason")
    phase = {("hold", "complete"): "held", ("jog", "complete"): "done",
             ("jog", "response_unresolved"): "fault"}.get((trial, reason))
    require(phase and info.get("wrist_phase") == result.get("phase") == phase, "试验终态不一致")
    angles, torque = channels(report.get("trace"), trial, encoding)
    jog = trial == "jog"
    xout = angles["xout"]
    peak_nm = number(result, "peak_nm")
    # The board also samples STATUS after each MIT reply and scans again
    # after disabling. Neither the torque peak nor last_deg need be identical.
    peak = number(result, "peak_deg")
    require(peak >= 0 and abs(peak - max(0, max(xout))) < 0.00002, "XOUT 正峰不一致")
    require(0 <= peak_nm <= 0.12 and max(map(abs, torque)) <= peak_nm + 0.000006,
            "转矩峰值异常")
    last = number(result, "last_deg")
    require(abs(xout[-1]) <= 0.10002 and abs(last) <= (0.10002 if reason == "complete" else 0.12002),
            "末次偏移与主控终态不符")
    stats = {key: metrics(values, jog) for key, values in angles.items()}
    paired = None
    if jog and "pm" in stats:
        paired = stats["xout"]["both_legs"] and stats["pm"]["both_legs"]
    if jog:
        # Old builds checked only the peak. New builds also require both
        # signed window differences on XOUT and PM. Keep the reported reason
        # separate from the independent comparison near rounding boundaries.
        evidence = [max(xout)]
        if encoding == PM_ENCODING:
            for key in ("xout", "pm"):
                evidence.extend((stats[key]["forward_deg"], stats[key]["return_deg"]))
        if abs(min(evidence) - THRESHOLD_DEG) > 0.00002:
            require((reason == "complete") == (min(evidence) >= THRESHOLD_DEG),
                    "逐帧反馈与此版本的试验终态不符")
    return dict(
        actuation=False, motion_permitted=False, trial=trial, controller_reason=reason,
        verified_frames=len(xout), encoding=encoding or "legacy", window_ms=100,
        threshold_deg=THRESHOLD_DEG, angles=stats, xout_pm_both_legs=paired,
        torque_means_nm=windows(torque), mit_peak_abs_nm=max(map(abs, torque)),
        controller_peak_abs_nm=peak_nm, post_disable_deg=last,
    )


def display(summary):
    print(f"{summary['trial']}  {summary['encoding']}  {summary['verified_frames']} 帧"
          f"  主控 {summary['controller_reason']}  两次复读六轴失能")
    print("角度 (°)   首 100 ms   中 100 ms   末 100 ms     中−首      中−末     末−首       最大")
    for name, row in summary["angles"].items():
        values = [*row["means_deg"], row["forward_deg"], row["return_deg"],
                  row["drift_deg"], row["max_deg"]]
        print(f"{name.upper():8s}", *(f"{v:+10.5f}" for v in values), row["assessment"])
    print("MIT 反馈转矩 (N·m) 首、中、末均值", *(f"{v:+.6f}" for v in summary["torque_means_nm"]),
          f"  绝对峰值 {summary['mit_peak_abs_nm']:.6f}  主控峰值 {summary['controller_peak_abs_nm']:.5f}")
    print(f"失能后末次偏移 {summary['post_disable_deg']:+.5f}°")
    if summary["trial"] == "jog":
        verdict = {True: "均满足", False: "未同时满足", None: "缺少逐帧 PM，无法联合判断"}
        print("XOUT 与 PM 的去程、回程均值差各 ≥ 0.06°", verdict[summary["xout_pm_both_legs"]])
    print("仅供归档分析，不证明当前状态，不授权运动。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", nargs="+", type=Path, metavar="arm-review.json")
    parser.add_argument("--json", action="store_true", help="输出 JSON 数组")
    args = parser.parse_args(argv)
    summaries = []
    for path in args.reports:
        try:
            require(path.is_file() and path.suffix == ".json", "仅接受本地 JSON 普通文件")
            report = json.loads(path.read_text(encoding="utf-8"))
            summaries.append(dict(file=str(path), **analyze(report)))
        except (ValueError, TypeError, OverflowError, RecursionError, OSError) as exc:
            print(f"{path} 复核中止，{exc}", file=sys.stderr)
            return 1
    if args.json:
        print(json.dumps(summaries, ensure_ascii=False, allow_nan=False, indent=2))
    else:
        for summary in summaries:
            print(summary["file"])
            display(summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
