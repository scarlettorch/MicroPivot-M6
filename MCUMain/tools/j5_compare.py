"""Re-evaluate recorded J5 trips. No device, firmware or motion interface."""

import argparse
import json
from math import isfinite
from pathlib import Path


def reference_tracking(trace, *, limit_deg=0.3):
    """Offline only. Compare each reading with the command at the same tick.

    The example 0.3 degree band is for comparing recordings. A stopped
    recording cannot be used to infer that the rest of the motion succeeded.
    """
    if type(limit_deg) not in (int, float) or not isfinite(limit_deg) or limit_deg <= 0:
        raise ValueError("无效的回放限值")
    info = trace["info"]
    if info.get("axis") != 5 or info.get("disabled") is not True:
        raise ValueError("需要已失能的 J5 记录")
    channels = {}
    for tick in trace["samples"]:
        ref = tick["ref"]
        if type(ref) not in (float, int) or not isfinite(ref):
            raise ValueError("无效的轨迹指令")
        values = {}
        if tick["mask"] & 16:
            values["output"] = tick["out"][4]
            if not info.get("drive_trace"):
                values["cached_motor"] = tick["motor"][4]
        if info.get("drive_trace"):
            drive = tick["drive"]
            if not isinstance(drive, list) or len(drive) > 3:
                raise ValueError("无效的运动轴回包")
            values.update(zip(("track", "status", "pm"), drive))
        for key, value in values.items():
            if type(value) not in (float, int) or not isfinite(value):
                raise ValueError("无效的反馈值")
            stats = channels.setdefault(
                key, dict(samples=0, peak_deg=0, first_over_ms=None, over_count=0)
            )
            error = round(abs(ref - value), 5)
            stats["samples"] += 1
            stats["peak_deg"] = max(stats["peak_deg"], error)
            if error > limit_deg:
                if stats["first_over_ms"] is None:
                    stats["first_over_ms"] = tick["ms"]
                stats["over_count"] += 1
    return dict(
        simulated_limit_deg=limit_deg,
        channels=channels,
        incomplete=info["phase"] != "done",
    )


def compare(trace, *, disable_segment=False, disable_cumulative=False):
    """Only classify the recorded prefix. Never extrapolate beyond a trip."""
    info, ticks = trace["info"], trace["samples"]
    if not (
        info["ok"] is True
        and info["disabled"] is True
        and info["firmware"] == "jog-v7"
        and info["axis"] == 5
        and info["paired_xout"] is True
        and info["phase"] in ("done", "fault")
        and (info["phase"] == "done") == (info["reason"] == "complete")
        and 0
        <= info["cycles"]
        <= len(ticks)
        == info["trace_count"]
        <= (
            2145
            if info.get("entry_active")
            and info.get("advance")
            and info.get("glide")
            and info.get("drive_trace")
            else 900
        )
        and len(ticks) <= info["cycles"] + int(info["phase"] == "fault")
        and type(disable_segment) is bool
        and type(disable_cumulative) is bool
    ):
        raise ValueError("缺少已失能的 J5 记录或控制周期无效")
    # Prior jog-v7 builds did not report the threshold. The bench release
    # used 0.45 degrees for both the active axis and the J5 entry check.
    limit = info.get("gap_limit_deg", 0.45)
    entry_limit = info.get("entry_limit_deg", limit)
    log_only = (
        info.get("entry_active") is True and info.get("entry_gap_log_only") is True
    )
    peaks = {"encoders": info["gap_deg"], "cumulative_encoders": info["entry_peak_deg"]}
    if (
        not all(
            type(v) in (int, float) and isfinite(v) and v >= 0
            for v in [limit, entry_limit, *peaks.values()]
        )
        or min(limit, entry_limit) == 0
    ):
        raise ValueError("缺少有效门限或峰值")
    # A control reply can trip before STATUS, or PM can trip after both.
    # Keep the original board verdict, including when the cached peak
    # omits that reply or rounds to exactly the threshold.
    reason = info["reason"]
    trips = set()
    if not log_only and peaks["encoders"] > limit:
        trips.add("encoders")
    if peaks["cumulative_encoders"] > entry_limit:
        trips.add("cumulative_encoders")
    if reason in peaks and info["failed_axis"] == 5:
        trips.add(reason)
    other_stop = reason != "complete" and (
        reason not in peaks or info["failed_axis"] != 5
    )
    worst = None
    for index, tick in enumerate(ticks):
        if not (
            tick["n"] == index
            and tick["ms"] == 8 * index
            and type(tick["mask"]) is int
            and 0 <= tick["mask"] <= 63
            and (tick["mask"] == 63 or index == info["cycles"])
        ):
            raise ValueError("采样周期或有效位错误")
        if not tick["mask"] & 16:
            continue
        motor, output = tick["motor"][4], tick["out"][4]
        if info.get("drive_trace") is True:
            # Only TRACK and STATUS were compared to XOUT by jog_check.
            values = tick["drive"]
            if not (
                1 <= len(values) <= 3
                and (index >= info["cycles"] or len(values) == 3)
                and values[:2][-1] == motor
            ):
                raise ValueError("运动轴回包与缓存不一致")
            motors = values[:2]
        else:
            motors = [motor]
        if not all(type(v) in (float, int) and isfinite(v) for v in [output, *motors]):
            raise ValueError("无效位置")
        for m in motors:
            gap = round(abs(m - output), 5)
            if worst is None or gap > worst["gap_deg"]:
                worst = dict(ms=tick["ms"], motor_deg=m, output_deg=output, gap_deg=gap)
    if worst is not None and worst["gap_deg"] > peaks["encoders"] + 0.00002:
        raise ValueError("波形与主控峰值不一致")
    enabled = {
        "encoders": not (disable_segment or log_only),
        "cumulative_encoders": not disable_cumulative,
    }
    retained = sorted(key for key in trips if enabled[key])
    if other_stop:
        retained.append(reason)
    return dict(
        source="offline_j5_trace",
        actuation=False,
        motion_permitted=False,
        recorded_reason=reason,
        recorded_cycles=info["cycles"],
        recorded_limit_deg=limit,
        recorded_entry_limit_deg=entry_limit,
        segment_log_only=log_only,
        reference_tracking=reference_tracking(
            trace, limit_deg=info.get("entry_track_deg", 0.3) if log_only else 0.3
        ),
        reported_peaks_deg=peaks,
        worst_pair=worst,
        checks_in_replay=enabled,
        remaining_recorded_stops=retained,
        suppressed_in_replay=sorted(key for key in trips if not enabled[key]),
        outcome="recorded_stop"
        if retained
        else "unknown_after_last_sample"
        if info["phase"] == "fault"
        else "recorded_complete",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, nargs="+")
    parser.add_argument(
        "--disable-segment", action="store_true", help="仅在回放中忽略 J5 单段差"
    )
    parser.add_argument(
        "--disable-cumulative", action="store_true", help="仅在回放中忽略 J5 跨段差"
    )
    args = parser.parse_args()
    results = [
        dict(
            file=str(path),
            **compare(
                json.loads(path.read_text()),
                disable_segment=args.disable_segment,
                disable_cumulative=args.disable_cumulative,
            ),
        )
        for path in args.trace
    ]
    print(json.dumps(results, ensure_ascii=False, allow_nan=False, indent=2))
