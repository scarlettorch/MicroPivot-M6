"""Read-only, disabled-drive stationarity measurement for the M6 desktop."""

import argparse
import json
import math
from pathlib import Path
from statistics import median
import time

import jog
import j6_cable
from model.generate import LIMIT_DEG
from twin_workspace import strict_loads

PERIOD = 0.25
MIN_SECONDS = 3
MAX_GAP = 2 * PERIOD


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def analyze(rows):
    """A quiet time window is a measurement, never a permission to move."""
    jog.require(len(rows) >= 2, "缺少六轴样本")
    stamp = rows[0]["info"]
    jog.require(
        stamp["ok"] is True
        and stamp["firmware"] == jog.FIRMWARE
        and stamp["phase"] in ("idle", "done", "fault")
        and stamp.get("disabled", True) is True,
        "非失能状态",
    )
    times, qs, motors, speeds = [], [], [], []
    for row in rows:
        t = row["t"]
        jog.require(
            number(t) and t >= 0 and (not times or 0 < t - times[-1] <= MAX_GAP),
            "反馈时间不连续",
        )
        jog.require(
            row["info"] == stamp and len(row["axes"]) == 6,
            "控制器状态发生变化或六轴反馈不全",
        )
        times.append(t)
        q, pm, speed = [], [], []
        for i, a in enumerate(row["axes"]):
            jog.require(
                a["ok"] is True
                and type(a["id"]) is int
                and a["id"] == i + 1
                and type(a["drive_state"]) is int
                and a["drive_state"] == 0
                and a["mapping_ok"] is True
                and a["timeout_ticks"] == 2000
                and type(a["mode_id"]) is int
                and a["mode_id"] == 1
                and a["ratio"] == (40 if i < 3 else 10)
                and a["limit_deg"] == LIMIT_DEG[i]
                and all(
                    number(a[k])
                    for k in (
                        "motor_c",
                        "mos_c",
                        "q_deg",
                        "pm_rad",
                        "mit_rad",
                        "speed_rad_s",
                        "effort_nm",
                    )
                )
                and 0 <= a["motor_c"] < 55
                and 0 <= a["mos_c"] < 55
                and abs(a["effort_nm"]) < (0.35 if i < 3 else 0.12)
                and abs(a["q_deg"]) <= LIMIT_DEG[i]
                and abs(a["pm_rad"]) < 12
                and abs(math.degrees(a["pm_rad"] - a["mit_rad"])) < 0.08,
                f"J{i + 1} 失能、映射、看门狗或反馈检查失败",
            )
            q.append(a["q_deg"])
            pm.append(math.degrees(a["pm_rad"]) * (-1 if i == 4 else 1))
            speed.append(abs(a["speed_rad_s"]))
        qs.append(q)
        motors.append(pm)
        speeds.append(speed)
    report = stationarity(
        times, qs, motors, speeds, stamp["zone_revision"], stamp["phase"]
    )
    if stamp.get("j6_check") is True:
        if report["phase"] == "idle":
            report["j6_limits_deg"] = list(j6_cable.check_board(stamp))
        report["j6_check"] = True
    return report


def stationarity(times, qs, motors, speeds, revision, phase):
    """Summarize validated six-axis samples. Positions are signed degrees."""
    duration = times[-1] - times[0]
    jog.require(duration >= MIN_SECONDS, "失能观测时间不足")
    report = dict(
        source="disabled_encoders",
        actuation=False,
        motion_permitted=False,
        samples=len(times),
        seconds=duration,
        max_gap_s=max(b - a for a, b in zip(times, times[1:])),
        revision=revision,
        phase=phase,
        axes=[],
    )
    window = min(len(times) // 2, 8)
    for i, (q, pm, speed) in enumerate(zip(zip(*qs), zip(*motors), zip(*speeds))):
        diff = [a - b for a, b in zip(q, pm)]
        span, pspan = max(q) - min(q), max(pm) - min(pm)
        gap = max(diff) - min(diff)
        report["axes"].append(
            dict(
                id=i + 1,
                min_deg=min(q),
                max_deg=max(q),
                span_deg=span,
                shift_deg=median(q[-window:]) - median(q[:window]),
                pm_span_deg=pspan,
                relative_gap_deg=gap,
                max_speed_rad_s=max(speed),
                still=span < 0.1 and pspan < 0.1 and gap <= 0.15 and max(speed) <= 0.05,
            )
        )
    report["observed_still"] = all(a["still"] for a in report["axes"])
    return report


def validate_snapshot(snap):
    """Validate the extra measurement used for arbitrary offline starting poses."""
    w = snap["observation"]
    jog.require(
        isinstance(snap["at"], str)
        and bool(snap["at"])
        and snap["serial"] == jog.SERIAL
        and snap["source"] == "signed_xout"
        and snap["drive_state"] == [0] * 6
        and snap["actuation"] is False
        and w["source"] == "disabled_encoders"
        and w["observed_still"] is True
        and w["actuation"] is False
        and w["motion_permitted"] is False
        and w["phase"] == snap["phase"]
        and w["phase"] in ("idle", "done", "fault")
        and w["revision"] == snap["revision"]
        and number(w["seconds"])
        and w["seconds"] >= MIN_SECONDS
        and 0 < w["max_gap_s"] <= MAX_GAP
        and type(w["samples"]) is int
        and w["samples"] >= 1 + w["seconds"] / MAX_GAP
        and len(w["axes"]) == len(snap["q_deg"]) == len(snap["span_deg"]) == 6,
        "失能观测与快照不匹配",
    )
    for i, a in enumerate(w["axes"]):
        span = snap["span_deg"][i]
        q = snap["q_deg"][i]
        jog.require(
            a["id"] == i + 1
            and a["still"] is True
            and number(q)
            and abs(q) <= LIMIT_DEG[i]
            and number(span)
            and 0 <= span < 0.1
            and 0 <= a["max_speed_rad_s"] <= 0.05
            and 0 <= a["pm_span_deg"] < 0.1
            and 0 <= a["relative_gap_deg"] <= 0.15
            and 0 <= a["span_deg"] < 0.1
            and math.isclose(a["max_deg"] - a["min_deg"], a["span_deg"], abs_tol=1e-9)
            and max(q, a["max_deg"]) - min(q, a["min_deg"]) < 0.1,
            f"J{i + 1} 在观测或快照期间发生变化",
        )


def capture(usb, seconds=4, log=None):
    jog.require(
        type(seconds) is int and MIN_SECONDS <= seconds <= 300,
        "观测时间须为 3 至 300 秒",
    )
    rows = []
    start = time.monotonic()
    while True:
        sample = jog.inspect(usb)
        row = dict(t=time.monotonic() - start, **sample)
        if log:
            print(json.dumps(row, allow_nan=False), file=log, flush=True)
        rows.append(row)
        if row["t"] - rows[0]["t"] >= seconds:
            break
        time.sleep(max(0, start + len(rows) * PERIOD - time.monotonic()))
    report = analyze(rows)
    failed = [a["id"] for a in report["axes"] if not a["still"]]
    jog.require(not failed, f"失能观测未通过，关节 {failed}")
    snap = jog.snapshot(usb)
    jog.require(jog.ask(usb, "info") == rows[0]["info"], "采样期间主控状态变化")
    snap["observation"] = report
    validate_snapshot(snap)
    return snap


def main():
    p = argparse.ArgumentParser(description=__doc__)
    src = p.add_mutually_exclusive_group()
    src.add_argument("--replay", type=Path)
    src.add_argument("--seconds", type=int, default=4)
    p.add_argument("--save", type=Path, required=True)
    args = p.parse_args()
    try:
        if args.save.exists():
            p.error("输出文件已存在")
        if args.replay:
            with args.replay.open() as f:
                report = analyze([strict_loads(line) for line in f])
            out = report
        else:
            with args.save.with_suffix(".jsonl").open("x") as log:
                usb = jog.USB(jog.DEVICE)
                try:
                    out = capture(usb, args.seconds, log)
                finally:
                    usb.port.close()
            report = out["observation"]
        data = json.dumps(out, ensure_ascii=False, allow_nan=False, indent=2)
        with args.save.open("x") as f:
            print(data, file=f)
        print(
            "失能观测",
            report["samples"],
            "组，最大角度跨度",
            round(max(x["span_deg"] for x in report["axes"]), 5),
            "°，静止检查",
            report["observed_still"],
        )
        return 0 if report["observed_still"] else 1
    except (ValueError, TypeError, RuntimeError, KeyError, OSError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
