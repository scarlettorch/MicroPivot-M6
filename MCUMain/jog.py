"""MicroPivot-M6 USB bench client. With no arguments, read the six disabled axes."""

import argparse
from contextlib import suppress
import json
import math
from datetime import datetime
from statistics import median
from tempfile import NamedTemporaryFile
from pathlib import Path
import sys
import time

from m6 import ROOT, USB
import encoder_log

DEGREES = (0, 0.5, 1, 2, 4, 6, 10)
MIN_RESPONSE_DEG = 0.06
HOME_LEVELS = (0, 3, 5, 2, 5, 0)
J5_SWEEP_LEVEL = 6
FIRMWARE = "jog-v7"
# Match the measured J5 entry reference and the parked wrist profile in motor/jog.h.
J5_ENTRY_OFFSET_DEG = 0.76458
J5_ENTRY_LIMIT_DEG = 2.0
J5_ENTRY_TRACK_DEG = 0.35
J5_SWEEP_TRACK_DEG = 2.0
J5_PROGRESS_MS = 512
J5_WINDOW_LIMIT_DEG = 2.0
J5_SWEEP_STARTS = (-5.68, -3.54, -2.76, -1.75, -0.28, 4.30, 14.26)
J5_PARK_PAIR = (2.27, -8.82)
J5_CONFIRM_MS = 1024
J5_MIN_PROGRESS_DEG = 0.01
JOG_BRAKE_FACTOR = 3
J5_BRAKE_NM = 0.96
J5_SWEEP_MS = 16000
JOG_GAP_DEG = 0.45
J5_ENTRY_STATION = "3eca5275db8349f69c56a0863d9ad514"
SERIAL = "30313939303551100018000F"
DEVICE = f"/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Jog_{SERIAL}-if00"
HOME = ROOT / "config/home.json"
DEMO = ((3, 1), (2, 1), (1, -1), (4, -1), (5, -1), (6, -1))


def j5_sweep_start(q5, q4=5.21):
    """Check wrist angles as a pair, without widening either tolerance."""
    if abs(q5 - J5_PARK_PAIR[1]) < 0.20:
        return abs(q4 - J5_PARK_PAIR[0]) < 0.35
    return abs(q4 - 5.21) < 0.35 and any(
        abs(q5 - angle) < 0.20 for angle in J5_SWEEP_STARTS
    )


def j5_park_matches(info, q5):
    return (
        abs(q5 - J5_PARK_PAIR[1]) >= 0.20
        or (info.get("park_j4_deg"), info.get("park_j5_deg")) == J5_PARK_PAIR
    )


def duration_ms(axis, level):
    return (240, 3920 if axis <= 3 or axis == 5 else 2720, 4720, 7120)[level]


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def ask(usb, line):
    packet = usb.command(line)
    require(packet.get("ok") is True, packet)
    return packet


def state(usb):
    row = ask(usb, "state")
    require(row["drive_state"] == [0] * 6 and row["timeout_ticks"] == 2000, row)
    require(len(row["q_deg"]) == 6 and all(map(math.isfinite, row["q_deg"])), row)
    return row


def inspect(usb):
    info = ask(usb, "info")
    require(
        info.get("firmware") == FIRMWARE
        and info["phase"] in ("idle", "done", "fault")
        and info.get("disabled", True) is True,
        info,
    )
    axes = []
    for i in range(1, 7):
        a = ask(usb, f"axis {i}")
        require(a["id"] == i and a["drive_state"] == 0 and math.isfinite(a["q_deg"]), a)
        axes.append(a)
    return dict(info=info, axes=axes)


def snapshot(usb):
    """Read a stable six-axis origin for offline trajectory comparisons."""
    start = inspect(usb)
    rows = []
    for i in range(9):
        if i:
            time.sleep(0.06)
        rows.append(state(usb)["q_deg"])
    end = inspect(usb)
    require(start["info"] == end["info"], "controller status changed")
    for report in (start, end):
        for a in report["axes"]:
            require(
                a["mapping_ok"]
                and abs(a["speed_rad_s"]) <= 0.05
                and a["timeout_ticks"] == 2000,
                a,
            )
        rows.append([a["q_deg"] for a in report["axes"]])
    span = [max(v) - min(v) for v in zip(*rows, strict=True)]
    require(max(span) < 0.1, "motion during snapshot")
    return dict(
        at=datetime.now().astimezone().isoformat(),
        serial=SERIAL,
        source="signed_xout",
        actuation=False,
        revision=end["info"]["zone_revision"],
        phase=end["info"]["phase"],
        q_deg=[median(v) for v in zip(*rows, strict=True)],
        drive_state=[0] * 6,
        span_deg=span,
    )


def trace(usb, *, expected=None):
    """Read cached samples after shutdown. No drive requests or changes."""
    info = ask(usb, "info")
    require(
        info.get("firmware") == FIRMWARE
        and info["phase"] in ("done", "fault")
        and info.get("disabled") is True
        and (expected is None or info == expected)
        and 0 <= info["trace_count"] <= encoder_log.trace_capacity(info),
        info,
    )
    samples = []
    for i in range(info["trace_count"]):
        a = ask(usb, f"trace {i}")
        require(
            a["n"] == i
            and a["ms"] == 8 * i
            and math.isfinite(a["ref"])
            and 0 <= a["mask"] <= 63
            and (a["mask"] == 63 or i >= info["cycles"]),
            a,
        )
        for field in ("out", "motor", "v", "effort"):
            require(len(a[field]) == 6 and all(map(math.isfinite, a[field])), field)
        encoder_log.drive_replies(info, a)
        samples.append(a)
    require(ask(usb, "info") == info, "controller state changed")
    return dict(info=info, samples=samples)


def record_encoders(usb, seconds):
    """Read-only data acquisition. Do not classify displacement or permit motion."""
    require(
        type(seconds) is int and 1 <= seconds <= 300, "record duration must be 1..300 s"
    )
    directory = encoder_log.new_capture()
    print(f"编码器记录 {directory}", file=sys.stderr, flush=True)
    rows = []
    stamp = datetime.now().astimezone().isoformat()
    start = time.monotonic()
    with (directory / "scans.jsonl").open("x", encoding="utf-8") as f:
        while True:
            sample = inspect(usb)
            row = dict(t=time.monotonic() - start, **sample)
            print(json.dumps(row, allow_nan=False), file=f, flush=True)
            rows.append(row)
            require(
                sample["info"] == rows[0]["info"],
                "controller state changed while recording",
            )
            if row["t"] - rows[0]["t"] >= seconds:
                break
            time.sleep(min(0.25, max(0, start + len(rows) * 0.25 - time.monotonic())))
    encoder_log.write_scan_csv(directory / "scans.csv", rows)
    encoder_log.write_json(directory / "window.json", encoder_log.window_summary(rows))
    report = dict(
        schema=1,
        source="disabled_encoder_log",
        actuation=False,
        motion_permitted=False,
        serial=SERIAL,
        started_at=stamp,
        revision=sample["info"]["zone_revision"],
        phase=sample["info"]["phase"],
        scans=len(rows),
        seconds=rows[-1]["t"] - rows[0]["t"],
        directory=str(directory),
    )
    encoder_log.write_json(directory / "context.json", report)
    return report


def home_status(current, path=HOME):
    """Signed output angles. Never wrap across the travel limits or issue a move."""
    home = json.loads(path.read_text())
    q = home["q_deg"]
    require(
        home.get("schema") == 1
        and home.get("serial") == SERIAL
        and home.get("source") == "signed_xout"
        and len(q) == 6
        and all(type(v) in (int, float) and abs(v) <= 180.001 for v in q),
        "invalid home",
    )
    axes = current["axes"]
    delta = [round(a["q_deg"] - v, 5) for a, v in zip(axes, q, strict=True)]
    outside = [a["id"] for a, v in zip(axes, q) if abs(v) > a["limit_deg"]]
    at_limit = [a["id"] for a, v in zip(axes, q) if abs(v) == a["limit_deg"]]
    try:
        active = json.loads((ROOT / "config/workcell.json").read_text())["revision"]
    except (KeyError, ValueError, OSError, TypeError):
        active = None
    board = current["info"]["zone_revision"]
    return dict(
        home_deg=q,
        relative_deg=delta,
        outside_limits=outside,
        at_limit=at_limit,
        overrides_deg=home.get("overrides_deg", {}),
        same_workcell=home["zone_revision"] == board,
        board_matches_local=active is not None and active == board,
        captured_at=home["captured_at"],
    )


def check_home(current, path=HOME):
    """Check a bare-arm joint interpolation offline. Never starts a move."""
    import mujoco as mj
    import numpy as np
    from trace_path import sample_path
    from twin_workspace import BARE, load_zones
    from zones import ZoneChecker

    cfg = load_zones()
    report = home_status(current, path)
    q = [a["q_deg"] for a in current["axes"]]
    goal = report["home_deg"]
    board = current["info"]["zone_revision"]
    report.update(
        actuation=False,
        start_deg=q,
        zone_revision=cfg["revision"],
        board_revision=board,
        board_matches_local=board == cfg["revision"],
        geometry_clear=False,
    )
    if report["outside_limits"]:
        return dict(report, error="joint_limit")
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    checker = ZoneChecker(model)
    spec = cfg["spec"]
    report["goal"] = checker.check(spec, [goal], BARE)
    try:
        trace = sample_path(q, BARE, "joint", goal, max_step_deg=0.2)
        route = checker.check(spec, trace["q_deg"], BARE)
    except ValueError as exc:
        return dict(report, error=str(exc))
    data = mj.MjData(model)
    contact = None
    for i, pose in enumerate(np.radians(trace["q_deg"])):
        data.qpos[:] = pose
        mj.mj_forward(model, data)
        if data.ncon:
            contact = i
            break
    limits = [a["limit_deg"] for a in current["axes"]]
    margin = [round(limit - abs(v), 5) for limit, v in zip(limits, goal, strict=True)]
    require(cfg == load_zones(), "workcell changed during check")
    return dict(
        report,
        path=route,
        contact_sample=contact,
        joint_margin_deg=margin,
        inside_jog_margin=min(margin) > 2,
        samples=len(trace["q_deg"]),
        tcp_mm=trace["end_tcp"][:3],
        geometry_clear=report["goal"]["ok"] and route["ok"] and contact is None,
    )


def save_home(usb, path=HOME):
    """Save a local reference only. Do not clear or program any drive encoder."""
    samples = []
    for i in range(13):
        if i:
            time.sleep(0.035)
        current = inspect(usb)
        axes = current["axes"]
        require(
            current["info"]["phase"] in ("idle", "done")
            and all(a["mapping_ok"] and abs(a["speed_rad_s"]) <= 0.05 for a in axes),
            current,
        )
        samples.append([a["q_deg"] for a in axes])
    span = [round(max(v) - min(v), 5) for v in zip(*samples)]
    require(max(span) < 0.1, "position changed during capture")
    data = dict(
        schema=1,
        serial=SERIAL,
        captured_at=datetime.now().astimezone().isoformat(),
        zone_revision=current["info"]["zone_revision"],
        q_deg=[median(v) for v in zip(*samples)],
        span_deg=span,
        samples=len(samples),
        source="signed_xout",
        limit_deg=[a["limit_deg"] for a in axes],
    )
    previous = None
    if path.exists():
        previous = path.with_name(f"home-{time.time_ns()}.json")
        with previous.open("xb") as f:
            f.write(path.read_bytes())
    with NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
        json.dump(data, f, indent=2, allow_nan=False)
        f.write("\n")
    Path(f.name).replace(path)
    return dict(
        saved=str(path),
        backup=str(previous) if previous else None,
        **home_status(current, path),
    )


def glide_duration(axis, level):
    require(
        (axis == 5 and level == J5_SWEEP_LEVEL)
        or (axis in (2, 3, 4, 5) and 1 <= level <= {2: 5, 3: 5, 4: 2, 5: 3}[axis]),
        "invalid profile",
    )
    if axis == 5 and level == J5_SWEEP_LEVEL:
        return J5_SWEEP_MS
    return 1160 + max(800, int(DEGREES[level] * (800 if axis <= 3 else 1600)))


def home_duration(axis, level):
    require(
        type(axis) is int
        and 2 <= axis <= 5
        and type(level) is int
        and 1 <= level <= HOME_LEVELS[axis - 1],
        "invalid home leg",
    )
    return 1360 + max(800, int(DEGREES[level] * (800 if axis <= 3 else 1464)))


def trial(
    usb,
    axis,
    sign,
    level,
    *,
    previous=None,
    advance=False,
    glide=False,
    home_leg=False,
    cable_test=False,
):
    require(
        1 <= axis <= 6 and sign in (-1, 1) and level in range(7 if glide else 4),
        "invalid request",
    )
    require(not glide or advance, "profile requires advance")
    require(
        not home_leg or (advance and glide and sign == 1 and previous is not None),
        "invalid home leg",
    )
    wrist_home = advance and axis == 6
    trim = wrist_home and level == 2
    if wrist_home:
        require(
            not glide and sign == -1 and level in (2, 3) and previous is not None,
            "invalid wrist home leg",
        )
    elif advance:
        require(
            2 <= axis <= 5 and sign == 1 and level > 0 and previous is not None,
            "invalid advance",
        )
    duration = (
        home_duration(axis, level)
        if home_leg
        else (2560 if trim else 3760)
        if wrist_home
        else glide_duration(axis, level)
        if glide
        else (0, 1760, 2160, 2800)[level]
        if advance
        else duration_ms(axis, level)
    )
    info = ask(usb, "info")
    if cable_test:
        import j6_cable

        require(
            (axis, sign, level) == (6, -1, 2)
            and previous is not None
            and not advance
            and info.get("phase") == "idle"
            and info.get("seq") == 0
            and info.get("cancelled") is False
            and info.get("j6_check") is True
            and info.get("paired_xout") is True
            and info.get("drive_trace") is True,
            "J6 专用检查未就绪",
        )
        bounds = j6_cable.check_board(info)
    else:
        require("j6_check" not in info, "当前固件仅支持现场按住进行 J6 线束检查")
    revision = json.loads((ROOT / "config/workcell.json").read_text())["revision"]
    require(
        info.get("firmware") == FIRMWARE
        and info["phase"] in ("idle", "done")
        and (
            not home_leg
            or info.get("home_steps" if info["phase"] == "idle" else "home_leg") is True
        )
        and (not trim or info.get("wrist_trim") is True)
        and (
            not wrist_home
            or (info.get("wrist_home") is True and info.get("paired_xout") is True)
        )
        and info["zone_revision"] == revision,
        info,
    )
    before = state(usb)
    if previous is not None:
        require(
            all(
                abs(a - b) < 0.12
                for a, b in zip(before["q_deg"], previous, strict=True)
            ),
            "position changed between steps",
        )
    try:
        direction = "+" if sign > 0 else "-"
        verb = (
            "homestp"
            if home_leg
            else "profile"
            if glide
            else "advance"
            if advance
            else "prepare"
        )
        wrist_command = "wrist-trim" if trim else "wrist-home"
        command = wrist_command if wrist_home else f"{verb} {axis} {direction} {level}"
        ready = ask(usb, "cable-test" if cable_test else command)
        require(
            ready["phase"] == "ready"
            and ready["axis"] == axis
            and ready["delta_deg"] == sign * DEGREES[level]
            and ready["duration_ms"] == duration
            and ready.get("advance", False) is advance
            and ready.get("glide", False) is glide
            and ready.get("home_leg", False) is home_leg
            and 0 < ready["token"] <= 0xFFFFFFFF,
            ready,
        )
        require(
            all(
                abs(a - b) < 0.12
                for a, b in zip(before["q_deg"], ready["q_deg"], strict=True)
            ),
            ready,
        )
        if cable_test:
            q6 = ready["q_deg"][5]
            require(abs(q6 - sum(bounds) / 2) <= 0.25, "J6 起点不符")
            j6_cable.check(q6, bounds=bounds)
            j6_cable.check(q6 - DEGREES[level], bounds=bounds)
        end = time.monotonic() + duration / 1000 + 1
        seq = 0
        stopping = False
        while time.monotonic() < end:
            seq += 1
            reply = ask(usb, "result" if stopping else f"pulse {ready['token']} {seq}")
            phase = reply["phase"]
            if phase in ("done", "fault"):
                require(reply["disabled"] is True, reply)
                # A valid negative response to the OFF scan (e.g. a wrist
                # still moving) must not discard the original fault trace.
                # Never poll through a transport error or unknown disable.
                post_stop_error = None
                try:
                    after = state(usb)
                except RuntimeError as exc:
                    error = exc.args[0] if exc.args else None
                    if not (
                        "trace_count" in reply
                        and isinstance(error, dict)
                        and error.get("ok") is False
                        and isinstance(error.get("error"), str)
                    ):
                        raise
                    post_stop_error = error
                    after = None
                moved = (
                    sign * reply["out_deg"] > MIN_RESPONSE_DEG
                    and sign * reply["pm_deg"] > MIN_RESPONSE_DEG
                )
                returned = (
                    sign * (reply["out_deg"] - reply["back_deg"]) > MIN_RESPONSE_DEG
                )
                ok = (
                    post_stop_error is None
                    and phase == "done"
                    and reply.get("firmware") == FIRMWARE
                    and reply.get("zone_revision") == revision
                    and reply.get("failed_axis") == 0
                    and (not trim or reply.get("wrist_trim") is True)
                    and reply["reason"] == "complete"
                    and reply["axis"] == axis
                    and (not cable_test or reply.get("j6_check") is True)
                    and reply.get("advance", False) is advance
                    and reply.get("glide", False) is glide
                    and reply.get("home_leg", False) is home_leg
                    and (
                        not wrist_home
                        or (
                            reply.get("paired_xout") is True
                            and reply.get("wrist_home") is True
                        )
                    )
                    and reply["cycles"] * 8 == duration
                )
                report = dict(
                    before=before,
                    target_deg=ready["delta_deg"],
                    result=reply,
                    after=after,
                    complete=ok,
                    moved=bool(level and ok and moved),
                    roundtrip=bool(not advance and level and ok and moved and returned),
                )
                if post_stop_error is not None:
                    report["post_stop_error"] = post_stop_error
                break
            if phase == "stopping":
                stopping = True
            else:
                require(
                    not stopping
                    and phase == "run"
                    and not reply["cancelled"]
                    and reply["seq"] == seq,
                    reply,
                )
            time.sleep(0.015)
        else:
            raise TimeoutError("no terminal result")
    except BaseException:
        with suppress(Exception):
            usb.command("estop")
        raise
    # Drain the cache after OFF confirmation, even if the post-stop
    # scan was rejected. Such a trial is never eligible for a next step.
    # A logging error ends this sequence without issuing any drive command.
    if "trace_count" in reply:
        if home_leg and reply["disabled"] is True and hasattr(usb, "begin_archive"):
            usb.begin_archive()
        cached = trace(usb, expected=reply)
        report["encoder_log"] = str(
            encoder_log.archive_trace(cached, serial=SERIAL, report=report)
        )
    return report


def demo(usb):
    """One pass, no queued MCU moves. Require a fresh, stationary start per step."""
    reports = []
    previous = None
    for axis, sign in DEMO:
        if previous is not None:
            time.sleep(0.45)
        print(f"J{axis}  指令 {sign * DEGREES[1]:+.1f}°", file=sys.stderr, flush=True)
        try:
            row = trial(usb, axis, sign, 1, previous=previous)
        except (RuntimeError, OSError, ValueError, KeyError) as e:
            return dict(complete=False, stopped_at=axis, error=str(e), steps=reports)
        reports.append(row)
        r = row["result"]
        print(
            f"    去程 {r['out_deg']:+.3f}°  失能后偏差 {r['last_deg']:+.3f}°  "
            f"{'往返通过' if row['roundtrip'] else '停止'}",
            file=sys.stderr,
            flush=True,
        )
        if not row["complete"] or not row["roundtrip"]:
            reason = r["reason"] if not row["complete"] else "roundtrip_unconfirmed"
            return dict(complete=False, stopped_at=axis, error=reason, steps=reports)
        previous = row["after"]["q_deg"]
    return dict(complete=True, steps=reports)


def j5_entry_status(current):
    """Show the fixed entry reference even after an ACK or a diagnostic jog."""
    info = current["info"]
    axes = current.get("axes", [])
    if (
        info.get("entry_guard") is not True
        or info.get("zone_revision") != J5_ENTRY_STATION
        or len(axes) != 6
    ):
        return []
    a = axes[4]
    if not (
        a["mapping_ok"] is True
        and a["ratio"] == 10
        and (
            -6.5 <= a["q_deg"] < -1
            or (
                info.get("window_signed") is True
                and j5_sweep_start(a["q_deg"], axes[3].get("q_deg", 5.21))
            )
        )
    ):
        return []
    # The PM register and the quantized MIT position can straddle the limit.
    # Always use the original J5 reference, not the most recent jog origin.
    gaps = {
        name: abs(a["q_deg"] + math.degrees(a[key]) - J5_ENTRY_OFFSET_DEG)
        for name, key in (("PM", "pm_rad"), ("MIT", "mit_rad"))
        if key in a
    }
    if not gaps or not all(map(math.isfinite, gaps.values())):
        return ["J5 跨段读数无效"]
    values = " ".join(f"{v:.4f}° ({name})" for name, v in gaps.items())
    labels = [f"J5 当前跨段差 {values}"]
    limit = info.get("entry_limit_deg", info.get("gap_limit_deg"))
    if (
        len(gaps) == 2
        and type(limit) in (float, int)
        and math.isfinite(limit)
        and limit > 0
    ):
        margin = limit - max(gaps.values())
        label = "超限" if margin < 0 else "剩余"
        labels.append(f"复位起始段{label} {abs(margin):.4f}°")
    return labels


def stop_description(info):
    reason = info.get("reason", "未知")
    if (
        reason == "command_effort"
        and "rejected_nm" in info
        and "effort_limit_nm" in info
    ):
        return (
            f"指令预估力矩 {info['rejected_nm']:+.3f} N·m，"
            f"达到或超过限值 {info['effort_limit_nm']:.3f} N·m，该帧未发送"
        )
    return {
        "target": "目标帧失败，旧固件未区分指令预检和通信错误",
        "target_pack": "目标帧编码检查失败，未发送",
        "target_state": "发送条件不满足，未发送",
        "target_timeout": "目标帧通信超时",
        "target_cancelled": "目标帧发送前已取消或超时",
        "target_bus": "目标帧 CAN 总线错误",
        "target_reply": "目标帧回包无效",
        "effort": "电机反馈力矩超限",
        "velocity": "电机反馈速度超限",
    }.get(reason, reason)


def monitor_status(current):
    info = current["info"]
    labels = ["六轴失能"]
    if info["phase"] == "fault":
        labels.append(f"故障锁定 {stop_description(info)}")
    if info.get("home_leg") is True:
        labels.append(
            f"J{info['axis']} 分段复位，跟随峰值 {info['max_lag_deg']:.3f}°，跨段峰值 {info['entry_peak_deg']:.3f}°"
        )
        return " · ".join(labels)
    if "brake_factor" in info and "j5_brake_nm" in info:
        labels.append(
            f"制动预检最多 {info['brake_factor']} 倍，J5 10° 段最多 {info['j5_brake_nm']:.2f} N·m"
        )
    if info.get("entry_gap_log_only") is True:
        labels.append(
            f"J5 复位起始段单段差仅记录，其他模式限值 {info['gap_limit_deg']:.3f}°"
        )
    elif "gap_limit_deg" in info:
        labels.append(f"运动轴双编码器检查开启，限值 {info['gap_limit_deg']:.3f}°")
    if "entry_limit_deg" in info:
        labels.append(f"J5 复位起始段跨段限值 {info['entry_limit_deg']:.3f}°")
    if "sweep_track_deg" in info:
        labels.append(
            f"J5 10° 跟随限值 {info['sweep_track_deg']:.3f}°，进度检查 {info['progress_ms']} ms"
        )
        if "window_limit_deg" in info:
            sign = "±" if info.get("window_signed") else ""
            labels.append(f"单端窗口位移上限 {sign}{info['window_limit_deg']:.2f}°")
        if "confirm_ms" in info:
            labels.append(
                f"持续停滞检查 {info['confirm_ms']} ms，整段 {info['sweep_ms'] / 1000:g} 秒"
            )
        if "min_progress_deg" in info:
            labels.append(f"J5 最低净前进量 {info['min_progress_deg']:g}°")
    elif "entry_track_deg" in info:
        labels.append(f"J5 起始段跟随限值 {info['entry_track_deg']:.3f}°")
    if info.get("reason") == "encoders" and info["failed_axis"] == info["axis"]:
        labels.append(f"J{info['axis']} 本段位移差峰值 {info['gap_deg']:.5f}°")
    if (
        info.get("axis") == 5
        and info.get("entry_guard") is True
        and info.get("glide") is True
        and (
            info.get("entry_peak_deg", 0) > 0
            or info.get("reason") == "cumulative_encoders"
        )
    ):
        labels.append(
            f"J5 上段峰值 {info['gap_deg']:.3f}°，跨段峰值 {info['entry_peak_deg']:.3f}°"
        )
    labels.extend(j5_entry_status(current))
    return " · ".join(labels)


def watch(usb, seconds):
    """Read-only monitor. Each line comes from six fresh status and register reads."""
    end = time.monotonic() + seconds
    print(
        "关节角度 (°)       J1       J2       J3       J4       J5       J6   限位检查"
    )
    while time.monotonic() < end:
        current = inspect(usb)
        near = [
            f"J{a['id']}"
            for a in current["axes"]
            if abs(a["q_deg"]) >= a["limit_deg"] - 2
        ]
        q = " ".join(f"{a['q_deg']:8.2f}" for a in current["axes"])
        msg = "距限位不足 2° 或超限 " + ",".join(near) if near else "关节角在范围内"
        print(
            f"{time.strftime('%H:%M:%S')}    {q}   {msg}   {monitor_status(current)}",
            flush=True,
        )
        time.sleep(0.25)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices=(
            "state",
            "inspect",
            "watch",
            "record",
            "save-home",
            "home-status",
            "home-check",
            "snapshot",
            "trace",
            "hold",
            "jog",
            "demo",
            "stop",
            "ack-fault",
            "timeout-status",
            "setup",
        ),
        nargs="?",
        default="state",
    )
    parser.add_argument("axis", type=int, choices=range(1, 7), nargs="?")
    parser.add_argument("--negative", action="store_true")
    parser.add_argument(
        "--level",
        choices=(1, 2, 3),
        type=int,
        help="jog only, 0.5 (default), 1 or 2 degrees",
    )
    parser.add_argument(
        "--seconds", type=int, default=30, help="watch or record duration, 1..300"
    )
    parser.add_argument("--save", type=Path)
    args = parser.parse_args()
    if (args.axis is not None) != (args.action in ("hold", "jog")):
        parser.error("only hold and jog require an axis")
    if args.action != "jog" and (args.negative or args.level is not None):
        parser.error("--negative and --level only apply to jog")
    if args.action in ("watch", "record") and (
        args.save or not 1 <= args.seconds <= 300
    ):
        parser.error("watch and record expect --seconds 1..300 without --save")
    if args.save and args.save.exists():
        parser.error("output already exists")
    usb = USB(DEVICE)
    try:
        if args.action == "watch":
            watch(usb, args.seconds)
            return
        if args.action == "record":
            report = record_encoders(usb, args.seconds)
        elif args.action == "inspect":
            report = inspect(usb)
        elif args.action == "home-status":
            report = home_status(inspect(usb))
        elif args.action == "home-check":
            report = check_home(inspect(usb))
        elif args.action == "snapshot":
            report = snapshot(usb)
        elif args.action == "trace":
            report = trace(usb)
        elif args.action == "save-home":
            report = save_home(usb)
        elif args.action == "state":
            info = ask(usb, "info")
            require(
                info.get("firmware") == FIRMWARE
                and info["phase"] in ("idle", "done", "fault"),
                info,
            )
            report = dict(info=info, state=state(usb))
        elif args.action in ("setup", "timeout-status"):
            info = ask(usb, "info")
            require(
                info.get("firmware") == FIRMWARE and info["phase"] in ("idle", "done"),
                info,
            )
            report = ask(usb, "timeout-status")
            if args.action == "setup":
                require(
                    not report["conflict_mask"] and report["saved"] is False, report
                )
                if not report["verified_100ms"]:
                    check = ask(usb, "set-timeout-100ms")
                    require(check["verified_100ms"] and check["saved"] is False, check)
                    report = ask(usb, "timeout-status")
                require(report["timeout_ticks"] == [2000] * 6, report)
        elif args.action == "ack-fault":
            report = ask(usb, "ack-fault")
        elif args.action == "stop":
            report = ask(usb, "estop")
        elif args.action == "demo":
            report = demo(usb)
        else:
            report = trial(
                usb,
                args.axis,
                -1 if args.negative else 1,
                (args.level or 1) if args.action == "jog" else 0,
            )
    finally:
        usb.port.close()
    text = json.dumps(report, ensure_ascii=False, allow_nan=False)
    print(text)
    if args.save:
        with args.save.open("x") as out:
            print(text, file=out)
    if (
        not report.get("geometry_clear", True)
        or not report.get("complete", True)
        or (args.action == "jog" and not report["roundtrip"])
    ):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
