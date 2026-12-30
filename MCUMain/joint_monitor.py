"""Read disabled six-axis samples for offline planning with the joint firmware."""

from datetime import datetime
import math
from pathlib import Path
from statistics import median
import time

from approach import STAGE, SYNC_STAGE, STATION
import j6_cable
from bench_feedback import MAX_GAP, MIN_SECONDS, PERIOD, number, stationarity
from jog import SERIAL, require
from model.generate import LIMIT_DEG

DEVICE = Path(
    f"/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Joint_Control_{SERIAL}-if00"
)
PHASE = "monitor"
LEGACY = "site_unavailable"
WINDOW = 17
MAX_SCANS = 49


def problem(report):
    name = report.get("error") or report.get("reason")
    axis = report.get("axis")
    if name in ("can_rx_timeout", "can_tx_timeout", "can_tx_error", "can_bus_off"):
        # Polling stops at the first timeout. The axis identifies the request,
        # not the cause of the outage or the state of the other five drives.
        where = f"（轮询至 J{axis}）" if axis else ""
        phase = {
            "can_rx_timeout": "回包超时", "can_tx_timeout": "发送超时",
            "can_tx_error": "发送失败", "can_bus_off": "总线关闭（bus-off）",
        }[name]
        return f"CAN {phase}{where}，未取得完整六轴反馈，请检查驱动供电和总线连接"
    reason = {
        "aux_stop": "H1.7 辅助停止输入开路、异常或尚未人工复查",
        "can": "CAN 通信异常，请检查电机供电和连接",
        "can_start": "CAN 未启动",
        "can_pending": "CAN 上次发送尚未取消，需检查总线并重启主控",
        "can_stop": "CAN 控制器未正常停止，需检查总线并重启主控",
        "can_reply": "CAN 回复迟到、重复或格式不符",
        "watchdog_changed": "电机通信看门狗配置发生变化",
        "drive": f"驱动器报警，状态码 {report.get('drive_state')}",
        "enabled": "驱动器仍在使能",
        "temperature": "驱动器或电机温度过高",
        "mode": "驱动器模式不匹配",
        "mapping": "电机量程或减速比不匹配",
        "moving": "关节仍在运动",
    }.get(name, "六轴状态未确认")
    return (f"J{axis} " if axis else "") + reason


def info_for(usb, *, allow_usb_motion=False):
    info = usb.command("info")
    require(
        info.get("ok") is True
        and info["firmware"] == "joint-program"
        and info["state"] in (PHASE, LEGACY)
        and (
            info["usb_motion"] is False
            or (allow_usb_motion and info["usb_motion"] is True)
        )
        and info["axes"] == 6
        and info["phase"] == -1,
        "请核对主控固件及运行状态",
    )
    if info["state"] == PHASE:
        if "boot_retries" in info or "j6_limits_deg" in info:
            j6_cable.check_board(info)
        require(
            info["motion_permitted"] is False
            and type(info["fault"]) is int
            and info["fault"] in (0, 1),
            "联动状态异常",
        )
        if "stop_feedback" in info:
            require(
                info["stop_feedback"] == "encoder"
                and info.get("stop_window_ms") == MIN_SECONDS * 1000
                and info.get("max_gap_ms") == MAX_GAP * 1000,
                "停稳观测参数与主控不匹配",
            )
    else:
        require(info["fault"] == -1, "旧版固件状态异常")
    return info


def acknowledge(usb, *, allow_usb_motion=False):
    before = info_for(usb, allow_usb_motion=allow_usb_motion)
    require(before["state"] == PHASE, "此固件没有主控清故障接口")
    result = usb.command("ack-fault")
    require(result.get("ok") is True, problem(result))
    after = info_for(usb, allow_usb_motion=allow_usb_motion)
    require(
        after["state"] == PHASE
        and result["actuation"] is False
        and result["motion_permitted"] is False
        and result["fault"] == after["fault"] == 0
        and result["observed_disabled_mask"] == after["observed_disabled_mask"] == 63
        and result["watchdog_ok_mask"] == after["watchdog_ok_mask"]
        and ("desk_inhibit" not in before or after.get("desk_inhibit") is False)
        and (
            "aux_contact" not in before
            or (
                after.get("aux_contact") == "closed"
                and after.get("aux_latched") is False
                and after.get("aux_generation") == before.get("aux_generation")
            )
        )
        and result["cleared"] is bool(before["fault"]),
        "清除后未确认六轴失能",
    )
    if before.get("desk_inhibit") is True:
        return dict(result, desk_released=True)
    return result


def watchdog_text(row):
    ticks = row.get("timeout_ticks")
    if ticks is None:
        mask = row.get("watchdog_ok_mask")
        if mask is None:
            return "未取得驱动超时配置"
        return "六轴通信超时 100 ms" if mask == 63 else "驱动通信超时配置不匹配"
    if ticks == [2000] * 6:
        return "六轴通信超时 100 ms"
    if ticks == [0] * 6:
        return "六轴通信超时均为 0"
    changed = "、".join(f"J{i}={v}" for i, v in enumerate(ticks, 1) if v != 2000)
    return f"通信超时计数异常 {changed}"


def stop_text(row):
    state = row.get("stop_state")
    if state == "observed_still":
        return f"采样时编码器已停稳 {row['quiet_ms'] / 1000:.1f} 秒"
    return {
        "moving": "编码器仍有变化",
        "sample_gap": "采样中断，停稳计时已重置",
        "sampling": "编码器停稳观测中",
        "watchdog_mismatch": "驱动通信超时配置不匹配，未确认停稳",
    }.get(state, "无板上停稳读数")


def check_feedback(r):
    """Check a read-only frame independently of the proposed route."""
    require(r.get("ok") is True, problem(r))
    require(
        r["actuation"] is False
        and r["motion_permitted"] is False
        and type(r["observed_disabled_mask"]) is int
        and r["observed_disabled_mask"] == 63
        and r["zone_revision"] == STATION
        and type(r["sample_us"]) is int
        and r["sample_us"] > 0
        and type(r["wrist_first_path_ok"]) is bool,
        "六轴失能反馈或工作区版本异常",
    )
    if "timeout_ticks" in r:
        ticks = r["timeout_ticks"]
        require(
            isinstance(ticks, list)
            and len(ticks) == 6
            and all(type(t) is int and 0 <= t <= 0xFFFFFFFF for t in ticks)
            and type(r.get("watchdog_ok_mask")) is int
            and r["watchdog_ok_mask"]
            == sum(1 << i for i, t in enumerate(ticks) if t == 2000),
            "驱动通信超时读数与主控状态不符",
        )
    if "stop_state" in r or "quiet_ms" in r:
        state, ms = r.get("stop_state"), r.get("quiet_ms")
        require(
            "timeout_ticks" in r
            and type(ms) is int
            and 0 <= ms <= r["sample_us"] // 1000
            and (state == "watchdog_mismatch") == (r["watchdog_ok_mask"] != 63)
            and (
                (state == "observed_still" and ms >= MIN_SECONDS * 1000)
                or (state == "sampling" and ms < MIN_SECONDS * 1000)
                or (state in ("moving", "sample_gap", "watchdog_mismatch") and ms == 0)
            ),
            "停稳读数与时间或看门狗状态不符",
        )
    for k in ("q_deg", "pm_rad", "speed_rad_s", "stage_deg"):
        require(
            isinstance(r[k], list) and len(r[k]) == 6 and all(map(number, r[k])),
            "六轴数据不完整",
        )
    for i in range(6):
        require(
            abs(r["q_deg"][i]) <= 180.001
            and abs(r["pm_rad"][i]) < 12.5
            and (
                abs(r["stage_deg"][i] - STAGE[i]) < 1e-4
                or abs(r["stage_deg"][i] - SYNC_STAGE[i]) < 1e-4
            ),
            f"J{i + 1} 反馈超出范围或复位目标不匹配",
        )


def path_problem(r):
    outside = [
        f"J{i + 1} {q:.2f}°" for i, q in enumerate(r["q_deg"]) if abs(q) > LIMIT_DEG[i]
    ]
    if outside:
        return "超出模型范围，" + "、".join(outside)
    if not r["wrist_first_path_ok"]:
        return "当前姿态的 J5 优先复位路径未通过板上检查"
    return ""


def check_row(r):
    check_feedback(r)
    reason = path_problem(r)
    require(not reason, reason)
    gravity = r["gravity_model_nm"]
    require(
        isinstance(gravity, list) and len(gravity) == 6 and all(map(number, gravity)),
        "重力估计无效",
    )


def _window(rows, phase):
    times, qs, motors, speeds = [], [], [], []
    for r in rows:
        t = (r["sample_us"] - rows[0]["sample_us"]) / 1e6
        require(not times or 0 < t - times[-1] <= MAX_GAP, "主控采样时间不连续")
        times.append(t)
        qs.append(r["q_deg"])
        motors.append(
            [math.degrees(x) * (-1 if i == 4 else 1) for i, x in enumerate(r["pm_rad"])]
        )
        speeds.append(list(map(abs, r["speed_rad_s"])))
    return stationarity(times, qs, motors, speeds, STATION, phase), qs, motors


def snapshot(rows, at, phase=PHASE):
    """Keep the original board frames separate from jog-v7 commissioning data."""
    require(
        phase in (PHASE, LEGACY)
        and 2 <= len(rows) <= 100
        and isinstance(at, str)
        and at,
        "缺少板上观测",
    )
    for r in rows:
        check_row(r)
        require(("stop_state" in r) == ("stop_state" in rows[0]), "停稳反馈不连续")
        require(
            r.get("timeout_ticks") == rows[0].get("timeout_ticks"),
            "采样期间驱动通信超时计数改变",
        )
    report, qs, motors = _window(rows, phase)
    require(report["observed_still"], "采样期间姿态不稳定")
    if "stop_state" in rows[-1]:
        require(rows[-1]["stop_state"] == "observed_still", stop_text(rows[-1]))
    offsets = [
        median(q[i] - pm[i] for q, pm in zip(qs, motors, strict=True)) for i in range(6)
    ]
    snap = dict(
        at=at,
        serial=SERIAL,
        source="joint-program",
        phase=phase,
        revision=STATION,
        actuation=False,
        motion_permitted=False,
        drive_state=[0] * 6,
        q_deg=[median(v) for v in zip(*qs, strict=True)],
        span_deg=[a["span_deg"] for a in report["axes"]],
        observation=report,
        encoder_offsets_deg=offsets,
        samples=rows,
    )
    if "stop_state" in rows[-1]:
        snap["stop_feedback"] = "encoder"
    return snap


def validate(snap):
    # Preserve saved monitor snapshots from firmware before encoder reporting.
    expected = snapshot(snap["samples"], snap["at"], snap["phase"])
    if "stop_feedback" in expected and snap.get("power_feedback") is False:
        expected["power_feedback"] = False  # Older snapshots included this capability.
    if (
        "stop_feedback" not in expected
        and snap.get("motion_blocker") == "site_inputs_missing"
    ):
        expected["motion_blocker"] = snap["motion_blocker"]
    require(
        snap == expected,
        "板上观测与快照不匹配",
    )


def feedback_snapshot(rows, at):
    """Reconstruct a stationary MOVEJ observation without assuming a J5-first path."""
    require(len(rows) == WINDOW and isinstance(at, str) and at, "缺少连续六轴反馈")
    for row in rows:
        check_feedback(row)
        require(row.get("watchdog_ok_mask") == 63, "驱动超时配置改变")
    report, qs, motors = _window(rows, PHASE)
    require(
        report["observed_still"] and rows[-1].get("stop_state") == "observed_still",
        "未取得连续停稳记录",
    )
    return dict(
        source="disabled_feedback",
        at=at,
        actuation=False,
        motion_permitted=False,
        samples=rows,
        observation=report,
        q_deg=[median(v) for v in zip(*qs, strict=True)],
        encoder_offsets_deg=[
            median(q[i] - pm[i] for q, pm in zip(qs, motors, strict=True))
            for i in range(6)
        ],
    )


def capture(
    usb,
    *,
    diagnostics=False,
    feedback_only=False,
    prefer_movej=False,
    allow_usb_motion=False,
    initial_info=None,
):
    """Wait for a new stationary window after drift. Never mix pre/post-drift samples."""
    info = (
        initial_info
        if initial_info is not None
        else info_for(usb, allow_usb_motion=allow_usb_motion)
    )
    require(info["fault"] != 1, problem(info))
    if prefer_movej and info.get("local_job") is False and "boot_retries" in info:
        feedback_only = True
    rows = []
    due = time.monotonic()
    for _ in range(MAX_SCANS):
        time.sleep(max(0, due - time.monotonic()))
        due = time.monotonic() + PERIOD
        row = usb.command("inspect")
        check_feedback(row)
        if "j6_limits_deg" in info:
            require(
                max(
                    abs(a - b)
                    for a, b in zip(row["stage_deg"], SYNC_STAGE, strict=True)
                )
                < 1e-4,
                "主控阶段目标发生变化",
            )
        require(
            ("stop_state" in row) == ("stop_feedback" in info),
            "主控停稳反馈缺失或不一致",
        )
        if rows:
            require(
                row.get("timeout_ticks") == rows[0].get("timeout_ticks"),
                "采样期间驱动通信超时计数改变",
            )
            require(
                0 < row["sample_us"] - rows[-1]["sample_us"] <= MAX_GAP * 1e6,
                "主控采样时间不连续",
            )
        if info["state"] == PHASE:
            require(
                row["watchdog_ok_mask"] == info["watchdog_ok_mask"],
                "看门狗配置已变，请重新采样",
            )
        rows.append(row)
        if len(rows) < WINDOW:
            continue
        recent = rows[-WINDOW:]
        report, _, _ = _window(recent, info["state"])
        if row.get("stop_state") == "watchdog_mismatch":
            break
        if (
            report["observed_still"]
            and ("stop_state" not in row or row["stop_state"] == "observed_still")
            and (feedback_only or not any(map(path_problem, recent)))
        ):
            break
    # The controller and the drives share one supply. Only live drive
    # feedback can confirm stillness. A lost connection invalidates the scan.
    after = usb.command("info")
    if "stop_feedback" in info:
        info = dict(info)
        after = dict(after)
        info.pop("power_feedback", None)
        after.pop("power_feedback", None)
    require(after == info, "读取期间主控状态改变")
    at = datetime.now().astimezone().isoformat()
    reason = (
        ""
        if feedback_only
        else next((why for r in reversed(recent) if (why := path_problem(r))), "")
    )
    if not report["observed_still"]:
        reason = "六轴还未停稳"
    if "j6_limits_deg" in info and not all(
        j6_cable.allowed(r["q_deg"][5], bounds=j6_cable.check_board(info)) for r in recent
    ):
        reason = "J6 限位余量不足，保留读数并停止规划"
    if "stop_state" in recent[-1] and recent[-1]["stop_state"] != "observed_still":
        reason = stop_text(recent[-1])
    if diagnostics and reason:
        # A display-only observation deliberately has no planning snapshot schema.
        return dict(
            source="display_only",
            at=at,
            reason=reason,
            latest=rows[-1],
            actuation=False,
            motion_permitted=False,
        )
    require(not reason, reason)
    if feedback_only:
        # For comparing a separate MOVEJ preview. This is not a validated
        # wrist-first trajectory snapshot or a permit to energize drives.
        require(
            info["state"] == PHASE
            and info.get("watchdog_ok_mask") == 63
            and row.get("stop_state") == "observed_still",
            "未取得连续停稳记录",
        )
        return feedback_snapshot(recent, at)
    return snapshot(recent, at, info["state"])


def native_snapshot(rows, at, limits=None, targets=None):
    """Build a stationary observation from unmodified control-v1 STATE data."""
    require(len(rows) == WINDOW and isinstance(at, str) and at, "原生快照缺少连续反馈")
    tool_rev = rows[0].get("tool_rev")
    require(type(tool_rev) is int and 1 <= tool_rev <= 0xFFFFFFFF, "末端版本无效")
    samples = []
    for row in rows:
        require(
            row["enabled"] is False and row["locked"] is True
            and row["mode"] == "LOCKED" and row["fault"] is None
            and row["aux"] == 0 and not row["aux_latched"] and not row["desk_inhibit"]
            and row["drive_state"] == [0] * 6
            and row["zone_rev"] == 1 and row.get("tool_type") == "bare"
            and type(row.get("tool_rev")) is int and row["tool_rev"] == tool_rev
            and row["watchdog_ok_mask"] == 63 and row["timeout_ticks"] == [2000] * 6
            and type(row["at_ms"]) is int and row["at_ms"] >= 0,
            "主控未确认停稳、失能或驱动配置",
        )
        for key in ("q_deg", "pm_rad", "velocity_rad_s"):
            require(len(row[key]) == 6 and all(map(number, row[key])), key)
        j6_cable.check(row["q_deg"][5], 0)
        samples.append(dict(row, sample_us=row["at_ms"] * 1000, speed_rad_s=row["velocity_rad_s"]))
    report, qs, motors = _window(samples, PHASE)
    require(report["observed_still"] and rows[-1]["stop_state"] == "observed_still",
            "原生端点未确认连续停稳")
    metadata = {}
    if limits is not None:
        require(isinstance(limits, list) and len(limits) == 6, "主控限位无效")
        bounds = j6_cable.check_board({"j6_limits_deg": limits[5]})
        metadata = dict(limits_deg=limits, j6_limits_deg=list(bounds))
        if targets is not None:
            import desk_run
            metadata["target_limits_deg"] = targets
            desk_run.joint_intervals(metadata)
    return dict(**metadata, source="control-v1", at=at, phase=PHASE, revision=STATION, samples=rows,
                drive_state=rows[-1]["drive_state"], observation=report,
                q_deg=[median(axis) for axis in zip(*qs, strict=True)],
                encoder_offsets_deg=[
                    median(q[i] - pm[i] for q, pm in zip(qs, motors, strict=True))
                    for i in range(6)
                ])


def validate_native(snapshot):
    require(snapshot == native_snapshot(snapshot["samples"], snapshot["at"], snapshot.get("limits_deg"), snapshot.get("target_limits_deg")),
            "原生快照与采样不一致")


def capture_native(usb):
    profile = usb.hello()
    require(profile.get("station") == STATION and profile.get("profile") == "desk-posvel",
            "主控工位或控制模式不符")
    rows = []
    for _ in range(MAX_SCANS):
        row = usb.state()
        require(not row["enabled"], "实机仍在保持，可在六轴调试窗口查看实时状态")
        require(not row["fault"], f"主控故障 {row['fault']}")
        rows = (rows + [row])[-WINDOW:]
        if len(rows) == WINDOW and row["stop_state"] == "observed_still":
            config = usb.get_joint_config() if "GET_JOINT_CONFIG" in profile.get("ops", ()) else {}
            return native_snapshot(rows, datetime.now().astimezone().isoformat(),
                                   config.get("limits_deg"), config.get("target_limits_deg"))
        time.sleep(PERIOD)
    raise RuntimeError("主控未确认连续停稳")
