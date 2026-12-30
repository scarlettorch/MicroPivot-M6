"""Desktop trajectory preview with disabled feedback and controller fault acknowledgement."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import random
import time
from threading import Event
import tkinter as tk
from tkinter import ttk

import mujoco as mj
import numpy as np
from PIL import Image, ImageTk

import jog
import joint_monitor
import j6_cable
import bench_feedback
import desk_run
import desk_home
from approach import Check, MANUAL_ORIGIN, ORIGIN, STAGE, SYNC_STAGE, STATION, choose
from home_preview import (
    cable_snapshot,
    check,
    repeat_virtual,
    select_target,
    wrist_schedule_ms,
)
from tools.joint_home_check import (
    read_plan,
    synchronized_snapshot,
    validate_synchronized,
)
from twin_workspace import strict_loads

KINDS = ("复位后到指定位姿", "复位后到关节角", "仅复位")
HEADERS = (("X", "Y", "Z", "滚转", "俯仰", "偏航"), tuple(f"J{i}" for i in range(1, 7)))
DEFAULTS = ((7, -122, 178, -125.87775, 2.65913, -178.61192), (-88, 50, 110, 2, 61, -88))
# The controller owns the motion profile. By default one preview leg becomes
# one MOVEJ; an explicit limit remains available for diagnostics only.
REAL_SEGMENT_MAX_DELTA = None


def real_target(mode, result):
    """Return the joint target for an explicitly requested real USB run."""
    if mode == 2:
        return [float(v) for v in desk_run.load_home()]
    target = result.get("with_gravity_model", {}).get("target")
    if not target or not target.get("end_deg"):
        raise RuntimeError("当前预览没有可执行的关节目标")
    return [float(v) for v in target["end_deg"]]


def validate_real_path(current, target):
    """Recheck a GUI target against the live disabled pose before USB dispatch."""
    q = np.asarray(current, dtype=float)
    goal = np.asarray(target, dtype=float)
    jog.require(q.shape == (6,) and goal.shape == (6,), "实机目标必须包含六个关节")
    jog.require(np.isfinite(q).all() and np.isfinite(goal).all(), "实机目标包含无效角度")
    j6_cable.check_trace([q[5], goal[5]])
    Check().path(q, goal)
    return goal.tolist()


def split_real_path(current, target, max_delta=None):
    """Validate one planned leg, optionally splitting for diagnostics."""
    q = np.asarray(current, dtype=float)
    goal = np.asarray(target, dtype=float)
    jog.require(
        q.shape == (6,) and goal.shape == (6,), "实机目标必须包含六个关节"
    )
    jog.require(
        np.isfinite(q).all() and np.isfinite(goal).all(), "实机目标包含无效角度"
    )
    if max_delta is None:
        return [validate_real_path(current, target)]
    jog.require(max_delta > 0, "实机分段角度无效")
    steps = max(1, int(np.ceil(np.max(np.abs(goal - q)) / max_delta)))
    waypoints = []
    start = q.copy()
    for index in range(1, steps + 1):
        waypoint = start + (goal - start) * (index / steps)
        waypoints.append(validate_real_path(q, waypoint))
        q = waypoint
    return waypoints


def _desk_duration_ms(value):
    """Round a preview duration up to the desk firmware's 8 ms grid."""
    value = int(value)
    return max(1000, ((value + 7) // 8) * 8)


def real_duration_ms(mode, result, requested_ms):
    """Use at least the planned duration, while honoring a longer user value."""
    if mode == 2:
        moves = result.get("with_gravity_model", {}).get("moves", [])
        jog.require(len(moves) >= 2, "当前预览没有复位时长")
        return max(
            _desk_duration_ms(moves[1]["duration_ms"]),
            _desk_duration_ms(requested_ms),
        )
    return _desk_duration_ms(requested_ms)


def _split_duration_ms(value, count):
    total = _desk_duration_ms(value)
    count = max(1, int(count))
    total = max(total, count * 1000)
    base = (total // 8) // count * 8
    remainder = total - base * count
    result = [base] * count
    for index in range(remainder // 8):
        result[index % count] += 8
    return result


def real_waypoints(mode, result, current, target_duration_ms):
    """Expand a validated preview into executable home and target legs."""
    run = result.get("with_gravity_model", {})
    moves = run.get("moves", [])
    jog.require(len(moves) >= 2, "当前预览没有完整的复位轨迹")
    q = np.asarray(current, dtype=float)
    goals = []
    durations = []
    if run.get("wrist_first"):
        stage = np.asarray(real_target(mode, result), dtype=float) if mode == 2 else STAGE
        via = q.copy()
        via[4] = float(run["wrist_target_deg"])
        first = split_real_path(q, via, REAL_SEGMENT_MAX_DELTA)
        goals.extend(first)
        durations.extend(_split_duration_ms(wrist_schedule_ms(q, stage)[0], len(first)))
        q = via
        home_goal = stage.tolist() if mode == 2 else moves[1]["goal_deg"]
        home = split_real_path(q, home_goal, REAL_SEGMENT_MAX_DELTA)
        goals.extend(home)
        durations.extend(_split_duration_ms(wrist_schedule_ms(current, stage)[2], len(home)))
        q = np.asarray(home_goal, dtype=float)
    else:
        home_goal = moves[1]["goal_deg"]
        home = split_real_path(q, home_goal, REAL_SEGMENT_MAX_DELTA)
        goals.extend(home)
        durations.extend(_split_duration_ms(moves[1]["duration_ms"], len(home)))
        q = np.asarray(home_goal, dtype=float)
    if mode != 2:
        target = real_target(mode, result)
        target_parts = split_real_path(q, target, REAL_SEGMENT_MAX_DELTA)
        goals.extend(target_parts)
        durations.extend(_split_duration_ms(target_duration_ms, len(target_parts)))
    return [(goal, duration) for goal, duration in zip(goals, durations, strict=True)]


def read_only():
    if desk_run.native_port():
        usb = desk_run.connect()
        try:
            first = usb.state()
            desk_home.check_stop(first)
            if first["enabled"] and usb.profile.get("fixed_target"):
                state = desk_home.observe(usb)
                snap = dict(source="control-v1-hold", q_deg=state["q_deg"],
                            state=state, revision=usb.profile["station"])
                origin_for(snap)
                return snap
            if first["watchdog_ok_mask"] != 63:
                raise RuntimeError("驱动通信超时配置不匹配，确认失能后点击‘清除故障’再采样")
            return joint_monitor.capture_native(usb)
        finally:
            usb.close()
    joint = joint_monitor.DEVICE.exists()
    for attempt in range(2):
        try:
            usb = jog.USB(str(joint_monitor.DEVICE) if joint else jog.DEVICE)
            try:
                if not joint:
                    return bench_feedback.capture(usb)
                info = usb.command("info")
                if info.get("firmware") == "joint-program" and info.get("usb_motion") is True:
                    desk = usb.command("desk-status")
                    if (
                        desk.get("state") == "running"
                        or desk.get("power") is True
                        or desk.get("started") is True
                    ):
                        raise RuntimeError(
                            "实机仍在目标姿态保持，请先点击‘释放实机保持’"
                        )
                row = joint_monitor.capture(
                    usb,
                    diagnostics=True,
                    prefer_movej=True,
                    allow_usb_motion=True,
                    initial_info=info,
                )
                if row["source"] != "disabled_feedback":
                    return row
                live = read_plan(usb, "live")
                info = joint_monitor.info_for(usb, allow_usb_motion=True)
                jog.require(
                    info["fault"] == 0
                    and info["observed_disabled_mask"] == info["watchdog_ok_mask"] == 63
                    and info.get("local_job") is False,
                    "采样结束时主控状态变化",
                )
                return synchronized_snapshot(row, live)
            finally:
                usb.port.close()
        except OSError:
            if not joint or attempt:
                raise
            time.sleep(1)


def query_nearby(pose, policy, mm, deg):
    """Query the live controller only. No PLAN, enable or automatic substitution."""
    jog.require(len(pose) == 6 and np.isfinite(pose).all()
                and max(map(abs, pose[:3])) <= 1000 and max(map(abs, pose[3:])) <= 180,
                "请检查 XYZ 和 RPY 的范围")
    jog.require(0 <= mm <= 100 and 0 <= deg <= 45, "容差范围为 0–100 mm 和 0–45°")
    jog.require(desk_run.native_port(), "需要原生 USB 控制口")
    usb = desk_run.connect()
    try:
        state = usb.state()
        desk_home.check_stop(state)
        jog.require(usb.profile.get("station") == STATION and state["tool_type"] == "bare",
                    "当前桌面预览仅适用于本工位裸座")
        return usb.reachability(pose[:3], pose[3:], policy=policy,
                                position_tolerance_mm=mm, orientation_tolerance_deg=deg)
    finally:
        usb.close()


def read_home_preview():
    """Sample again, without enabling, releasing or acknowledging the drives."""
    usb = desk_run.connect()
    try:
        route = desk_home.preview(usb)
    finally:
        usb.close()
    return route, route_path(route)


def route_path(route):
    start = route.start
    if route.holding_goal:
        return np.radians([start, start])
    parts = [np.asarray([start])]
    for leg in route.legs:
        parts.append(desk_home.drive_profile(start, leg.goal, leg.ms, period=.001)[1:])
        start = leg.goal
    path = np.vstack(parts)
    if len(path) == 1:
        path = np.repeat(path, 2, axis=0)
    return np.radians(path)


def preview_native_target(mode, values, seconds):
    """Preview from fresh feedback. Do not submit either leg."""
    from protocol_v1_planner import inverse
    from twin_workspace import BARE

    jog.require(mode in (0, 1) and len(values) == 6 and np.isfinite(values).all(),
                "需要六个有效坐标或角度")
    jog.require(1 <= seconds <= 120, "实机时长须在 1–120 秒内")
    ms = int(np.ceil(seconds * 50)) * 20
    usb = desk_run.connect()
    try:
        route = desk_home.preview(usb)
        planner = desk_home.Planner(limits=desk_run.live_limits(usb))
        jog.require(usb.get_tool()["tool"]["type"] == "bare" and
                    usb.get_zone()["spec"] == planner.cfg["spec"], "裸座或工位配置不符")
        start = route.start if route.holding_goal else route.legs[-1].goal
        if mode == 0:
            options = inverse(list(start), BARE, values)
            usb.request("IK", dict(xyz_mm=values[:3], rpy_deg=values[3:],
                                   tool_rev=usb.profile["tool_rev"]))
        else:
            options = [values]
        reason = None
        for q in options:
            try:
                target = planner.segment(start, q, ms, True)
                break
            except RuntimeError as exc:
                reason = reason or exc
        else:
            raise reason or RuntimeError("未找到可用的逆解")
        first = route.legs[0] if route.legs else target
        plan = usb.plan_movej(first.goal, first.ms / 1000)
        jog.require(not plan.get("preview_only") and
                    np.allclose(plan["start_deg"], route.start, rtol=0, atol=.1) and
                    np.allclose(plan["end_deg"], first.goal, rtol=0, atol=.001),
                    "主控预览起点或目标已变化，请重试")
        path = route_path(route)
        last = desk_home.drive_profile(start, target.goal, target.ms, period=.001)
        return route, target, len(path) - 1, np.vstack((path, np.radians(last[1:])))
    finally:
        usb.port.close()


def execute_native_target(usb, route, target):
    """Recheck the preview before homing and check again from the actual hold."""
    planner = desk_home.Planner(limits=desk_run.live_limits(usb))
    jog.require(usb.get_tool()["tool"]["type"] == "bare" and
                usb.get_zone()["spec"] == planner.cfg["spec"], "裸座或工位配置不符")
    start = route.start if route.holding_goal else route.legs[-1].goal
    planner.segment(start, target.goal, target.ms, True)
    before = desk_home.observe(usb)
    jog.require(before["enabled"] == route.held
                and np.allclose(before["q_deg"], route.start, rtol=0, atol=.1)
                and desk_home._holding_goal(before, planner.goal) == route.holding_goal,
                "起点或复位记录有变化，请重新预览")
    desk_home.home(usb, route=route)
    current = desk_home.observe(usb)
    jog.require(desk_home._holding_goal(current, planner.goal), "复位目标未保持")
    checked = planner.segment(current["q_deg"], target.goal, target.ms, True)
    jog.require(checked.ms == target.ms, "实际复位姿态所需时长有变化，请重新预览")
    return desk_run._native_move(usb, current["q_deg"], list(checked.goal), checked.ms)


def acknowledge_fault():
    if desk_run.native_port():
        usb = desk_run.connect()
        try:
            before = usb.state()
            desk_home.check_stop(before, clearing=True)
            jog.require(not before["enabled"] and not before["task_id"]
                        and before["drive_state"] == [0] * 6, "清除故障前请确认六轴失能")
            result = usb.request("CLEAR_FAULT")
            state = usb.wait_disabled(3)
            jog.require(result["locked"] and not state["fault"], "主控故障仍存在")
            return dict(state, cleared=result.get("cleared", True))
        finally:
            usb.close()
    usb = jog.USB(str(joint_monitor.DEVICE))
    try:
        return joint_monitor.acknowledge(usb, allow_usb_motion=True)
    finally:
        usb.port.close()


def origin_for(snapshot):
    if snapshot.get("source") == "control-v1-hold":
        state = snapshot["state"]
        jog.require(
            snapshot["revision"] == STATION and snapshot["q_deg"] == state["q_deg"]
            and state["phase"] == 5 and state["enabled"] and not state["fault"]
            and not state["task_id"] and not state["aux"] and not state["aux_latched"]
            and not state["desk_inhibit"] and state["drive_state"] == [1] * 6
            and state["watchdog_ok_mask"] == 63 and state["timeout_ticks"] == [2000] * 6,
            "六轴保持状态或工位不符",
        )
        j6_cable.check(state["q_deg"][5])
        return None
    if snapshot.get("source") == "display_only":
        raise ValueError("该姿态仅供查看，请待停稳后重新采样")
    if snapshot.get("source") == "control-v1":
        joint_monitor.validate_native(snapshot)
        return None
    if snapshot.get("source") == "joint-movej":
        validate_synchronized(snapshot)
        return None
    if snapshot.get("source") == "joint-program":
        joint_monitor.validate(snapshot)
        return None
    jog.require(
        snapshot["revision"] == STATION
        and snapshot["drive_state"] == [0] * 6
        and snapshot["serial"] == jog.SERIAL
        and snapshot["actuation"] is False
        and snapshot["phase"] in ("idle", "done", "fault")
        and len(snapshot["span_deg"]) == 6
        and all(type(d) in (float, int) and 0 <= d < 0.1 for d in snapshot["span_deg"])
        and snapshot["source"] == "signed_xout",
        "起点与工位或设备不匹配",
    )
    if "observation" in snapshot:
        bench_feedback.validate_snapshot(snapshot)
        return None
    for origin in (MANUAL_ORIGIN, ORIGIN):
        try:
            choose(snapshot["q_deg"], 1, origin=origin)
            return origin
        except RuntimeError:
            pass
    raise ValueError("快照偏离已校验的复位路径")


def validate(snapshot, kind, inputs, seconds, rounds, interval):
    selection = {}
    if kind == 0:
        selection = dict(xyz=inputs[:3], rpy=inputs[3:], seconds=seconds)
    elif kind == 1:
        selection = dict(angles=inputs, seconds=seconds)
    elif kind != 2:
        raise ValueError("无效模式")
    if snapshot.get("source") == "joint-program":
        selection.update(wrist_first=True, target_hold_ms=5000)
    elif snapshot.get("source") in ("joint-movej", "control-v1") or cable_snapshot(snapshot):
        selection.update(target_hold_ms=5000)
    use_home = snapshot.get("source") == "control-v1" or (kind == 2 and not cable_snapshot(snapshot))
    stage_override = desk_run.load_home() if use_home else None
    model, result, path = check(
        snapshot,
        origin=origin_for(snapshot),
        stage_override=stage_override,
        **selection,
    )
    run = result["with_gravity_model"]
    if not run["completed"]:
        raise ValueError(f"{run['failed_move']} · {run['reason']}")
    if kind != 2:
        result["protocol"] = repeat_virtual(model, run, rounds, interval)
    return result, path


def error_text(exc):
    message = str(exc)
    return {
        "limit": "关节角离模型限位太近，需保留超过 2.65° 的仿真余量。",
        "joint_limit": "目标角度超出模型限位。",
        "duration": "动作时间太短，请增加到点秒数。",
        "collision": "机械臂在路径上进入了限制区域。",
        "unreachable": "当前姿态下无法到达该坐标。",
        "arguments": "坐标或角度格式不正确。",
        "model contact": "模型出现碰撞。",
    }.get(message, message[:68])


class Desk:
    def __init__(self, root, snap):
        self.root = root
        root.title("MicroPivot M6   /   复位与姿态诊断")
        root.configure(bg="#eaf0f4")
        root.resizable(False, False)
        self.model = Check()
        self.cam = mj.MjvCamera()
        self.cam.lookat[:] = [0, -0.035, 0.225]
        self.cam.azimuth, self.cam.elevation, self.cam.distance = 158, -14, 0.74
        self.renderer = mj.Renderer(self.model.model, height=390, width=520)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.busy = False
        self.cancel = Event()
        self.real_moving = False
        self.real_hold = False
        self.live_native = False
        self.snap = None
        self.path = None
        self.started = None
        self.home_idx = 0
        self.inputs = [list(v) for v in DEFAULTS]
        self.mode = 0
        self.result = None
        style = ttk.Style()
        style.theme_use("clam")
        style.configure(
            ".", font=("Noto Sans CJK SC", 10), background="white", foreground="#163348"
        )
        style.configure("TButton", padding=(9, 5), background="#e5edf2", borderwidth=0)
        style.configure(
            "Primary.TButton", background="#086e73", foreground="white", padding=(12, 8)
        )
        style.map(
            "Primary.TButton",
            background=[("active", "#08565a"), ("disabled", "#78989c")],
        )
        style.configure("TEntry", padding=5, fieldbackground="#f6f9fb")
        head = tk.Frame(root, bg="#eaf0f4")
        head.pack(fill="x", padx=16, pady=12)
        tk.Label(
            head,
            text="MicroPivot M6    /    复位与姿态诊断",
            font=("Noto Sans CJK SC", 15, "bold"),
            bg="#eaf0f4",
            fg="#12334c",
        ).pack(side="left")
        tk.Label(
            head,
            text="主控诊断    ·    预览默认仿真，实机需明确执行",
            bg="#ffefd7",
            fg="#834519",
            padx=10,
            pady=4,
            font=("Noto Sans CJK SC", 10),
        ).pack(side="right")
        grid = ttk.Frame(root)
        grid.pack(padx=16, fill="both")
        view = ttk.Frame(grid)
        view.grid(row=0, column=0, sticky="ns")
        self.image = tk.Label(view, width=520, height=390, bg="#192f40", borderwidth=0)
        self.image.pack()
        self.telemetry = ttk.Label(view, anchor="center")
        self.telemetry.pack(fill="x", pady=(8, 0))
        self.clock = tk.IntVar(value=0)
        self.seek = ttk.Scale(
            view, from_=0, to=1, variable=self.clock, command=self.scrub
        )
        self.seek.pack(fill="x", padx=12, pady=8)
        bar = ttk.Frame(view)
        bar.pack(fill="x", padx=12, pady=(0, 10))
        self.play_btn = ttk.Button(bar, text="播放", command=self.play)
        self.play_btn.pack(side="left")
        ttk.Button(bar, text="复位帧", command=lambda: self.jump(self.home_idx)).pack(
            side="left", padx=6
        )
        ttk.Button(bar, text="末帧", command=lambda: self.jump(-1)).pack(side="left")
        self.speed = ttk.Combobox(
            bar, values=["1×", "3×", "5×"], width=5, state="readonly"
        )
        self.speed.current(1)
        self.speed.pack(side="right")
        self.speed.bind("<<ComboboxSelected>>", lambda _: self.pause())
        self.form = ttk.Frame(grid, padding=(18, 12))
        self.form.grid(row=0, column=1, sticky="nsew")
        self.status = ttk.Label(self.form, foreground="#905016", justify="left")
        self.status.pack(fill="x")
        diagnostics = ttk.Frame(self.form)
        diagnostics.pack(fill="x", pady=6)
        self.refresh = ttk.Button(
            diagnostics, text="读取姿态与停稳状态", command=self.capture
        )
        self.refresh.pack(side="left", fill="x", expand=True)
        self.reset_btn = ttk.Button(
            diagnostics, text="清除故障", command=self.reset_fault
        )
        self.reset_btn.pack(side="left", fill="x", expand=True, padx=(6, 0))
        self.pick = ttk.Combobox(self.form, values=KINDS, state="readonly", width=32)
        self.pick.current(0)
        self.pick.pack(fill="x", pady=(5, 2))
        self.pick.bind("<<ComboboxSelected>>", lambda _: self.set_mode())
        self.units = ttk.Label(self.form, foreground="#526979")
        self.units.pack(anchor="w", pady=3)
        self.fields = ttk.Frame(self.form)
        self.fields.pack(fill="x")
        self.names = []
        self.v = [tk.StringVar(value=x) for x in DEFAULTS[0]]
        for i in range(6):
            col = i % 3
            row = i // 3 * 2
            name = ttk.Label(self.fields)
            name.grid(row=row, column=col, sticky="w")
            self.names.append(name)
            ttk.Entry(self.fields, textvariable=self.v[i], width=11).grid(
                row=row + 1, column=col, padx=(0, 5), pady=(0, 3), sticky="ew"
            )
            self.fields.columnconfigure(col, weight=1)
        targets = ttk.Frame(self.form)
        targets.pack(fill="x", pady=5)
        self.random = ttk.Button(targets, text="生成可达点", command=self.sample)
        self.random.pack(side="left", fill="x", expand=True)
        self.nearby = ttk.Button(targets, text="附近可达点", command=self.find_nearby)
        self.nearby.pack(side="left", fill="x", expand=True, padx=(6, 0))
        options = ttk.Frame(self.form)
        options.pack(fill="x", pady=3)
        self.simulation_fields = []
        self.params = [tk.StringVar(value=x) for x in ("10", "1", "30")]
        for i, title in enumerate(("到点秒数", "模拟轮数", "间隔分钟")):
            ttk.Label(options, text=title).grid(row=0, column=i, sticky="w")
            entry = ttk.Entry(options, textvariable=self.params[i], width=10)
            entry.grid(row=1, column=i, padx=(0, 5), sticky="ew")
            if i:
                self.simulation_fields.append(entry)
            options.columnconfigure(i, weight=1)
        self.run_btn = ttk.Button(
            self.form, text="验证并预览", style="Primary.TButton", command=self.run
        )
        self.run_btn.pack(fill="x", pady=(6, 4))
        self.home_btn = ttk.Button(
            self.form, text="重新采样并预览复位", command=self.replan
        )
        self.home_btn.pack(fill="x", pady=(0, 6))
        self.real_btn = ttk.Button(
            self.form,
            text="执行当前轨迹到实机",
            style="Primary.TButton",
            command=self.execute_real,
        )
        self.real_btn.pack(fill="x", pady=(0, 6))
        actions = ttk.Frame(self.form)
        actions.pack(fill="x", pady=(0, 6))
        self.release_btn = ttk.Button(actions, text="释放实机保持", command=self.release_real)
        self.release_btn.pack(side="left", fill="x", expand=True)
        self.cancel_btn = ttk.Button(actions, text="停止当前任务", command=self.stop_real)
        self.cancel_btn.pack(side="left", fill="x", expand=True, padx=(6, 0))
        self.hold_btn = ttk.Button(
            self.form, text="打开按住联调窗口", command=self.open_hold
        )
        self.hold_btn.pack(fill="x", pady=(0, 6))
        self.motor_debug_btn = ttk.Button(
            self.form, text="打开六轴电机调试", command=self.open_motor_debug
        )
        self.motor_debug_btn.pack(fill="x", pady=(0, 6))
        self.note = ttk.Label(
            self.form, wraplength=290, justify="left", foreground="#086e73"
        )
        self.note.pack(fill="x", anchor="w")
        self.angles = tk.Label(
            root,
            text="",
            font=("Noto Sans CJK SC", 10),
            bg="#eaf0f4",
            fg="#26435a",
            pady=8,
        )
        self.angles.pack()
        self.set_mode()
        if snap is not None:
            self.install(snap, live=False)
        else:
            self.status.configure(text="等待主控反馈")
            self.image.configure(
                width=42, height=18, fg="white", text="尚未读取六轴姿态"
            )
            self.controls()
        for var in [*self.params, *self.v]:
            var.trace_add("write", self.edited)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def edited(self, *_):
        if not self.busy and self.snap is not None:
            if self.path is not None:
                self.clear()
                self.draw(0)
            self.note.config(text="参数已修改，等待验证。")

    def clear(self):
        self.pause()
        self.path = self.result = None
        self.home_idx = 0
        self.seek.configure(to=1)
        self.clock.set(0)
        self.controls()

    def install(self, snap, *, live=True):
        self.live_native = live and snap["source"] in ("control-v1", "control-v1-hold")
        if snap.get("source") == "display_only":
            self.clear()
            self.snap = None
            self.controls()
            self.status.config(text=f"失能反馈 · {snap['at'][11:19]} · 仅显示")
            self.note.config(text=snap["reason"] + "。未生成复位轨迹。")
            self.image.configure(width=520, height=390, text="")
            self.draw(0, measured=snap["latest"]["q_deg"])
            return
        origin_for(snap)
        self.clear()
        self.snap = snap
        self.real_hold = snap["source"] == "control-v1-hold"
        self.image.configure(width=520, height=390, text="")
        if self.real_hold:
            self.pick.current(2)
            self.set_mode()
            self.status.config(text=f"六轴保持中 · J3 {snap['q_deg'][2]:.2f}°")
            self.note.config(text="可选择复位或复位后到点。执行时全程保持使能。")
            self.controls()
            self.draw(0)
            return
        phase = {
            "fault": "故障锁定",
            "done": "动作结束",
            "idle": "空闲",
            joint_monitor.PHASE: "监视模式",
            joint_monitor.LEGACY: "旧版快照",
        }.get(snap["phase"], "未知")
        self.status.config(
            text=f"采样于 {snap['at'][:19].replace('T', ' ')}\n当时六轴失能 · {phase} · J3 {snap['q_deg'][2]:.2f}°"
        )
        lo, hi = j6_cable.snapshot_bounds(snap)
        obs = snap.get("observation")
        note = "复位目标来自当前工位配置，实机执行前仍会重新读取停稳姿态。"
        if cable_snapshot(snap):
            note += (
                f"\nJ6 限位 {lo:.3f}° 至 {hi:.3f}°，预览目标 {SYNC_STAGE[5]:g}°。"
                "\n六轴同步复位仅仿真，当前主控仅支持 J6 单轴检查。"
            )
        elif snap["source"] in ("joint-program", "joint-movej", "control-v1"):
            sync = snap["source"] in ("joint-movej", "control-v1")
            route = "六轴同步复位" if sync else "J5 先归位，五轴跟进"
            note = f"{route}，到位后持续保持，直到明确释放。\n" + note
            if sync:
                note += f"\nJ6 限位 {lo:.3f}° 至 {hi:.3f}°，预览目标 {self.stage()[5]:g}°。"
            row = (snap["feedback"] if snap["source"] == "joint-movej" else snap)["samples"][-1]
            self.status.configure(
                text=self.status.cget("text")
                + "\n"
                + joint_monitor.watchdog_text(row)
                + "\n"
                + joint_monitor.stop_text(row)
            )
        if self.mode == 2:
            note += "\n仅复位目标来自 config/home.json，实机沿用仿真计算的复位时长。"
        if obs:
            peak = max(a["span_deg"] for a in obs["axes"])
            note = f"失能观测 {obs['seconds']:.1f} 秒，最大波动 {peak:.3f}°。\n" + note
        if self.mode == 2:
            self.set_mode()
        self.note.config(text=note)
        self.controls()
        self.draw(0)

    def set_mode(self):
        if self.mode < 2:
            self.inputs[self.mode] = [v.get() for v in self.v]
        self.mode = self.pick.current()
        self.units.config(
            text=(
                "基座坐标 mm  ·  RPY 角度 °",
                "J1 到 J6 绝对角度 °",
                "仅复位，以下参数不生效",
            )[self.mode]
        )
        stage = self.stage()
        for i, v in enumerate(self.v):
            self.names[i].config(text=HEADERS[min(1, self.mode)][i])
            v.set(self.inputs[self.mode][i] if self.mode < 2 else round(stage[i], 4))
        self.controls()

    def controls(self):
        self.pick.configure(state="disabled" if self.busy else "readonly")
        self.run_btn.configure(
            state="disabled" if self.busy or self.snap is None else "normal"
        )
        for btn in (
            self.reset_btn,
            self.refresh,
            self.home_btn,
            self.hold_btn,
            self.motor_debug_btn,
        ):
            btn.configure(state="disabled" if self.busy else "normal")
        self.real_btn.configure(
            state="normal" if self.result is not None and not self.busy else "disabled"
        )
        self.cancel_btn.configure(state="normal" if self.real_moving else "disabled")
        self.release_btn.configure(
            state="normal" if self.real_hold and not self.busy else "disabled"
        )
        self.nearby.configure(
            state="normal" if self.live_native and self.mode == 0 and not self.busy else "disabled"
        )
        self.random.configure(
            state="normal" if self.mode == 0 and not self.busy else "disabled"
        )
        for w in self.form.winfo_children():
            if isinstance(w, ttk.Frame):
                for child in w.winfo_children():
                    if isinstance(child, ttk.Entry):
                        child.configure(
                            state="disabled"
                            if self.mode == 2 or self.busy or (self.live_native and child in self.simulation_fields)
                            else "normal"
                        )

    def _live_hold_guard(self, *, execute=False):
        if not self.real_hold:
            return True
        if self.live_native and (not execute or "home_route" in self.result):
            return True
        self.note.config(
            text="六轴保持中，可点击‘重新采样并预览复位’。其他模式需要先释放保持。"
        )
        return False

    def open_hold(self):
        from desk_hold import Panel

        self.pause()
        panel = tk.Toplevel(self.root)
        try:
            Panel(panel)
        except Exception as exc:
            panel.destroy()
            self.note.config(text=error_text(exc))
            return
        self.busy = True
        self.controls()
        panel.transient(self.root)
        panel.grab_set()
        self.root.wait_window(panel)
        if self.root.winfo_exists():
            self.busy = False
            self.controls()

    def open_motor_debug(self):
        """Open the status/jog panel without changing the preview snapshot."""
        from motor_debug import MotorDebugPanel

        self.pause()
        try:
            MotorDebugPanel(self.root)
        except Exception as exc:
            self.note.config(text=f"无法打开六轴调试窗口  {error_text(exc)}")

    def stage(self):
        if self.snap and self.snap["source"] in ("control-v1", "control-v1-hold"):
            return np.asarray(desk_run.load_home())
        if self.snap and (
            self.snap["source"] in ("joint-movej", "control-v1") or cable_snapshot(self.snap)
        ):
            return SYNC_STAGE
        return STAGE

    def sample(self):
        try:
            target = select_target(
                self.model,
                point_seed=random.randrange(2**32),
                stage=self.stage(),
                desk=self.live_native,
            )
            req = target.get("requested", target["request"])
            for v, x in zip(self.v, req["xyz_mm"] + req["rpy_deg"], strict=True):
                v.set(round(x, 6))
        except (ValueError, RuntimeError) as exc:
            self.note.config(text=str(exc)[:72])

    def find_nearby(self):
        if self.busy or self.mode != 0 or not self.live_native:
            return
        try:
            pose = [float(v.get()) for v in self.v]
        except ValueError:
            self.note.config(text="请填入六个有效的坐标和角度")
            return
        win = tk.Toplevel(self.root)
        win.title("附近可达点 · 只读查询")
        win.transient(self.root)
        win.grab_set()
        panel = ttk.Frame(win, padding=14)
        panel.pack(fill="both", expand=True)
        ttk.Label(panel, text="按实时起点查询。复位后到点还需从复位姿态重新验证。").pack(anchor="w")
        choices = {"保持朝向": "KEEP_ORIENTATION", "保持位置": "KEEP_POSITION",
                   "位置或朝向可调": "BEST_EFFORT", "仅查原目标": "STRICT"}
        form = ttk.Frame(panel)
        form.pack(fill="x", pady=8)
        policy = ttk.Combobox(form, values=list(choices), state="readonly", width=14)
        policy.current(0)
        policy.pack(side="left")
        mm, deg = tk.StringVar(win, "10"), tk.StringVar(win, "5")
        for label, var in (("位置 ±mm", mm), ("角度 ±°", deg)):
            ttk.Label(form, text=label).pack(side="left", padx=6)
            ttk.Entry(form, textvariable=var, width=6).pack(side="left")
        result = ttk.Frame(panel)
        result.pack(fill="x")
        def choose(row):
            win.destroy()
            for v, x in zip(self.v, row["xyz_mm"] + row["rpy_deg"], strict=True):
                v.set(x)
            self.note.config(text="已填入候选位姿，请重新验证并预览。尚未下发运动。")
        def show(data):
            if not win.winfo_exists():
                return
            run.configure(state="normal")
            axis = f" · J{data['axis']}" if data["axis"] else ""
            text = "原目标可达" if data["reachable"] else f"原目标未通过 · {data['reason']}{axis}"
            if data["truncated"]:
                text += " · 搜索未完成"
            if not data["candidates"]:
                text += " · 未找到候选"
            ttk.Label(result, text=text).pack(anchor="w")
            for row in data["candidates"]:
                xyz = "  ".join(f"{x:g}" for x in row["xyz_mm"])
                rpy = "  ".join(f"{x:g}" for x in row["rpy_deg"])
                delta = f"调整 {row['position_error_mm']:g} mm / {row['orientation_error_deg']:g}°"
                ttk.Button(result, text=f"填入   {xyz} mm    |    {rpy}°    |    {delta}",
                           command=lambda r=row: choose(r)).pack(fill="x", pady=3)
            self.note.config(text=text + "。未下发运动。")
        def query():
            for child in result.winfo_children():
                child.destroy()
            try:
                args = (pose, choices[policy.get()], float(mm.get()), float(deg.get()))
            except ValueError:
                ttk.Label(result, text="请输入数字容差").pack()
                return
            run.configure(state="disabled")
            def work():
                try:
                    return query_nearby(*args)
                except (OSError, ValueError, RuntimeError, KeyError, TypeError) as exc:
                    return error_text(exc)
            def finish(value):
                if isinstance(value, str):
                    if win.winfo_exists():
                        run.configure(state="normal")
                        ttk.Label(result, text=value).pack(anchor="w")
                    self.note.config(text=value)
                else:
                    show(value)
            self.submit(work, finish)
        run = ttk.Button(form, text="查询", command=query)
        run.pack(side="left", padx=(8, 0))

    def capture(self):
        if self.real_hold and not self.live_native:
            self.note.config(
                text="实机仍在目标姿态保持，请先点击‘释放实机保持’，再读取姿态。"
            )
            return
        self.submit(read_only, self.install)

    def replan(self):
        def fresh(snap):
            self.install(snap)
            if self.snap is None:
                return
            self.pick.current(2)
            self.set_mode()
            self.run()

        self.submit(read_only, fresh)

    def reset_fault(self):
        def done(reply):
            self.real_hold = False
            self.snap = None
            self.controls()
            self.status.config(text="主控无故障 · 六轴失能\n等待重新采样")
            self.telemetry.config(text="请重新读取当前姿态")
            self.image.config(
                image="", width=42, height=18, fg="white", text="等待新快照"
            )
            self.angles.config(text="")
            msg = "已清除主控故障" if reply["cleared"] else "没有待清除的主控故障"
            if reply.get("desk_released"):
                msg += "。已解除软件停止，未恢复预演"
            if reply["watchdog_ok_mask"] != 63:
                msg += "。部分电机看门狗配置不匹配"
            self.note.config(text=msg + "。未使能电机。")

        self.submit(acknowledge_fault, done)

    def run(self):
        if not self._live_hold_guard():
            return
        if self.mode == 2 and self.live_native:
            self.submit(read_home_preview, self.present_home)
            return
        try:
            if self.mode == 2:
                args = (2, [], 10, 1, 0)
            else:
                seconds = float(self.params[0].get())
                rounds = 1 if self.live_native else int(self.params[1].get())
                minutes = 0 if self.live_native else int(self.params[2].get())
                jog.require(
                    1 <= rounds <= 30 and 0 <= minutes <= 1440,
                    "轮数须为 1–30，间隔须为 0–1440 分钟",
                )
                args = (
                    self.mode,
                    [float(v.get()) for v in self.v],
                    seconds,
                    rounds,
                    minutes * 60,
                )
        except (ValueError, RuntimeError) as exc:
            self.note.config(text=f"输入无效  {str(exc)[:55]}")
            return
        if self.live_native:
            self.submit(lambda: preview_native_target(*args[:3]), self.present_native_target)
            return
        self.submit(lambda: validate(self.snap, *args), self.present)

    def submit(self, work, callback):
        if self.busy:
            return
        self.busy = True
        self.controls()
        self.clear()
        self.draw(0)
        self.note.config(
            text="正在等待六轴停稳并重新采样，串口中断会重连一次…"
            if work is read_only
            else "正在检查，期间不会使能电机…"
        )
        job = self.pool.submit(work)

        def check_job():
            if not job.done():
                self.root.after(100, check_job)
                return
            self.busy = False
            self.controls()
            try:
                callback(job.result())
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as exc:
                if work in (acknowledge_fault, read_only):
                    self.snap = None
                    self.controls()
                    self.status.config(text="主控复查未通过 · 旧快照已作废")
                    self.telemetry.config(text="等待重新读取")
                    self.angles.config(text="")
                    self.image.config(
                        image="", width=42, height=18, fg="white", text="等待新快照"
                    )
                self.note.config(text=f"未通过  {error_text(exc)}")

        self.root.after(100, check_job)

    def present_native_target(self, generated):
        route, target, self.home_idx, self.path = generated
        self.real_hold = route.held
        self.result = dict(home_route=route, native_target=target)
        self.seek.configure(to=len(self.path) - 1)
        self.clock.set(0)
        self.status.config(text="实机预览 · " + ("六轴保持" if route.held else "六轴失能"))
        self.note.config(text=f"复位 {len(route.legs)} 段，随后到点 {target.ms / 1000:g} 秒。"
                         f"到点段预计最小余量 {target.clearance:.1f} mm。"
                         "实机执行一次，从实际复位姿态复查，到位保持。")
        self.controls()
        self.draw(0)
        self.play()

    def present_home(self, generated):
        route, self.path = generated
        self.real_hold = route.held
        self.result = {"home_route": route}
        self.home_idx = len(self.path) - 1
        self.seek.configure(to=self.home_idx)
        self.clock.set(0)
        self.status.config(text="复位起点 · " + ("六轴保持" if route.held else "六轴失能"))
        if route.holding_goal:
            note = "当前已在保持复位目标。执行时只复核反馈，不重复下发运动。"
        else:
            duration = sum(leg.ms for leg in route.legs) / 1000
            clearance = min(leg.clearance for leg in route.legs)
            note = (
                f"POS_VEL 复位预览 · {len(route.legs)} 段 · 计划 {duration:g} 秒\n"
                f"预计最小余量 {clearance:.1f} mm。轨迹按驱动速度和加速度估算，"
                "每段下发前复核实机姿态，到位后持续保持。"
            )
        self.note.config(text=note)
        self.controls()
        self.draw(0)
        if not route.holding_goal:
            self.play()

    def present(self, generated):
        self.result, self.path = generated
        r = self.result["with_gravity_model"]
        self.home_idx = (
            sum(m["cycles"] for m in r["moves"][:2]) * r["period_ms"]
            - r["target_hold_ms"]
        )
        self.seek.configure(to=len(self.path) - 1)
        self.clock.set(0)
        count = len(self.result.get("protocol", {}).get("rounds", []))
        label = f"协议模拟 {count} 轮" if count else "复位仿真通过"
        home = r["moves"][1]
        self.note.config(
            text=f"{label}  ·  最小余量 {r['clearance_mm']:.1f} mm\n"
            f"计划 {home['duration_ms'] / 1000:g} 秒  ·  超时 {home['motion_timeout_ms'] / 1000:g} 秒\n"
            "带模型重力前馈，未验证实机跟随。"
        )
        if self.mode == 2:
            home_target = desk_run.load_home()
            self.note.config(
                text=self.note.cget("text")
                + "\n仅复位仿真与实机都使用 config/home.json 复位角度。\n"
                + "目标 "
                + " ".join(f"J{i + 1}={v:.3f}°" for i, v in enumerate(home_target))
            )
        self.real_btn.configure(state="normal")
        self.draw(0)
        self.play()

    def _real_target(self):
        return real_target(self.mode, self.result)

    def stop_real(self):
        if self.real_moving:
            self.cancel.set()
            self.note.config(text="已请求取消，等待主控确认…")

    def execute_real(self):
        """Run the already validated target through the USB desk controller."""
        if self.busy or self.result is None or not self._live_hold_guard(execute=True):
            return
        route = self.result.get("home_route")
        target = self.result.get("native_target")
        try:
            if route is None:
                seconds = float(self.params[0].get())
                requested_ms = round(seconds * 1000)
                jog.require(
                    1000 <= requested_ms <= 120000,
                    "实机时长须在 1–120 秒内",
                )
                self._real_target()
                duration_ms = real_duration_ms(self.mode, self.result, requested_ms)
                jog.require(
                    1000 <= duration_ms <= 120000,
                    "复位规划时长超出实机范围",
                )
            self.pause()
        except (ValueError, RuntimeError) as exc:
            self.note.config(text=f"实机任务未提交  {error_text(exc)}")
            return

        def move():
            usb = desk_run.connect(self.cancel)
            try:
                if target is not None:
                    return execute_native_target(usb, route, target)
                if route is not None:
                    return desk_home.home(usb, route=route)
                current = desk_run.monitor_state(usb)["q_deg"]
                legs = real_waypoints(
                    self.mode, self.result, current, duration_ms
                )
                report = None
                flattened = []
                cursor = np.asarray(current, dtype=float)
                for planned_target, leg_duration_ms in legs:
                    live_legs = split_real_path(
                        cursor, planned_target, REAL_SEGMENT_MAX_DELTA
                    )
                    durations = _split_duration_ms(leg_duration_ms, len(live_legs))
                    flattened.extend(zip(
                        live_legs, durations, strict=True
                    ))
                    cursor = np.asarray(planned_target, dtype=float)
                for index, (live_target, live_duration_ms) in enumerate(flattened):
                    if index and getattr(usb, "native", False) is True:
                        current = usb.state()["q_deg"]
                        live_target = validate_real_path(current, live_target)
                        report = desk_run.next_target(usb, live_target, live_duration_ms)
                        continue
                    if index:
                        current = desk_run.monitor_state(usb)["q_deg"]
                    live_target = validate_real_path(current, live_target)
                    report = desk_run.execute(
                        usb,
                        live_target,
                        live_duration_ms,
                        release_after=(getattr(usb, "native", False) is not True
                                       and index + 1 < len(flattened)),
                    )
                desk_run.check_cancel(usb)
                return report
            finally:
                usb.port.close()

        def done(report):
            self.busy = False
            self.real_hold = bool(report.get("hold"))
            self.controls()
            # Keep the validated preview visible after the physical task. The
            # old callback replaced the canvas with a text-only status, which
            # made a completed reset look as if its preview had disappeared.
            if self.path is not None:
                self.pause()
                self.clock.set(len(self.path) - 1)
                self.draw(len(self.path) - 1)
            if self.real_hold:
                self.note.config(
                    text=(
                        "复位目标已在保持，已复核六轴反馈，无需重复运动。"
                        if report.get("legs") == 0 else
                        "实机任务完成，六轴持续保持。可重新采样并预览复位。"
                        if self.live_native else
                        "实机任务完成，六轴持续保持。需要结束时点击‘释放实机保持’。"
                    )
                )
                self.status.config(text="实机任务完成 · 六轴持续保持")
                self.telemetry.config(text=self.telemetry.cget("text") + "   ·   实机目标姿态保持中")
            else:
                self.note.config(text="实机任务完成，主控已回到监视态并确认六轴失能。")
                self.status.config(text="实机任务完成 · 六轴失能")
                self.telemetry.config(text=self.telemetry.cget("text") + "   ·   实机任务完成")
            if route and report.get("telemetry"):
                measured = report["telemetry"]["q_deg"]
                self.angles.config(text="实测    " + "    ".join(
                    f"J{i}  {q:.2f}°" for i, q in enumerate(measured, 1)
                ))
            else:
                self.angles.config(text="")

        self.cancel.clear()
        self.real_moving = True
        self.busy = True
        self.controls()
        self.note.config(
            text="正在复核复位目标和保持状态…" if route and route.holding_goal and target is None
            else "正在复核起点并下发实机任务，到达目标后持续保持。"
        )
        job = self.pool.submit(move)

        def check_job():
            if not job.done():
                self.root.after(100, check_job)
                return
            self.real_moving = False
            try:
                done(job.result())
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as exc:
                self.busy = False
                self.clear()
                self.status.config(text="实机状态待重新采样")
                self.note.config(text=f"实机任务未完成  {error_text(exc)}")

        self.root.after(100, check_job)

    def release_real(self):
        if self.busy or not self.real_hold:
            return

        def move():
            usb = desk_run.connect()
            try:
                return desk_run.release(usb)
            finally:
                usb.port.close()

        def done(_):
            self.busy = False
            self.real_hold = False
            self.snap = None
            self.clear()
            self.status.config(text="实机已释放 · 六轴失能")
            self.note.config(text="目标姿态已释放，六轴确认失能。")
            self.telemetry.config(text="等待新的实机快照")

        self.busy = True
        self.controls()
        self.note.config(text="正在释放目标姿态保持，并确认六轴失能。")
        job = self.pool.submit(move)

        def check_job():
            if not job.done():
                self.root.after(100, check_job)
                return
            self.real_moving = False
            try:
                done(job.result())
            except (OSError, ValueError, RuntimeError, TypeError, KeyError) as exc:
                self.busy = False
                self.controls()
                self.note.config(text=f"释放保持失败  {error_text(exc)}")

        self.root.after(100, check_job)

    def draw(self, n, measured=None):
        if self.snap is None and measured is None:
            return
        t = self.model.data
        if measured is not None:
            t.qpos[:] = np.radians(measured)
        else:
            t.qpos[:] = (
                self.path[n]
                if self.path is not None
                else np.radians(self.snap["q_deg"])
            )
        mj.mj_forward(self.model.model, t)
        self.renderer.update_scene(t, camera=self.cam)
        self.frame = ImageTk.PhotoImage(Image.fromarray(self.renderer.render()))
        self.image.config(image=self.frame)
        xyz = "   ".join(f"{x:.2f}" for x in t.site("tcp").xpos * 1000)
        stamp = (
            f"仿真   {n / 1000:.2f} / {(len(self.path) - 1) / 1000:.2f} s"
            if self.path is not None
            else "快照"
        )
        self.telemetry.config(text=f"{stamp}     ·     XYZ   {xyz} mm")
        if (
            self.path is not None
            and self.result.get("with_gravity_model", {}).get("target_hold_ms")
        ):
            run = self.result["with_gravity_model"]
            phase = (
                "J5 归位"
                if run["wrist_first"] and n <= run["wrist_ready_ms"]
                else ("五轴联动" if run["wrist_first"] else "六轴同步")
                if n < self.home_idx
                else "到位保持"
                if n <= self.home_idx + run["target_hold_ms"]
                else "前往目标"
            )
            self.telemetry.config(text=f"{phase}   {stamp}   ·   XYZ   {xyz} mm")
        self.angles.configure(
            text="      ".join(
                f"J{i + 1}  {v:.2f}°" for i, v in enumerate(np.degrees(t.qpos))
            )
        )

    def jump(self, n):
        if self.path is None:
            self.clock.set(0)
            return
        self.pause()
        n = n if n >= 0 else len(self.path) - 1
        self.clock.set(n)
        self.draw(n)

    def scrub(self, value):
        self.jump(round(float(value)))

    def pause(self):
        if self.started is not None:
            self.root.after_cancel(self.timer)
        self.started = None
        self.play_btn.config(text="播放")

    def play(self):
        if self.started is not None:
            self.pause()
            return
        if self.path is None:
            return
        if self.clock.get() >= len(self.path) - 1:
            self.clock.set(0)
        self.started = time.monotonic()
        self.offset = self.clock.get()
        self.play_btn.config(text="暂停")
        self.animate()

    def animate(self):
        n = min(
            len(self.path) - 1,
            self.offset
            + int((time.monotonic() - self.started) * 1000 * int(self.speed.get()[0])),
        )
        self.clock.set(n)
        self.draw(n)
        if n >= len(self.path) - 1:
            self.started = None
            self.play_btn.config(text="播放")
        else:
            self.timer = self.root.after(25, self.animate)

    def close(self):
        if self.real_moving:
            self.stop_real()
            return
        self.pause()
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.renderer.close()
        self.root.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "snapshot", type=Path, nargs="?", help="省略时只读采集当前失能姿态"
    )
    parser.add_argument(
        "--preview", action="store_true", help="启动后自动运行默认离线预览"
    )
    args = parser.parse_args()
    try:
        data = strict_loads(args.snapshot.read_text()) if args.snapshot else None
        if data is not None:
            origin_for(data)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        parser.error(error_text(exc))
    window = tk.Tk()
    app = Desk(window, data)
    if data is None:

        def initialize():
            def show(s):
                app.install(s)
                if args.preview and app.snap is not None:
                    app.run()

            app.submit(read_only, show)

        window.after(250, initialize)
    elif args.preview:
        window.after(250, app.run)
    window.mainloop()
