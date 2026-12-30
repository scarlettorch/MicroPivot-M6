"""本机 J6 卸载试验面板。只接受已登记的 v13 主控，每次串口会话最多一轮。"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import termios
import time

import mujoco as mj

from commission import WRIST_DEVICE as DEVICE
from j2_panel import USB
from m6 import ROOT
from planning import vector
from twin_workspace import FILE, load_zones, wrist_geometry
from zones import ZoneChecker
from wrist_feed import Feed, decode, full_trace
from wrist_trace import RESPONSE_ENCODING

CHECKS = (
    "J1 至 J5 已机械固定并独立承重，所有关节断电也不会下坠。",
    "J6 已卸载，只装裸快换座。快换座、锁扣和线缆全程悬空，转动无阻。",
    "已核对本工位保存的工作区、桌面和障碍物，确认实际净空及限位。",
    "独立断电和防坠均已实测，人员在工作范围外，监护人可立即断电。",
    "已断开其他控制源，确认无残留目标，现场将持续按住试验键。",
)
STAGE_CHECK = {
    "hold": "首次上力前已重新上电驱动，核实六轴失能和 100 ms 超时设置。",
    "jog": "已现场确认上一轮原位保持稳定、失能后无下坠。此后未断电或改动工位。",
}
LABEL = {
    "hold": "第 1 轮　J6 原位保持 300 ms",
    "jog": "第 2 轮　J6 正向 0.15° 后返回，共 800 ms",
}
DURATION = {"hold": 0.30, "jog": 0.80}
TERMINAL = {"hold": "held", "jog": "done"}
READY_TIME = 8.0
PERIOD = 0.020
MAX_GAP = 0.035  # Shorter than the independent 60 ms MCU lease.
PRESS_DELAY = 0.25  # Local station only. Do not start a lease for a short click.
UNCONFIRMED = "未确认失能。请立即用独立断电装置停机并在现场核实。"


def boottime():
    # Count time spent suspended, including while the operator is holding.
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def require(condition, message):
    if not condition:
        raise ValueError(message)


class Workcell:
    """One immutable local workcell for both the displayed pose and the hold."""

    def __init__(self, path=FILE, model=None):
        self.path = Path(path)
        self.stamp = self._stamp()
        self.config = load_zones(self.path)
        if model is None:
            model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.checker = ZoneChecker(model)
        self.check()

    def _stamp(self):
        s = self.path.stat()
        return s.st_dev, s.st_ino, s.st_size, s.st_mtime_ns, s.st_ctime_ns

    def check(self):
        require(self.stamp == self._stamp(), "工作区已变更，请重新核对")

    def verify(self, q, tcp):
        self.check()
        result = wrist_geometry(self.checker, q, tcp, self.config["spec"])
        clearance = result["clearance_mm"]
        require(
            result["ok"] is True and clearance > 0,
            f"工作区受限，{result['link']} 与 {result['zone']} 余量 {clearance:.2f} mm",
        )
        self.check()
        return f"区域 {self.config['revision'][:8]}，计入双向偏差后模型余量 {clearance:.2f} mm"


class Session:
    """One serial owner, no background renewal, catch-up, replay or reconnect."""

    def __init__(self, port, cell, clock=boottime, *, feed=None):
        self.port, self.cell, self.clock = port, cell, clock
        self.feed, self.live_available, self.measured = feed, False, []
        self.encoding = None
        self.state = "checking"
        self.message = "正在核对 v13 主控…"
        self.pose = ""
        self.trial = self.token = None
        self.seq = 0
        self.active = self.success = False
        self.unused_expiry = False
        self.expiries = 0
        self.window_event = None
        self.report_path = None
        self.review_available = self.review_started = False
        self.review_passed = False
        self.abort_reason = ""
        self.summary = {}
        self.send("info", 1.0)

    def send(self, cmd, budget):
        self.pending = True
        self.deadline = self.clock() + budget
        try:
            self.port.send(cmd)
        except OSError as exc:
            self.fault(f"串口写入失败，{exc}")

    def finish(self, message):
        if self.state != "closed":
            self.token = None
            self.state = "closed"
            self.message = message
            self.port.close()
            if self.feed and self.live_available and self.trial:
                self.feed.update(self.trial, self.summary.get("phase", "closed"),
                                 self.measured, self.summary or None)

    def archive(self):
        # Only after closing the serial port. Keep the result visible on the
        # desktop while the operator and diagnostic client review the file.
        if self.state == "closed" and self.report_path is None:
            self.report_path = save_report(self, ROOT / "build/readings")
            print(self.message, flush=True)
            print(self.report_path, flush=True)

    def review_after_stop(self):
        """After terminal display only. Never run in the hold/stop loop."""
        result = self.summary
        if (
            self.state != "closed"
            or self.report_path is None
            or not self.review_available
            or self.review_started
            or not self.active
            or self.abort_reason
            or result.get("disabled") is not True
            or not (
                self.success
                or (
                    self.trial == "jog"
                    and result.get("phase") == "fault"
                    and result.get("reason") == "response_unresolved"
                )
            )
        ):
            return ""
        self.review_started = True
        try:
            from arm_review import collect

            path, report = collect(
                self.cell, expected=dict(result, trial=self.trial), panel_report=self.report_path
            )
            print(path, flush=True)
            if not report["review_complete"]:
                return "整机复核中止，" + report["error"]
            if self.feed and self.live_available and self.measured:
                rows = full_trace(report, self.trial, self.summary, self.measured)
                self.feed.update(self.trial, self.summary["phase"], rows,
                                 self.summary, complete_trace=True)
            plans = report["plans"]
            passed = sum(
                1 for p in plans if p["line_ok"] and (p["zone_check"] or {}).get("ok")
            )
            self.review_passed = True
            return (
                f"两次复读六轴均失能，超时均为 100 ms。预演及区域通过 {passed}/{len(plans)}。"
                f"\n记录见 build/readings/{path.name}"
            )
        except (ImportError, OSError, ValueError, KeyError, TypeError, OverflowError) as exc:
            return f"整机复核中止，{exc}"

    def cancel(self, why="已请求取消"):
        if self.state in ("preparing", "ready", "running"):
            # Invalidate before writing. A failed stop or a late hold reply
            # cannot renew the lease or initiate a second stop attempt.
            self.state = "cancelling"
            self.token = None
            self.abort_reason = why
            self.message = f"{why}，正在请求停止。{UNCONFIRMED}"
            self.send("estop", 0.45)
            if self.feed and self.live_available:
                self.feed.update(self.trial, "cancelling", self.measured)
        elif self.state == "collecting":
            self.abort_reason = self.abort_reason or why
            self.message = f"{self.abort_reason}，正在核对失能。"
            self.unused_expiry = False
        elif self.state == "cancelling":
            self.unused_expiry = False
        elif self.state in ("checking", "rechecking", "locked"):
            self.finish(f"{why}。未启动试验。")

    def fault(self, why):
        if self.state in ("cancelling", "collecting"):
            self.finish(f"{why}。{UNCONFIRMED}")
        else:
            self.cancel(why)

    def close(self):
        self.cancel("窗口关闭")
        if self.state != "closed":
            self.finish(f"窗口关闭。{UNCONFIRMED}")

    def prepare(self, checks, confirmation):
        if self.state != "locked":
            return
        if (
            len(checks) != len(CHECKS) + 1
            or not all(v is True for v in checks)
            or confirmation != "J6"
        ):
            self.message = "请逐项核实现场条件，再输入 J6。"
            return
        self._preflight()

    def _preflight(self):
        if self.state != "locked":
            return
        try:
            self.cell.check()
        except (ValueError, OSError) as exc:
            self.fault(str(exc))
            return
        self.state = "preparing"
        self.message = "正在核对实机与工作区。请勿提前按住。"
        self.ready_until = self.clock() + READY_TIME
        self.send(f"wrist-prepare {self.trial}", 1.0)

    def press(self):
        # Only called from a new, local Tk button-down event after ready.
        if self.state == "ready":
            if self.clock() >= self.ready_until:
                self.expire_ready()
                return
            self.state = "running"
            self.last_hold = self.pressed = self.clock()
            self.run_until = self.pressed + DURATION[self.trial] + 0.24
            self.message = "持续按住，松开或移出即请求停止。"
            self.renew()

    def expire_ready(self):
        self.unused_expiry = self.state == "ready" and not self.seq and not self.active
        self.cancel("预检过期")

    def renew(self):
        if self.state != "running" or self.pending:
            return
        try:
            self.cell.check()
        except (ValueError, OSError) as exc:
            self.fault(str(exc))
            return
        now = self.clock()
        if (
            (not self.seq and now >= self.ready_until)
            or now >= self.last_hold + MAX_GAP
            or now >= self.run_until
        ):
            self.cancel("按住超时或预检已过期")
            return
        self.seq += 1
        self.last_hold = now
        self.send(f"wrist-hold {self.token} {self.seq}", MAX_GAP)

    def identify(self, data):
        require(
            data.get("source") == "can_readonly"
            and data.get("firmware") == "wrist-v13"
            and data.get("actuation") is True
            and data.get("estop") is True
            and type(data.get("api")) is int
            and data["api"] == 9
            and type(data.get("wrist_axis")) is int
            and data["wrist_axis"] == 6
            and "bus_error" in data
            and data.get("wrist_phase") in ("locked", "held"),
            "固件或主控阶段不符",
        )
        self.trial = "hold" if data["wrist_phase"] == "locked" else "jog"
        encoding = data.get("wrist_encoding")
        if self.state == "rechecking":
            require(encoding == self.encoding, "预检期间 J6 控制参数已变化")
        self.encoding = encoding
        self.live_available = data.get("wrist_live") is True
        if encoding == RESPONSE_ENCODING:
            require(self.live_available and data.get("wrist_trace") is True
                    and data.get("lift_audit") is True, "J6 诊断能力不完整")
        if self.live_available:
            require(encoding in ("nearest-p-v1", RESPONSE_ENCODING), "J6 实测版本不符")
            if self.feed:
                self.feed.update(self.trial, "locked", [])
        self.review_available = (
            data.get("wrist_trace") is True and data.get("lift_audit") is True
        )
        self.state = "locked"
        self.message = "主控已锁定。请核对本轮试验和现场条件。"

    def permit(self, data):
        token = data.get("token")
        require(
            data.get("phase") == "ready" and type(token) is int and 0 < token < 2**32,
            "预检许可无效",
        )
        q = vector(data.get("q_deg"), 6, 180)
        tcp = vector(data.get("tcp"), 6, 2000)
        vector(tcp[3:], 3, 180)
        require(tcp[2] > 20, "模型 TCP 高度须大于 20 mm，请现场确认悬空")
        report = self.cell.verify(q, tcp)
        require(isinstance(report, str) and report.strip(), "缺少工作区检查结果")
        require(self.clock() < self.ready_until, "预检已过期")
        angles = "  ".join(f"{v:.2f}" for v in q)
        xyz = "  ".join(f"{v:.2f}" for v in tcp[:3])
        rpy = "  ".join(f"{v:.2f}" for v in tcp[3:])
        self.pose = f"J1–J6 (°)   {angles}\nXYZ (mm)   {xyz}\nRPY (°)   {rpy}\n{report}"
        self.token = token
        self.state = "ready"
        self.message = "请核对位姿，预检有效期 8 秒。模型无法确认实际净空。"
        if self.feed and self.live_available:
            self.feed.update(self.trial, "ready", [])

    def collect(self):
        self.state = "collecting"
        self.token = None
        self.until = self.clock() + 0.55
        self.message = "已停止续期，正在核实失能和停机观测结果。"
        self.send("wrist-result", 0.20)
        if self.feed and self.live_available:
            self.feed.update(self.trial, "stopping", self.measured)

    def terminal(self, data):
        if self.unused_expiry and not self.seq and not self.active:
            # A READY timeout can only return to the same unpowered trial.
            # Consume the cancel and result replies before checking identity.
            expected = "locked" if self.trial == "hold" else "held"
            require(data["phase"] == expected and data["reason"] == "none",
                    "主控未返回原试验阶段")
            self.cell.check()
            self.state = "rechecking"
            self.send("info", 1.0)
            return
        phase = data["phase"]
        self.summary = {
            k: data[k]
            for k in ("phase", "disabled", "reason", "peak_deg", "last_deg", "peak_nm")
        }
        if not self.seq and self.abort_reason:
            self.finish(f"{self.abort_reason}。未发送上力请求，未核实驱动状态。")
            return
        if not self.abort_reason:
            self.cell.check()
        self.success = (
            not self.abort_reason
            and self.active
            and phase == TERMINAL[self.trial]
            and data["disabled"]
            and data["reason"] == "complete"
            and 0 <= data["peak_nm"] <= 0.12
            and abs(data["last_deg"]) <= 0.10
            and (
                0.06 <= data["peak_deg"] <= 0.30
                if self.trial == "jog"
                else 0 <= data["peak_deg"] <= 0.10
            )
            and self.clock() >= self.pressed + DURATION[self.trial] + 0.08 + 0.15
        )
        if self.success:
            result = "完成。"
            if self.trial == "hold":
                result += "请核实保持与停机情况，第二轮须另行预检。"
        elif (not self.abort_reason and self.trial == "jog" and phase == "fault"
              and data["reason"] == "response_unresolved" and data["disabled"]):
            result = ("未通过，J6 正向位移未达 0.06°。" if data["peak_deg"] < 0.06 else
                      "未通过，PM 与 XOUT 未同时确认 0.06° 的去程和回程。")
        else:
            result = (
                self.abort_reason
                or f"试验未通过，主控报告 {phase} / {data['reason']}。"
            )
        stop = "J6 已回读失能，其他轴请现场核实。" if data["disabled"] else UNCONFIRMED
        self.finish(
            f"{result} {stop}\n正向峰值 {data['peak_deg']}°，末次偏移 {data['last_deg']}°，"
            f"峰值转矩 {data['peak_nm']} N·m"
        )

    def reply(self, data):
        require(self.pending and isinstance(data, dict), "非预期回包")
        if (
            self.state == "preparing"
            and data.get("source") == "wrist"
            and data.get("ok") is False
            and data.get("phase") is None
            and isinstance(data.get("error"), str)
        ):
            why = {
                "low_tcp": "模型 TCP 高度须大于 20 mm，请现场确认悬空",
                "preflight": "驱动预检未通过，请复核失能、温度和 TIMEOUT",
                "bare_required": "仅支持裸快换座",
                "unstable": "静止检查未通过",
                "changed": "复读检测到姿态或驱动状态变化",
            }.get(data["error"], data["error"])
            axis = f" J{data['id']}" if data.get("id") else ""
            self.finish(f"主控拒绝预检{axis}，{why}。未发送上力请求。")
            return
        if (
            self.state == "cancelling"
            and data.get("source") == "wrist"
            and (data.get("phase") == "ready" or data.get("seq"))
        ):
            # A release can precede a prepare or hold acknowledgement.
            return
        code = data.get("bus_error", 0)
        require(
            data.get("ok") is True
            and not data.get("fault")
            and not data.get("error")
            and type(code) is int
            and code == 0,
            f"主控拒绝或总线异常，{data.get('error', code)}",
        )
        self.pending = False
        if self.state == "checking":
            self.identify(data)
            return
        if self.state == "rechecking":
            before = self.trial
            self.cell.check()
            self.identify(data)
            require(self.trial == before, "试验轮次已变化")
            self.unused_expiry = False
            self.expiries += 1
            self.abort_reason = ""
            self.pose = ""
            self.message = "上次预检过期，未发送上力请求。请核实条件未变，再点「重新预检」。"
            return
        if (
            self.state == "cancelling"
            and self.unused_expiry
            and data == {"ok": True, "source": "can_readonly", "estop": True}
            and data["estop"] is True
        ):
            # If the board expired first, estop went to the idle shell.
            self.collect()
            return
        require(
            data.get("source") == "wrist" and data.get("trial") == self.trial,
            "回包来源或试验轮次不符",
        )
        if self.state == "preparing":
            self.permit(data)
            return
        phase = data.get("phase")
        seq = self.seq if self.state == "running" else 0
        require(
            type(data.get("seq")) is int and data["seq"] == seq,
            "回包序号错误",
        )
        require(
            type(data.get("disabled")) is bool
            and isinstance(data.get("reason"), str)
            and all(
                type(data.get(k)) in (float, int) and math.isfinite(data[k])
                for k in ("peak_deg", "peak_nm", "last_deg")
            ),
            "试验结果格式错误",
        )
        if self.state == "running" and phase in ("starting", "active"):
            require(not self.active or phase == "active", "主控状态回退")
            require(
                phase != "active"
                or (self.seq > 3 and self.clock() >= self.pressed + 0.08),
                "上力过早",
            )
            require(not data["disabled"] and data["reason"] == "none", "试验反馈异常")
            if "live" in data:
                require(self.live_available and phase == "active", "实测样本阶段不符")
                self.measured.append(decode(data["live"], self.trial,
                                     self.measured[-1]["ms"] if self.measured else 0))
                if self.feed:
                    self.feed.update(self.trial, phase, self.measured)
            elif self.live_available and self.measured:
                raise ValueError("实测样本中断")
            self.active = phase == "active"
            return
        require(
            phase in ("stopping", "held", "done", "fault", "locked"), "主控阶段异常"
        )
        if phase == "stopping" and (data["reason"] != "none" or data["disabled"]):
            self.abort_reason = self.abort_reason or "主控停机阶段反馈异常"
        if self.unused_expiry:
            expected = "locked" if self.trial == "hold" else "held"
            require(phase == expected and data["reason"] == "none", "过期回包异常")
        if self.state != "collecting":
            if phase != "stopping":
                self.abort_reason = (
                    self.abort_reason or f"试验中止，{phase} / {data['reason']}"
                )
            self.collect()
        elif phase == "stopping":
            self.next_result = self.clock() + PERIOD
        else:
            self.terminal(data)

    def expired(self):
        now = self.clock()
        if self.pending and now >= self.deadline:
            self.fault("通信超时")
        elif self.state == "ready" and now >= self.ready_until:
            self.expire_ready()
        elif self.state == "running" and (
            now >= self.last_hold + MAX_GAP or now >= self.run_until
        ):
            self.cancel("按住超时")
        elif self.state == "collecting" and now >= self.until:
            self.fault("停机核实超时")
        else:
            return False
        return True

    def tick(self):
        if self.state == "closed" or self.expired():
            return
        try:
            data = self.port.receive()
            if self.expired():
                return
            if data is not None:
                self.reply(data)
            if self.state == "ready":
                self.cell.check()
        except (
            ValueError,
            TypeError,
            OSError,
            KeyError,
            OverflowError,
            RecursionError,
        ) as exc:
            self.fault(str(exc))
            return
        if self.pending:
            return
        now = self.clock()
        if self.state == "running" and now >= self.last_hold + PERIOD:
            self.renew()
        elif self.state == "collecting" and now >= self.next_result:
            self.send("wrist-result", 0.20)


class LocalPress:
    """Ignore taps before starting. Never delay a release during a trial."""

    def __init__(self, session):
        self.session = session
        self.start = None

    def down(self):
        if self.session.state == "ready" and self.start is None:
            self.start = self.last = self.session.clock()

    def clear(self):
        self.start = None

    def poll(self, available):
        if self.start is None:
            return
        now = self.session.clock()
        if self.session.state != "ready":
            self.clear()
        elif not available or not self.last <= now < self.last + MAX_GAP:
            self.clear()
            self.session.cancel("操作中断或按住超时")
        elif now - self.start >= PRESS_DELAY:
            self.clear()
            self.session.press()
        else:
            self.last = now


def panel(root, session, *, station=False):
    import tkinter as tk
    from tkinter import ttk

    root.title("MicroPivot-M6　J6 现场操作台" if station else "MicroPivot-M6　J6 卸载试验")
    frame = ttk.Frame(root, padding=16)
    frame.pack(fill="both", expand=True)
    title = ttk.Label(frame, text="正在连接…", font=("TkDefaultFont", 14, "bold"))
    title.pack(anchor="w")
    tk.Label(
        frame,
        text="本面板会使 J6 上力。实际位移可能超过目标。不可用于抬升或承重。\n"
        "主控无法感知独立断电和支撑，软件停止无法替代硬件急停。",
        fg="#a21e22",
        justify="left",
    ).pack(anchor="w", pady=6)
    controls = []
    row = ttk.Frame(frame)
    conditions = (*CHECKS, "等待主控确认试验轮次…")
    if station:
        for text in conditions:
            condition = ttk.Label(frame, text=text)
            condition.pack(anchor="w", pady=1)

        def request_preflight():
            # One deliberate local preflight action with all conditions visible.
            # This has no button-down authority and never starts the hold stream.
            if available() and session.encoding == RESPONSE_ENCODING:
                session._preflight()

        prepare = ttk.Button(row, text="以上条件全部满足时，读取 J6 并预检", command=request_preflight)
    else:
        flags = [tk.BooleanVar(value=False) for _ in conditions]
        for var, text in zip(flags, conditions):
            check = ttk.Checkbutton(frame, text=text, variable=var)
            check.pack(anchor="w", pady=2)
            controls.append(check)
        condition = controls[-1]
        ttk.Label(row, text="核实后输入 J6　").pack(side="left")
        entry = ttk.Entry(row, width=6)
        entry.pack(side="left")
        controls.append(entry)
        prepare = ttk.Button(
            row, text="读取实机并预检",
            command=lambda: session.prepare([v.get() for v in flags], entry.get()),
        )
    row.pack(fill="x", pady=6)
    prepare.pack(side="left", padx=10)
    pose = tk.Label(frame, width=1, height=4, justify="left", anchor="w")
    pose.pack(fill="x")
    status = tk.Label(
        frame, width=1, height=3, wraplength=740, justify="left", anchor="w"
    )
    status.pack(fill="x")
    hold = tk.Label(frame, height=3, width=1)
    hold.pack(fill="x", pady=5)
    tk.Button(
        frame,
        text="停止并取消 (Esc)",
        command=session.cancel,
        bg="#ab1e27",
        fg="white",
        height=2,
    ).pack(fill="x")

    armed = early_down = False
    delayed = LocalPress(session) if station else None
    next_trial = False
    covered = set()

    def available(pointer=False):
        return (
            not covered
            and root.focus_displayof() is not None
            and hold.winfo_viewable()
            and (not pointer or root.winfo_containing(*root.winfo_pointerxy()) == hold)
        )

    def after_pose():
        # Drain queued events, especially a press made during the CAD check.
        nonlocal armed
        if session.state != "ready":
            return
        if not available() or session.clock() >= session.ready_until:
            session.cancel("窗口不可用或预检已过期")
        elif early_down:
            hold.configure(text="提前按下无效，请先松开左键")
        else:
            armed = True
            hold.configure(
                text="持续按住左键约 1.5 秒，等到停机提示再松开　松手请求停止" if station
                else "按住鼠标左键执行本轮试验　松开即请求停止",
                bg="#175e48",
                fg="white",
            )

    def press(event):
        nonlocal armed, early_down
        if event.send_event or event.state & 0x100:
            return "break"
        if not armed:
            early_down = True
        elif session.state == "ready":
            armed = False
            if available(True):
                if delayed is None:
                    session.press()
                else:
                    delayed.down()
                    hold.configure(text="保持按住，短点不会启动")
            else:
                session.cancel("窗口不可用或鼠标已移出")
        return "break"

    def release(event):
        nonlocal early_down
        if delayed and delayed.start is not None:
            delayed.clear()
            root.after_idle(after_pose)
        if session.state == "running":
            session.cancel("已松开按键")
        elif early_down and not event.send_event:
            early_down = False
            if session.state == "ready":
                root.after_idle(after_pose)

    def leave(event):
        if delayed and delayed.start is not None:
            delayed.clear()
            root.after_idle(after_pose)
        if session.state == "running":
            session.cancel("鼠标已移出")

    def lost(event):
        if event.widget not in (root, hold):
            return
        if event.type == tk.EventType.Visibility:
            if event.state in ("VisibilityUnobscured", 0):
                covered.discard(event.widget)
                return
            covered.add(event.widget)
        if session.state in ("preparing", "ready", "running"):
            kind = getattr(event.type, "name", str(event.type))
            why = {
                "FocusOut": "窗口失焦",
                "Unmap": "窗口被隐藏",
                "Visibility": "窗口被遮挡",
                "15": "窗口被遮挡",
            }.get(kind, "窗口状态变化")
            session.window_event = dict(
                kind=kind,
                widget="window" if event.widget == root else "hold",
                visibility=str(event.state) if event.type == tk.EventType.Visibility else None,
                phase=session.state,
                seq=session.seq,
                elapsed_ms=(
                    round((session.clock() - session.pressed) * 1000, 1)
                    if session.state == "running"
                    else None
                ),
            )
            session.cancel(why)

    def close():
        session.close()
        root.destroy()

    def review_closed():
        message = session.review_after_stop()
        if message:
            tk.Label(frame, text=message, justify="left", wraplength=740).pack(
                anchor="w", pady=5
            )
        if station and session.trial == "hold" and session.success and session.review_passed:
            def advance():
                nonlocal next_trial
                if available():
                    next_trial = True
                    root.quit()
            status.configure(text="J6 原位保持完成，已失能。现场稳定后再进入下一轮。")
            ttk.Button(frame, text="保持及失能稳定，进入第 2 轮", command=advance).pack(pady=5)

    last = last_second = None

    def tick():
        nonlocal last, last_second, armed
        if session.state in ("preparing", "ready", "running") and not available(
            session.state == "running"
        ):
            session.cancel("窗口不可用或鼠标已移出")
        if delayed and delayed.start is not None:
            delayed.poll(available(True))
        session.tick()
        if station and session.state == "locked" and session.encoding != RESPONSE_ENCODING:
            session.cancel("操作台仅支持 J6 双编码器诊断版")
        if session.state != "ready":
            armed = False
            last_second = None
        key = (session.state, session.message)
        if key != last:
            last = key
            if session.trial:
                profile = "　Kp 24 / Kd 0.32" if session.encoding == RESPONSE_ENCODING else ""
                title.configure(text=LABEL[session.trial] + profile)
                condition.configure(text=STAGE_CHECK[session.trial])
            if session.expiries and not station:
                prepare.configure(text="重新预检")
            for control in (*controls, prepare):
                control.configure(
                    state="normal" if session.state == "locked" else "disabled"
                )
            pose.configure(text=session.pose)
            status.configure(
                text=session.message,
                fg="#a21e22"
                if session.state == "closed" and not session.success
                else "#222",
            )
            running = session.state == "running"
            hold.configure(
                text="试验中　松开即请求停止" if running else "试验键已锁定",
                bg="#a24d07" if running else "#555",
                fg="white",
            )
            if session.state == "ready":
                root.after_idle(after_pose)
        # The title can resize the whole window when the longer jog label
        # changes. Only change the fixed-size status area during countdown.
        if session.state == "ready":
            seconds = max(0, math.ceil(session.ready_until - session.clock()))
            if seconds != last_second:
                last_second = seconds
                status.configure(text=f"预检剩余 {seconds} 秒。请核对位姿与实际净空。")
        if session.state != "closed":
            root.after(2, tick)
        else:
            try:
                session.archive()
                root.after_idle(review_closed)
            except OSError as exc:
                print(f"试验记录保存失败，关闭窗口时再保存。{exc}", flush=True)

    hold.bind("<ButtonPress-1>", press)
    hold.bind("<Leave>", leave)
    root.bind("<ButtonRelease-1>", release)
    root.bind("<Escape>", lambda e: session.cancel())
    for event in ("<FocusOut>", "<Unmap>", "<Visibility>"):
        root.bind(event, lost)
    root.protocol("WM_DELETE_WINDOW", close)
    tick()
    root.mainloop()
    if next_trial:
        frame.destroy()
    return next_trial


def save_report(session, directory):
    # Archive only after the serial port has closed. No tokens or raw USB commands.
    now = datetime.now().astimezone()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / now.strftime("wrist-%Y%m%d-%H%M%S-%f.json")
    report = dict(
        closed_at=now.isoformat(),
        trial=session.trial,
        wrist_encoding=session.encoding,
        zone_revision=session.cell.config["revision"],
        pose=session.pose,
        hold_count=session.seq,
        unused_expiries=session.expiries,
        window_event=session.window_event,
        ok=session.success,
        result=session.summary,
        live_samples=session.measured,
        message=session.message,
    )
    with path.open("x", encoding="utf-8") as out:
        json.dump(report, out, ensure_ascii=False, allow_nan=False, indent=2)
    return path


def main():
    import tkinter as tk

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--station", action="store_true", help="同一操作台逐轮手动操作，过滤短点")
    args = parser.parse_args()  # No device, gain, trigger or target override.
    try:
        cell = Workcell()
    except (OSError, ValueError, OverflowError, RecursionError) as exc:
        parser.error(f"请先在本机孪生页面核实并保存工作区。{exc}")
    try:
        require(DEVICE.is_char_device(), "未找到已登记的 v13 主控")
        root = tk.Tk()
        feed = Feed(ROOT / "build/readings/wrist-live.json")
        session = Session(USB(str(DEVICE)), cell, feed=feed)
    except (OSError, ValueError, termios.error, tk.TclError) as exc:
        parser.error(str(exc))
    try:
        if args.station:
            if panel(root, session, station=True):
                require(session.success and session.review_passed and session.trial == "hold",
                        "第一轮未通过复核")
                cell.check()
                session = Session(USB(str(DEVICE)), cell, feed=feed)
                while session.state == "checking":
                    session.tick()
                    time.sleep(0.002)
                if session.trial != "jog":
                    session.cancel("主控阶段已改变")
                panel(root, session, station=True)
        else:
            panel(root, session)
    finally:
        session.close()
        feed.close()
        if feed.error:
            print("观测快照异常，" + feed.error, flush=True)
        session.archive()


if __name__ == "__main__":
    main()
