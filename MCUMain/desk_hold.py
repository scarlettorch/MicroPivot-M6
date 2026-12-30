"""H723 desktop hold input and live, disabled six-axis MOVEJ rehearsal."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
import ctypes as ct
from datetime import datetime
import json
import queue
import time
import tkinter as tk
from tkinter import ttk

from approach import STATION, SYNC_STAGE
from bench_feedback import number
import j6_cable
from j5_panel import Hold, clock
from jog import require
import joint_monitor as monitor
from m6 import ROOT, USB
from twin_workspace import load_zones

GAP_MS = 150
PRESS_SECONDS = 0.45
NAVY, TEAL, RED = "#18334b", "#076864", "#a73432"
MUTED, PAPER = "#50697e", "#edf3f6"
FONT = "Noto Sans CJK SC"


class Mouse:
    """Confirm the current left button mask even if a release event was lost."""

    def __init__(self, root):
        require(root.tk.call("tk", "windowingsystem") == "x11", "需要本机 X11 桌面")
        self.x = ct.CDLL("libX11.so.6")
        self.x.XOpenDisplay.argtypes = [ct.c_char_p]
        self.x.XOpenDisplay.restype = ct.c_void_p
        self.x.XDefaultRootWindow.argtypes = [ct.c_void_p]
        self.x.XDefaultRootWindow.restype = ct.c_ulong
        self.x.XCloseDisplay.argtypes = [ct.c_void_p]
        self.x.XQueryPointer.argtypes = [
            ct.c_void_p,
            ct.c_ulong,
            *([ct.POINTER(ct.c_ulong)] * 2),
            *([ct.POINTER(ct.c_int)] * 4),
            ct.POINTER(ct.c_uint),
        ]
        self.display = self.x.XOpenDisplay(None)
        require(self.display, "无法读取本机鼠标状态")
        self.screen = self.x.XDefaultRootWindow(self.display)
        root.bind("<Destroy>", self.close, add="+")
        self.root = root

    def down(self):
        mask = ct.c_uint()
        args = [ct.c_ulong(), ct.c_ulong(), *(ct.c_int() for _ in range(4)), mask]
        ok = self.x.XQueryPointer(
            self.display, self.screen, *(ct.byref(v) for v in args)
        )
        return bool(ok and mask.value & (1 << 8))

    def close(self, event):
        if event.widget == self.root and self.display:
            self.x.XCloseDisplay(self.display)
            self.display = None


def controller(usb):
    info = monitor.info_for(usb)
    require(
        info["state"] == "monitor"
        and info.get("local_job") is False
        and info.get("dry_gap_ms") == GAP_MS
        and type(info.get("desk_inhibit")) is bool,
        "请检查六轴联调固件版本",
    )
    return info


def contact_message(info):
    if "aux_contact" not in info:
        return ""
    if info.get("aux_pin") in ("disabled", "none", ""):
        return ""
    if info.get("aux_pin") != "H1.7/PE2" or info["aux_contact"] == "error":
        return "辅助停止输入异常，请检查主控"
    if info["aux_contact"] != "closed":
        return "H1.7 常闭触点开路，已锁定。请检查按钮和接线"
    if info.get("aux_latched") is not False:
        if info.get("aux_irq", 0):
            return "H1.7 已闭合，仍锁定。检测到停止输入变化，请核对按钮和接线"
        return "H1.7 触点已闭合，仍锁定。请手动清除并复查"
    return ""


def stop_sample():
    """One non-actuating observation. Read GPIO even when CAN is unavailable."""
    usb = USB(str(monitor.DEVICE))
    with closing(usb.port):
        info = controller(usb)
        require(
            info.get("aux_pin") in ("H1.7/PE2", "disabled", "none")
            and info.get("aux_contact") in ("closed", "open", "error")
            and type(info.get("aux_generation")) is int
            and type(info.get("aux_latched")) is bool,
            "缺少主控输入状态",
        )
        feedback = None
        if not info["fault"]:
            row = usb.command("inspect")
            if row.get("ok") is True:
                monitor.check_feedback(row)
                feedback = row
            else:
                info = controller(usb)
        return info, feedback


def stop_state(info, row):
    """Only a fresh disabled scan can describe drive feedback. Never infer power."""
    contact = {"open": "开路", "closed": "闭合", "error": "输入异常",
               "disabled": "未连接"}[info["aux_contact"]]
    lock = "停止已锁定" if info["aux_latched"] or info["desk_inhibit"] else "停止未锁定"
    if info["fault"]:
        lock += "，故障已锁定"
    pin = info.get("aux_pin", "H1.7")
    status = f"{pin} {contact}   /   {lock}   /   事件序号 {info['aux_generation']}"
    issue = contact_message(info)
    if info["desk_inhibit"] and not issue:
        issue = "软件停止已锁定"
    if info["fault"] or row is None:
        issue = monitor.problem(info) if info["fault"] else "六轴反馈中断"
    elif row["watchdog_ok_mask"] != 63:
        issue = monitor.watchdog_text(row)
    return status, issue


def input_diagnostics(info):
    if "aux_irq" not in info:
        return ""
    if not info["aux_irq"]:
        return "本次主控启动后尚未记录到 H1.7 中断"
    return (
        f"中断 {info['aux_irq']} 次，响应时高电平 {info['irq_high']} 次、"
        f"低电平 {info['irq_low']} 次、读错 {info['irq_error']} 次"
    )


def can_probe(info):
    return (
        info.get("drive_probe") is True
        and info.get("fault") == 1
        and info.get("reason") in ("can_rx_timeout", "can_tx_timeout", "can_tx_error", "can_bus_off")
    )


def probe_drives(usb):
    """One explicit communication check. No acknowledgement or motion commands."""
    before = controller(usb)
    require(can_probe(before), "主控不支持当前状态下的通信复查")
    row = usb.command("probe-drives")
    require(row.get("ok") is True, monitor.problem(row))
    ticks = row.get("timeout_ticks")
    require(
        row.get("actuation") is False
        and row.get("motion_permitted") is False
        and row.get("fault") == 1
        and row.get("observed_disabled_mask") == 63
        and type(row.get("sample_us")) is int
        and row["sample_us"] > 0
        and isinstance(ticks, list)
        and len(ticks) == 6
        and all(type(t) is int and 0 <= t <= 0xFFFFFFFF for t in ticks),
        "复查数据无效",
    )
    after = controller(usb)
    require(
        can_probe(after)
        and all(
            before[k] == after[k]
            for k in ("reason", "axis", "aux_latched", "aux_generation", "desk_inhibit")
        ),
        "复查期间主控或停止输入有变化",
    )
    return "六轴应答且失能，" + monitor.watchdog_text(row)


def ready(usb, publish=None):
    info = controller(usb)
    require(info["fault"] == 0, monitor.problem(info))
    require(not info["desk_inhibit"], "软件停止已锁定，请清除并复查")
    require(load_zones()["revision"] == STATION, "禁入区设置已改变")
    row = usb.command("inspect")
    monitor.check_feedback(row)
    if publish is not None:
        publish(dict(row, contact=info.get("aux_contact")))
    issue = contact_message(info)
    require(not issue, issue)
    require(row["watchdog_ok_mask"] == 63, monitor.watchdog_text(row))
    require(max(abs(SYNC_STAGE - row["stage_deg"])) < 1e-4, "复位目标已改变")
    j6_cable.check(row["q_deg"][5], bounds=j6_cable.snapshot_bounds(info))
    return row


def check_frame(row, first=None, previous=None):
    require(
        row.get("ok") is True,
        {
            "dry_sequence": "本次按住已失效",
            "dry_timeout": "主控未及时收到下一帧",
            "desk_inhibit": "软件停止已锁定",
            "moving": "实测关节位置或速度变化",
            "watchdog_mismatch": "驱动通信超时设置异常",
            "workcell": "复位路径与禁入区冲突",
            "j6_cable": "J6 超出线束余量",
            "joint_limit": "复位路径超出主控限位",
        }.get(row.get("error"), monitor.problem(row)),
    )
    require(
        row["actuation"] is False
        and row["motion_permitted"] is False
        and row["observed_disabled_mask"] == row["watchdog_ok_mask"] == 63
        and row["zone_revision"] == STATION
        and all(
            type(row[k]) is int
            for k in ("sample_us", "stamp_us", "elapsed_ms", "duration_ms")
        )
        and 0 < row["sample_us"] <= row["stamp_us"]
        and 0 <= row["elapsed_ms"] <= row["duration_ms"] <= 120000
        and 100 <= row["duration_ms"]
        and row["duration_ms"] % 5 == 0,
        "主控预演状态异常",
    )
    for k in ("q_deg", "reference_deg"):
        values = row[k]
        require(
            isinstance(values, list) and len(values) == 6 and all(map(number, values)),
            "角度数据异常",
        )
        j6_cable.check(values[5])
    if first is None:
        require(row["elapsed_ms"] == 0, "预演起点异常")
        first = row
    else:
        require(
            row["duration_ms"] == first["duration_ms"]
            and row["sample_us"] == row["stamp_us"]
            and 0 < row["stamp_us"] - previous["stamp_us"] < GAP_MS * 1000
            and row["elapsed_ms"]
            == min(row["duration_ms"], (row["stamp_us"] - first["stamp_us"]) // 1000),
            "预演时序中断",
        )
    # Check the H723's interpolated reference independently of the measured pose.
    u = row["elapsed_ms"] / row["duration_ms"]
    start = first["q_deg"]
    target = start + (SYNC_STAGE - start) * (u**3 * (10 - 15 * u + 6 * u * u))
    require(max(abs(target - row["reference_deg"])) < 0.001, "主控轨迹与桌面计算不一致")
    require(max(abs(x - y) for x, y in zip(row["q_deg"], start)) < 0.1, "关节读数变化")


def rehearse(usb, hold, publish):
    """No queued renewals. Only the GUI can refresh a hold."""
    ready(usb)
    if not hold.check():
        return "按住已取消，未开始预演"
    first = previous = None
    try:
        while hold.check():
            cmd = "dry-home" if previous is None else f"dry-next {previous['stamp_us']}"
            row = usb.command(cmd)
            check_frame(row, first, previous)
            if not hold.check():
                break
            if first is None:
                first = row
            previous = row
            publish(row)
            if row["elapsed_ms"] == row["duration_ms"]:
                return "预演完成，六轴参考值已到阶段目标"
            time.sleep(0.020)
        return f"{hold.reason or '已取消'}，预演已停止"
    finally:
        if usb.port.is_open:
            reply = usb.command("dry-release")
            require(
                reply.get("ok") is True
                and reply["dry_active"] is False
                and reply["actuation"] is False
                and reply["motion_permitted"] is False,
                "未确认预演结束，请复查",
            )


def operate(action, hold, publish):
    usb = USB(str(monitor.DEVICE))
    with closing(usb.port):
        if action == "probe":
            return probe_drives(usb)
        if action == "stop":
            # Stop is never conditional on successful geometry or encoder checks.
            reply = usb.command("desk-stop")
            require(
                reply.get("ok") is True
                and reply.get("desk_inhibit") is True
                and reply.get("dry_active") is False,
                "主控未确认软件停止请求",
            )
            return "主控已锁定软件停止，清除并复查后才能再次预演"
        if action == "clear":
            controller(usb)
            monitor.acknowledge(usb)
        elif action == "hold":
            return rehearse(usb, hold, publish)
        else:
            require(action == "read", "未知操作")
        ready(usb, publish)
        return (
            "复查通过" if action == "clear" else "已读取六轴角度"
        ) + "，按住下方按钮开始预演"


class Panel:
    def __init__(self, root):
        self.root = root
        self.mouse = Mouse(root)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.updates = queue.SimpleQueue()
        self.job = self.hold = self.down = None
        self.poll = self.last_event = self.stamp = None
        self.poll_due = clock()
        self.log = (
            ROOT
            / "build/readings"
            / datetime.now().strftime("stop-%Y%m%d-%H%M%S-%f.jsonl")
        )
        self.log.parent.mkdir(parents=True, exist_ok=True)
        self.action = ""
        self.probe_note = ""
        self.probe_available = False
        self.enabled = self.closing = False
        root.title("MicroPivot M6  ·  桌面按住联调")
        root.configure(bg=PAPER)
        root.resizable(False, False)
        body = tk.Frame(root, bg=PAPER)
        body.pack(padx=24, pady=20)

        def label(parent, text, size=10, color=NAVY, bold=False, **kw):
            return tk.Label(
                parent,
                text=text,
                font=(FONT, size, "bold" if bold else "normal"),
                bg=parent["bg"],
                fg=color,
                **kw,
            )

        top = tk.Frame(body, bg=PAPER)
        top.pack(fill="x")
        label(top, "M6   /   六轴复位联调", 15, bold=True).pack(side="left")
        badge = label(
            top, "无动力预演  ·  不使能电机", 10, "#854408", True, padx=10, pady=4
        )
        badge.config(bg="#fff0d4")
        badge.pack(side="right")
        self.contact = label(body, "正在读取 H1.7", 10, MUTED, True)
        self.contact.pack(anchor="w", pady=(7, 0))
        self.diagnostics = label(body, "", 9, MUTED)
        self.diagnostics.pack(anchor="w")
        label(body, "动力急停未接入电源反馈，无法从通信状态确认断电。", 9, MUTED).pack(
            anchor="w"
        )
        self.readout = label(body, "等待读取主控", 10, MUTED)
        self.readout.pack(anchor="w", pady=(5, 12))
        table = tk.Frame(body, bg="white", padx=15, pady=12)
        table.pack(fill="x")
        self.cells = []
        for c, name in enumerate(("关节", "编码器实测", "主控参考", "阶段目标")):
            table.columnconfigure(c, weight=1)
            label(table, name, 10, MUTED, width=7 if not c else 12).grid(
                row=0, column=c, pady=(0, 6)
            )
        for j, goal in enumerate(SYNC_STAGE):
            label(table, f"J{j + 1}", 11, NAVY, True).grid(row=j + 1, column=0, pady=2)
            cells = []
            for col, color in enumerate((NAVY, TEAL, MUTED), 1):
                cell = tk.Label(
                    table,
                    text="—" if col < 3 else f"{goal:+.2f}°",
                    font=("DejaVu Sans Mono", 12),
                    fg=color,
                    bg="white",
                    width=10,
                )
                cell.grid(row=j + 1, column=col, pady=2)
                cells.append(cell)
            self.cells.append(cells)
        self.bar = ttk.Progressbar(body, mode="determinate")
        self.bar.pack(fill="x", pady=(16, 4))
        self.progress = label(body, "等待阶段轨迹", 10, MUTED)
        self.progress.pack(anchor="w")
        self.status = label(
            body, "", 10, TEAL, True, anchor="w", justify="left", height=2
        )
        self.status.pack(fill="x")
        self.status.config(wraplength=620)
        self.button = label(
            body,
            "按住预演复位   ·   松开停止",
            13,
            "white",
            True,
            pady=14,
            takefocus=True,
        )
        self.button.pack(fill="x")
        self.button.bind("<ButtonPress-1>", self.press)
        self.button.bind("<Leave>", lambda e: self.release("鼠标已移出"))
        self.button.bind("<FocusOut>", lambda e: self.release("按钮失去焦点"))
        root.bind("<ButtonRelease-1>", lambda e: self.release("已松开"))
        root.bind("<Unmap>", lambda e: self.release("窗口已隐藏"))
        root.bind("<Escape>", self.stop)
        root.protocol("WM_DELETE_WINDOW", self.close)
        actions = tk.Frame(body, bg=PAPER)
        actions.pack(fill="x", pady=(10, 8))

        def button(text, fn, bg="#dce7ee", fg=NAVY):
            b = tk.Button(
                actions,
                text=text,
                font=(FONT, 10, "bold"),
                relief="flat",
                pady=7,
                command=fn,
                bg=bg,
                fg=fg,
                cursor="hand2",
                highlightthickness=0,
            )
            b.pack(side="left", expand=True, fill="x", padx=(0, 4))
            return b

        self.read = button(
            "读取姿态", lambda: self.start("probe" if self.probe_available else "read")
        )
        self.clear = button("清除故障并复查", lambda: self.start("clear"))
        self.halt = button("软件停止   Esc", self.stop, RED, "white")
        # Escape and mouse-down request the stop immediately, even while
        # another read is pending. Do not queue the request again on release.
        self.halt.bind("<ButtonPress-1>", self.stop)
        self.halt.bind("<ButtonRelease-1>", lambda event: "break")
        label(
            body, "松开、移出或失焦即取消。GPIO 和桌面按钮均依赖主控。", 9, MUTED
        ).pack(anchor="w")
        # Reserve the full telemetry width before showing the button. A resize
        # under a stationary pointer could otherwise cancel the press.
        self.readout.config(text=self.sample_text("00:00:00"))
        root.update_idletasks()
        root.minsize(root.winfo_reqwidth(), root.winfo_reqheight())
        self.start("read")
        root.after(10, self.tick)
        root.after(300, self.watch)

    def record(self, event, sample_us=None, info=None):
        if event == self.last_event:
            return
        self.last_event = event
        record = dict(
            at=datetime.now().astimezone().isoformat(),
            sample_us=sample_us,
            state=event,
            actuation=False,
            power_confirmed=None,
        )
        if info and "aux_irq" in info:
            record["stop_input"] = {
                key: info[key]
                for key in (
                    "aux_generation",
                    "aux_irq",
                    "irq_high",
                    "irq_low",
                    "irq_error",
                    "last_irq_us",
                )
            }
        try:
            with self.log.open("a", encoding="utf8") as f:
                print(json.dumps(record, ensure_ascii=False), file=f)
        except OSError as exc:
            print("无法保存按键记录", exc, flush=True)

    def clear_feedback(self, message):
        self.readout.config(text=message)
        for measured, ref, _ in self.cells:
            measured.config(text="—")
            ref.config(text="—")
        self.bar.config(value=0)
        self.progress.config(text="等待阶段轨迹")

    def watch(self):
        # The same sole USB writer handles idle polling and user actions. No
        # info request may invalidate the token during a held rehearsal.
        if self.closing:
            return
        if self.poll is not None and self.poll.done():
            poll, self.poll = self.poll, None
            if not self.job and self.down is None:
                try:
                    info, row = poll.result()
                    status, issue = stop_state(info, row)
                    stamp = row["sample_us"] if row else None
                    reboot = (
                        stamp is not None
                        and self.stamp is not None
                        and stamp <= self.stamp
                    )
                    if reboot:
                        issue = "采样时间回退，请复查主控和驱动"
                    self.stamp = stamp
                    self.record(
                        [status, issue, info.get("reason"), info.get("axis"), reboot],
                        stamp,
                        info,
                    )
                    self.diagnostics.config(text=input_diagnostics(info))
                    self.contact.config(text=status, fg=RED if issue else TEAL)
                    self.probe_available = can_probe(info)
                    self.read.config(
                        text="复查通信" if self.probe_available else "读取姿态"
                    )
                    if not self.probe_available:
                        self.probe_note = ""
                    if row:
                        self.show_measured(row)
                    else:
                        self.clear_feedback("主控在线，六轴当前状态未知")
                        if self.probe_note:
                            self.progress.config(text=self.probe_note)
                    self.poll_due = clock() + 0.20
                except Exception as exc:
                    self.probe_note = ""
                    self.probe_available = False
                    self.read.config(text="读取姿态")
                    issue = "连接中断或数据无效，请重新读取姿态"
                    self.record(["unknown", str(exc)[:120]])
                    self.contact.config(text="主控触点与锁定状态未知", fg=RED)
                    self.diagnostics.config(text="")
                    self.clear_feedback("六轴当前状态未知，已清空旧读数")
                    self.poll_due = clock() + 1
                if issue:
                    self.enabled = False
                    self.controls()
                    self.status.config(
                        text=("锁定时记录的" if self.probe_note else "") + issue, fg=RED
                    )
                elif not self.enabled:
                    self.status.config(text="主控已连接，请重新读取姿态", fg=MUTED)
        if (
            self.poll is None
            and not self.job
            and self.down is None
            and clock() >= self.poll_due
        ):
            self.poll = self.pool.submit(stop_sample)
        self.root.after(50, self.watch)

    def press(self, event):
        if (
            event.send_event
            or not self.enabled
            or self.job
            or self.down is not None
            or self.closing
            or not self.mouse.down()
        ):
            return
        self.button.focus_set()
        self.down = clock()
        self.status.config(text="请保持按住，正在确认本机输入", fg=TEAL)

    def release(self, why):
        if self.down is None:
            return
        self.down = None
        if self.hold:
            self.hold.cancel(why)
        self.status.config(
            text=why + "，正在结束预演" if self.job else why + "，未开始预演"
        )

    def stop(self, event=None):
        self.release("软件停止")
        if self.action != "stop":
            self.start("stop")
        return "break"

    def start(self, action):
        if self.closing or (self.job and action != "stop"):
            return
        self.action = action
        self.probe_note = ""
        if self.poll is not None:
            self.poll.cancel()
            self.poll = None
        self.contact.config(
            text="正在复查输入" if action != "hold" else "按住预演中，主控逐帧检查输入",
            fg=MUTED,
        )
        self.enabled = False
        self.updates = queue.SimpleQueue()
        self.hold = Hold() if action == "hold" else None
        if self.hold:
            self.hold.fresh = clock()
        else:
            self.down = None
        self.status.config(
            fg=RED if action == "stop" else TEAL,
            text={
                "read": "正在读取六轴状态…",
                "probe": "单次复查六轴通信，保留停止和故障锁定…",
                "clear": "正在复查失能状态和角度…",
                "stop": "已取消本机预演，等待主控确认…",
                "hold": "保持按住，主控正在计算复位路径…",
            }[action],
        )
        if action != "stop":
            self.clear_feedback("等待新的主控数据")
        self.job = self.pool.submit(operate, action, self.hold, self.updates.put)
        self.controls()

    def controls(self):
        for btn in (self.read, self.clear):
            btn.config(state="disabled" if self.job else "normal")
        running = self.action == "hold"
        self.button.config(
            bg=TEAL if self.enabled or running else "#667e90",
            cursor="hand2" if self.enabled or running else "arrow",
            text="继续按住   ·   松开停止"
            if running
            else "按住预演复位   ·   松开停止",
        )

    @staticmethod
    def sample_text(now, watchdog="驱动超时 100 ms", contact="H1.7 已闭合"):
        return f"{now}  采样时六轴失能    /    {watchdog}    /    {contact}"

    def show_measured(self, row):
        self.readout.config(
            text=self.sample_text(
                datetime.now().strftime("%H:%M:%S"),
                "驱动超时 100 ms"
                if row.get("watchdog_ok_mask") == 63
                else "驱动超时设置异常",
                f"心跳上限 {GAP_MS} ms",
            )
        )
        for i, (measured, _, _) in enumerate(self.cells):
            measured.config(text=f"{row['q_deg'][i]:+.2f}°")

    def render(self, row):
        self.show_measured(row)
        for i, (_, ref, _) in enumerate(self.cells):
            if "reference_deg" in row:
                ref.config(text=f"{row['reference_deg'][i]:+.2f}°")
        ms = row.get("elapsed_ms", 0)
        duration = row["duration_ms"]
        if duration:
            self.bar.config(maximum=duration, value=ms)
            self.progress.config(
                text=f"复位参考轨迹    {ms / 1000:5.1f} / {duration / 1000:.1f} 秒     ·     {100 * ms / duration:.1f}%"
            )
        if self.hold and self.down is not None:
            self.status.config(text="主控正在预演，实测角度与参考角度分列显示")

    def tick(self):
        if self.down is not None:
            x, y = self.root.winfo_pointerxy()
            if not self.mouse.down():
                self.release("已松开")
            elif (
                self.root.focus_get() != self.button
                or self.root.winfo_containing(x, y) != self.button
            ):
                self.release("焦点或鼠标已移出")
            elif self.hold:
                if not self.hold.check(refresh=True):
                    self.release(self.hold.reason)
            elif clock() - self.down >= PRESS_SECONDS:
                self.start("hold")
        if self.job:
            finished = self.job.done()
            latest = None
            while not self.updates.empty():
                latest = self.updates.get_nowait()
            if latest:
                self.render(latest)
            if finished:
                try:
                    msg = self.job.result()
                    self.enabled = self.action in ("read", "clear", "hold")
                except Exception as exc:
                    msg = f"请复查   {str(exc)[:90]}"
                    self.enabled = False
                if self.action == "probe":
                    self.probe_note = datetime.now().strftime("%H:%M:%S  ") + msg
                    self.record(["probe", self.probe_note])
                self.status.config(text=msg, fg=TEAL if self.enabled else RED)
                self.job = self.hold = self.down = None
                self.action = ""
                self.controls()
        if self.closing and not self.job:
            self.pool.shutdown(wait=False)
            self.root.destroy()
            return
        self.root.after(10, self.tick)

    def close(self):
        self.closing = True
        self.release("关闭窗口")


if __name__ == "__main__":
    window = tk.Tk()
    Panel(window)
    window.mainloop()
