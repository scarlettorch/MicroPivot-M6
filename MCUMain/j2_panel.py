"""Local, single-use Linux panel for the unloaded J2 fixture firmware only."""

import argparse
import fcntl
import json
import math
import os
import termios
import time
import tty

CHECKS = (
    "专用夹具已验证能承受全部重力，J2 已卸载，断电也不会下落。",
    "J1、J3、J4、J5、J6 均已机械固定，试验无需电机承重。",
    "工具已拆下，J6 和快换座全程悬空且远离障碍物，已脱离原接触姿态。",
    "独立于电脑和主控的硬接线急停、防坠装置均已实测有效。",
    "工作区已清空，现场监护人在急停旁待命。",
    "已核实驱动器无残留目标，其他控制源已断开。",
)
PERIOD = 0.020
MAX_GAP = 0.035  # Fail before the MCU's independent 60 ms hold deadline.
MAX_RUN = 1.05  # Includes firmware preflight, 0.8 s excursion and shutdown.
CONTACT = (8.61, -38.91, 88.18, -4.04, 49.75, -55.60)
UNCONFIRMED = "未确认失能。请使用独立硬件急停并由现场人员核实。"


def unique_fields(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("回包字段重复")
    return data


class USB:
    """One nonblocking file descriptor. No worker, reconnect or write retry."""

    def __init__(self, device):
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.buffer = bytearray()
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            tty.setraw(self.fd, termios.TCSANOW)
            settings = termios.tcgetattr(self.fd)
            settings[2] = (settings[2] | termios.CLOCAL | termios.CREAD) & ~termios.CRTSCTS
            settings[4] = settings[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            self.close()
            raise

    def send(self, command):
        packet = f"m6 {command}\r".encode("ascii")
        if os.write(self.fd, packet) != len(packet):
            raise OSError("串口写入不完整")

    def receive(self):
        if b"\n" not in self.buffer:
            try:
                chunk = os.read(self.fd, 1024)
            except BlockingIOError:
                return None
            if not chunk:
                raise OSError("串口已断开")
            self.buffer.extend(chunk)
        if len(self.buffer) > 2048:
            raise ValueError("回包过长")
        while b"\n" in self.buffer:
            line, _, self.buffer = self.buffer.partition(b"\n")
            if line.strip():
                data = json.loads(line, object_pairs_hook=unique_fields)
                if not isinstance(data, dict):
                    raise ValueError("回包格式错误")
                return data
        return None

    def close(self):
        os.close(self.fd)


def vector(values):
    return (
        isinstance(values, list)
        and len(values) == 6
        and all(type(v) in (int, float) and math.isfinite(v) for v in values)
    )


class Session:
    """Only a fresh button press starts the hold stream. Tk drives every tick."""

    def __init__(self, port, clock=time.monotonic, *, twin=None):
        self.port, self.clock, self.twin = port, clock, twin
        self.state = "checking"
        self.message = "正在核对专用试验固件…"
        self.pose = self.reason = ""
        self.seq = 0
        self.token = None
        self.pending = False
        self.send("info", 1.0)

    def send(self, command, timeout):
        self.pending = True
        self.deadline = self.clock() + timeout
        try:
            self.port.send(command)
        except OSError as exc:
            self.fail(str(exc))

    def finish(self, message):
        if self.state != "closed":
            self.state = "closed"
            self.token = None
            self.message = message
            self.port.close()

    def fail(self, why):
        if self.state in ("preparing", "ready", "running"):
            self.cancel(why)
        elif self.state == "checking":
            self.finish(f"未连接专用固件，禁止试验。{why}")
        elif self.state == "locked":
            self.finish(f"未发送预检请求，禁止试验。{why}")
        elif self.state != "closed":
            self.finish(f"{why}。{UNCONFIRMED}")

    def check_twin(self):
        try:
            if self.twin is None or self.twin.unchanged() is not True:
                raise ValueError("许可缺失、已过期或配置已变更")
        except (ValueError, OSError) as exc:
            self.fail(f"本地孪生复核失败。{exc}")
            return False
        return True

    def prepare(self, checks, confirmation):
        if self.state != "locked":
            return
        if len(checks) != len(CHECKS) or not all(checks) or confirmation != "J2":
            self.message = "须逐项现场核实并输入 J2。"
            return
        if not self.check_twin():
            return
        self.state = "preparing"
        self.ready_until = self.clock() + 10.0
        self.message = "正在预检。仅查询，请勿按住试验键。"
        self.send("prepare", 1.0)

    def press(self):
        if self.state != "ready":
            return
        pressed = self.clock()
        if pressed >= self.ready_until:
            self.cancel("预检已过期")
            return
        if not self.check_twin():
            return
        now = self.clock()
        if now >= self.ready_until or now >= pressed + MAX_GAP:
            self.cancel("预检已过期" if now >= self.ready_until else "按住超时")
            return
        self.state = "running"
        self.run_until = pressed + MAX_RUN
        self.last_hold = pressed  # Bound the first check by the same gap as a renewal.
        self.message = "持续按住。松开或移出即请求停止。"
        self.hold()

    def hold(self):
        if self.state != "running" or self.pending:
            return
        if not self.check_twin():
            return
        # Filesystem latency must count towards the deadlines, even on the first press.
        now = self.clock()
        if not self.seq and now >= self.ready_until:
            self.cancel("预检已过期")
            return
        if now >= self.last_hold + MAX_GAP or now >= self.run_until:
            self.cancel("按住超时")
            return
        self.seq += 1
        self.last_hold = now
        self.send(f"hold {self.token} {self.seq}", MAX_GAP)

    def cancel(self, reason="已请求取消"):
        if self.state not in ("preparing", "ready", "running"):
            return
        self.reason = reason
        self.state = "cancelling"
        self.token = None
        self.message = f"{reason}，正在请求停止。{UNCONFIRMED}"
        self.send("estop", 0.5)

    def close(self):
        self.cancel("窗口关闭")
        self.finish(self.message)

    def collect(self):
        self.state = "collecting"
        self.token = None
        self.result_until = self.clock() + 0.5
        self.message = f"{self.reason} 正在核实失能状态…"
        self.send("result", 0.2)

    def reply(self, data):
        if not isinstance(data, dict):
            raise ValueError("回包格式错误")
        if data.get("source") != "j2_fixture":
            self.finish(f"固件来源不符，已断开。{UNCONFIRMED}")
            return
        phase = data.get("phase")
        seq = data.get("seq", 0)
        if self.state == "cancelling" and (phase == "ready" or seq or data.get("ok") is False):
            # A release can outrun a pending prepare/hold acknowledgement.
            # Never let that late reply authorize another hold.
            return
        if data.get("ok") is not True:
            raise ValueError(f"主控拒绝请求 ({data.get('error', '?')})")
        if not self.pending:
            raise ValueError("收到非预期回包")
        self.pending = False
        if self.state == "checking":
            if (
                data.get("actuation") is not True
                or phase != "locked"
                or type(data.get("api")) is not int
                or data["api"] != 1
                or type(data.get("bus_error")) is not int
                or data["bus_error"] != 0
            ):
                raise ValueError("固件版本、锁定状态或总线异常")
            self.state = "locked"
            self.message = "专用固件已锁定。请先核对现场条件。"
        elif self.state == "preparing":
            token, q, tcp = data.get("token"), data.get("q_deg"), data.get("tcp")
            if phase != "ready" or type(token) is not int or not 0 < token <= 0xFFFFFFFF:
                raise ValueError("无效预检许可")
            if data.get("bus_error", 0) != 0 or not vector(q) or not vector(tcp):
                raise ValueError("无效预检位姿")
            if tcp[2] < 50 or all(abs(a - b) <= 1 for a, b in zip(q, CONTACT)):
                raise ValueError("禁止在原接触姿态或低位试验")
            if self.twin is None:
                raise ValueError("缺少本地孪生许可")
            report = self.twin.verify(q, tcp)
            if not isinstance(report, str) or not report.strip():
                raise ValueError("本地孪生未返回有效的复核结果")
            if self.clock() >= self.ready_until:
                raise ValueError("预检已过期")
            self.pose = (
                f"关节角 (°)  {q}\nTCP (mm, °)  {tcp}   模型高度不能证明实际净空。\n{report}"
            )
            self.token = token
            self.state = "ready"
            self.message = "请核对位姿，再单独按住试验键。预检 10 秒后失效。"
        elif self.state == "running":
            if type(seq) is not int or seq != self.seq:
                raise ValueError("按住确认序号错误")
            if phase in ("done", "fault"):
                self.collect()
            elif data.get("bus_error", 0) != 0:
                self.cancel("主控总线异常")
            elif phase == "stopping":
                self.cancel("主控正在停止")
            elif phase not in ("starting", "active"):
                raise ValueError("主控状态异常")
        elif self.state in ("cancelling", "collecting"):
            if type(seq) is not int or seq or type(data.get("disabled")) is not bool:
                raise ValueError("停机确认格式异常")
            if phase not in ("locked", "stopping", "done", "fault"):
                raise ValueError("停止未确认")
            if self.state == "cancelling":
                self.collect()
            elif phase == "stopping":
                self.next_result = self.clock() + PERIOD
            else:
                status = "J2 已确认失能，其他轴需现场核实。" if data["disabled"] else UNCONFIRMED
                self.finish(
                    f"{self.reason} {phase} ({data.get('reason', '?')})  {status}\n"
                    f"峰值 {data.get('peak_deg', '?')}°，末次偏移 {data.get('last_deg', '?')}°，"
                    f"峰值转矩 {data.get('peak_nm', '?')} Nm"
                )

    def tick(self):
        if self.state == "closed":
            return
        now = self.clock()
        if self.pending and now >= self.deadline:
            self.fail("通信超时")
            return
        if self.state == "running" and (now >= self.last_hold + MAX_GAP or now >= self.run_until):
            self.cancel("按住超时")
            return
        if self.state == "ready" and now >= self.ready_until:
            self.cancel("预检已过期")
            return
        if self.state == "collecting" and now >= self.result_until:
            self.fail("停机核实超时")
            return
        try:
            reply = self.port.receive()
            if reply is not None:
                self.reply(reply)
        except (ValueError, OSError, OverflowError, RecursionError) as exc:
            self.fail(str(exc))
            return
        if not self.pending:
            if self.state == "running" and now >= self.last_hold + PERIOD:
                self.hold()
            elif self.state == "collecting" and now >= self.next_result:
                self.send("result", 0.2)


def panel(root, session, device):
    import tkinter as tk
    from tkinter import ttk

    root.title("MicroPivot-M6  ·  J2 卸载夹具单次试验")
    frame = ttk.Frame(root, padding=18)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text=f"专用试验固件   {device}").pack(anchor="w")
    tk.Label(
        frame,
        text="禁止在 J6 接触支撑面时试验。严禁承重。\n"
        "仅 J2，目标 +0.15° 后返回，轨迹 0.8 秒。实际位移可能更大。\n"
        "软件停止不能代替硬件急停。",
        fg="#a21e22",
        justify="left",
        font=("TkDefaultFont", 12, "bold"),
    ).pack(anchor="w", pady=10)
    flags = [tk.BooleanVar(value=False) for _ in CHECKS]
    checks = []
    for text, flag in zip(CHECKS, flags):
        check = ttk.Checkbutton(frame, text=text, variable=flag)
        check.pack(anchor="w", pady=3)
        checks.append(check)

    row = ttk.Frame(frame)
    row.pack(fill="x", pady=12)
    ttk.Label(row, text="全部核实后输入 J2").pack(side="left")
    entry = ttk.Entry(row, width=6)
    entry.pack(side="left", padx=8)
    prepare = ttk.Button(
        row,
        text="读取位姿并预检",
        command=lambda: session.prepare([f.get() for f in flags], entry.get()),
    )
    prepare.pack(side="left")
    pose = tk.Label(frame, text="", width=1, height=6, wraplength=650, anchor="w", justify="left")
    pose.pack(fill="x")
    status = tk.Label(frame, anchor="w", justify="left", width=1, height=4, wraplength=650)
    status.pack(fill="x", pady=5)
    hold = tk.Label(frame, text="等待预检，请勿按住", height=3)
    hold.pack(fill="x", pady=6)
    tk.Button(
        frame,
        text="停止并取消  (Esc)",
        command=session.cancel,
        bg="#ac1d26",
        fg="white",
        height=2,
    ).pack(fill="x")

    obscured = set()
    press_allowed = False
    early_down = False

    def available(require_pointer=False):
        if obscured or not root.focus_displayof() or not hold.winfo_viewable():
            return False
        return not require_pointer or root.winfo_containing(*root.winfo_pointerxy()) == hold

    def ready_after_idle():
        # A synchronous twin verification can leave a press in Tk's event queue.
        # Drain it after rendering the pose, without running a nested event loop.
        nonlocal press_allowed
        if session.state != "ready":
            return
        if session.clock() >= session.ready_until:
            session.cancel("预检已过期")
        elif not available():
            session.cancel("窗口不可用")
        elif early_down:
            hold.configure(text="提前按下无效，请松开左键后重新按住")
        else:
            press_allowed = True
            hold.configure(bg="#175e48", text="鼠标左键按住进行一次试验  ·  松开即请求停止")

    def press(event):
        nonlocal early_down, press_allowed
        if event.send_event or event.state & 0x100:
            return "break"
        if not press_allowed:
            early_down = True
        elif session.state == "ready":
            press_allowed = False
            if available(require_pointer=True):
                session.press()
            else:
                session.cancel("窗口不可用或鼠标已移出")
        return "break"

    def release(event):
        nonlocal early_down
        if session.state == "running":
            session.cancel("鼠标已松开或移出")
        elif early_down and not event.send_event:
            early_down = False
            if session.state == "ready":
                root.after_idle(ready_after_idle)

    def leave(event):
        if session.state == "running":
            session.cancel("鼠标已松开或移出")

    def lost(event):
        if event.widget == root or event.widget == hold:
            if event.type == tk.EventType.Visibility:
                if event.state in ("VisibilityUnobscured", 0):
                    obscured.discard(event.widget)
                    return
                obscured.add(event.widget)
            session.cancel("窗口失焦或被遮挡")

    def close():
        session.close()
        root.destroy()

    last = None

    def tick():
        nonlocal last
        if not available(require_pointer=session.state == "running"):
            session.cancel("窗口不可用")
        session.tick()
        current = (session.state, session.message)
        if current != last:
            last = current
            for item in [*checks, entry, prepare]:
                item.configure(state="normal" if session.state == "locked" else "disabled")
            pose.configure(text=session.pose)
            status.configure(
                text=session.message, fg="#a21e22" if session.state == "closed" else "#222"
            )
            if session.state == "running":
                hold.configure(bg="#a24d07", fg="white", text="试验中  ·  松开即请求停止")
            else:
                waiting = session.state in ("checking", "locked", "preparing", "ready")
                hold.configure(
                    bg="#555", fg="white", text="等待预检，请勿按住" if waiting else "试验键已锁定"
                )
            if session.state == "ready":
                root.after_idle(ready_after_idle)
        if session.state != "closed":
            root.after(2, tick)

    hold.bind("<ButtonPress-1>", press)
    hold.bind("<Leave>", leave)
    root.bind("<ButtonRelease-1>", release)
    root.bind("<Escape>", lambda e: session.cancel())
    for event in ("<FocusOut>", "<Unmap>", "<Visibility>"):
        root.bind(event, lost)
    root.protocol("WM_DELETE_WINDOW", close)
    tick()
    root.mainloop()


def main():
    import tkinter as tk

    from fixture_twin import FixtureTwin

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="专用试验固件的 Linux USB 串口路径")
    args = parser.parse_args()
    try:
        twin = FixtureTwin()
        root = tk.Tk()
        session = Session(USB(args.device), twin=twin)
    except (OSError, ValueError, termios.error) as exc:
        parser.error(str(exc))
    try:
        panel(root, session, args.device)
    finally:
        session.close()


if __name__ == "__main__":
    main()
