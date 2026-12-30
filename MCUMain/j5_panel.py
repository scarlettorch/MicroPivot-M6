"""One local, hold-to-run J5 entry sweep. Never starts from a timer or a key."""

import argparse
from contextlib import closing
import math
from pathlib import Path
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from approach import Check
from bench_probe import entry_limits_match, probe
import jog
from tools.encoder_review import page, read_trial
from twin_workspace import strict_loads


def clock():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


FRESH_SECONDS = 0.045


def start_preview(usb, reference):
    """Read disabled axes only. A match never prepares or starts a profile."""
    data = jog.inspect(usb)
    info = data["info"]
    q = [axis["q_deg"] for axis in data["axes"]]
    error = [a - b for a, b in zip(q, reference["q_deg"], strict=True)]
    summary = f"J5 读数 {q[4]:+.2f}°，与起点相差 {error[4]:+.2f}°。"
    if info["phase"] == "fault":
        return False, summary + jog.stop_description(info)
    if (
        info["phase"] != "idle"
        or info["zone_revision"] != reference["revision"]
        or not entry_limits_match(info, jog.J5_SWEEP_LEVEL)
        or not jog.j5_park_matches(info, reference["q_deg"][4])
    ):
        return False, summary + "主控状态、工位或固件不匹配"
    if not all(
        math.isfinite(x) and abs(x) < 0.1 for x in error
    ) or not jog.j5_sweep_start(q[4], q[3]):
        return False, summary + "起点不符，仅可读取"
    if any(abs(a["speed_rad_s"]) > 0.05 for a in data["axes"]):
        return False, summary + "等待六轴停稳"
    return True, summary + "起点匹配，按住时会重新检查"


class Hold:
    """Latch the first cancellation, even if the UI subsequently recovers."""

    def __init__(self):
        self.fresh = 0.0
        self.reason = None
        self.lock = threading.Lock()
        self.saving = False

    def saving_disabled_trace(self, saving):
        with self.lock:
            self.saving = saving

    def cancel(self, why):
        with self.lock:
            if self.reason is None:
                self.reason = why

    def check(self, refresh=False):
        with self.lock:
            now = clock()
            age = now - self.fresh
            limit = 0.20 if self.saving and refresh else FRESH_SECONDS
            if self.reason is None and not 0 <= age < limit:
                self.reason = f"界面刷新超时（{age * 1000:.0f} 毫秒）"
            if self.reason is None and refresh:
                self.fresh = now
            return self.reason is None


class HeldUSB:
    """Gate motion packets in the sole USB writer. Never renew a stale GUI."""

    axis, prepare = 5, "profile 5 + 6"

    def __init__(self, usb, held, notify, *, home_step=None):
        self.usb, self.held, self.notify = usb, held, notify
        self.prepared = self.started = self.stopped = False
        self.home = home_step is not None
        if self.home:
            self.axis, level = home_step
            jog.home_duration(self.axis, level)
            self.prepare = f"homestp {self.axis} + {level}"

    def command(self, line):
        if line.startswith("pulse "):
            if not self.prepared or self.stopped:
                raise RuntimeError("本轮启动已失效")
            if not self.held():
                self.stopped = True
                self.notify("已松开，正在确认停机")
                reply = self.usb.command("estop")
                # The worker can take up to one control cycle to transition
                # from cancelled RUN to STOPPING. Do not renew the lease.
                deadline = clock() + 0.1
                while reply.get("phase") == "run" and clock() < deadline:
                    time.sleep(0.005)
                    reply = self.usb.command("result")
                return reply
            if not self.started:
                self.started = True
                self.notify(f"J{self.axis} 正在运行，松开即请求停机")
        elif line == self.prepare:
            if self.prepared or self.stopped or not self.held():
                raise RuntimeError("本次操作取消，未启动")
            self.prepared = True
        elif line == "estop":
            self.stopped = True
        elif not (
            line in ("state", "info", "result") or line.startswith(("axis ", "trace "))
        ):
            raise RuntimeError("本段指令不匹配")
        if not self.prepared and not self.held():
            raise RuntimeError("已取消，未启动")
        reply = self.usb.command(line)
        if (
            self.started
            and not self.stopped
            and reply.get("phase") in ("done", "fault", "stopping")
        ):
            self.stopped = True
            self.notify(
                "本段结束，正在核对失能并保存波形"
                if self.home
                else "指令已结束，可以松开。正在核对失能并保存波形"
            )
        return reply


def run(reference, baseline, output, held, notify, model):
    output.mkdir(exist_ok=False)
    usb = jog.USB(jog.DEVICE)
    gate = HeldUSB(usb, held, notify)
    try:
        result = probe(
            gate,
            reference,
            output,
            level=jog.J5_SWEEP_LEVEL,
            sign=1,
            entry=baseline,
            model=model,
        )
        print(result, flush=True)
        status = True, f"六轴已失能，J5 停稳后位移 {result['delta_deg'][4]:+.3f}°"
    except Exception as exc:
        try:
            final = jog.inspect(usb)
            info = final["info"]
            reason = (
                jog.stop_description(info) if info["phase"] == "fault" else str(exc)
            )
            if reason == "tracking":
                reason = "跟随偏差超限，已停机"
            if reason == "no_progress":
                reason = "运动进度不足，已停机"
            if reason == "rapid_motion":
                limit = info.get("window_limit_deg", 0.80)
                sign = "±" if info.get("window_signed") else ""
                reason = (
                    f"{info['progress_ms']} 毫秒内净位移超出 {sign}{limit:.2f}°，已停机"
                )
            state = "已确认六轴失能，" + str(reason)[:85]
        except Exception:
            state = "无法确认失能，请立即使用独立电源开关停机"
        else:
            if (output / "trial.json").exists():
                try:
                    error = strict_loads((output / "trial.json").read_text()).get(
                        "post_stop_error"
                    )
                    if error:
                        state += (
                            f"。失能复查 J{error.get('axis', '?')} 报 {error['error']}"
                        )
                except (OSError, ValueError, KeyError, TypeError):
                    state += "。无法读取本地复查记录"
        print(state, repr(exc), flush=True)
        status = False, state
    finally:
        usb.port.close()
    if not status[0] and not gate.started:
        print(f"未发送启动脉冲，准备指令已请求 {gate.prepared}", flush=True)
    if (output / "trace.json").exists():
        try:
            rec = read_trial(output)
            (output / "report.html").write_text(page([rec]))
            if not status[0] and rec["progress"]:
                w = rec["progress"]
                detail = (
                    "短窗输出净位移为负，未进入长窗复核。"
                    if w["negative_output_stop"]
                    else w["detail"]
                )
                status = (
                    False,
                    (
                        f"{status[1]}。{detail}电机侧 {w['motor']:+.4f}°，输出轴 {w['output']:+.4f}°，"
                        f"停稳后总位移 {rec['after_output']:+.3f}°"
                    ),
                )
        except Exception as exc:
            print("报告生成失败", repr(exc), flush=True)
    return status


class Panel:
    axis = 5

    def __init__(self, root, reference, baseline, output):
        self.root = root
        self.args = reference, baseline, output
        # Load meshes before the hold starts. probe still rechecks the live
        # pose, home, workcell configuration and path on this attempt.
        self.model = Check()
        self.messages = queue.Queue()
        self.hold = Hold()
        self.checking = None
        self.running = self.used = False
        self.down = None
        root.title("MicroPivot M6  ·  J5 单次测试  ·  制动预检 3×")
        root.configure(bg="#edf3f6")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)
        body = tk.Frame(root, background="white", padx=34, pady=26)
        body.pack(padx=16, pady=16)

        def label(text, size, color="#18384a", bold=False):
            obj = tk.Label(
                body,
                text=text,
                font=("sans", size, "bold" if bold else "normal"),
                anchor="w",
                justify="left",
                bg="white",
                fg=color,
                wraplength=870,
            )
            obj.pack(fill="x", pady=6)
            return obj

        label("MicroPivot M6    /    实机测试", 10, "#17685f", True)
        label("J5 腕部正向 10°", 19, bold=True)
        q = reference["q_deg"][4]
        self.duration = jog.glide_duration(5, jog.J5_SWEEP_LEVEL) / 1000
        label(
            f"参考起点 {q:+.2f}°    →    目标约 {q + 10:+.2f}°    ·    {self.duration:.2f} 秒",
            12,
        )
        label(
            f"仅 J5 单次正向运动。制动预检最多 {jog.J5_BRAKE_NM:.2f} N·m，驱动和反馈限值 0.32 N·m。",
            11,
        )
        label(
            "确认空载、线束无干涉、人员离开活动范围，电源开关在手边。",
            11,
            "#92410d",
            True,
        )
        label(
            "持续按住约 22 秒（检查约 6 秒，运动 16 秒）。提示“可以松开”后再松手。\n松开、移出按钮、窗口失焦或按 Esc 均请求停止。",
            11,
        )
        self.button = tk.Label(
            body,
            text="等待核对起点",
            font=("sans", 14, "bold"),
            bg="#536d80",
            fg="white",
            pady=19,
            cursor="arrow",
            takefocus=True,
        )
        self.button.pack(fill="x", pady=15)
        self.start_ok = False
        self.status = label("正在只读核对起点", 11, "#174d79", True)
        self.refresh = ttk.Button(body, text="重新读取失能位置", command=self.preview)
        self.refresh.pack(anchor="w", pady=4)
        self.bar = ttk.Progressbar(body, maximum=self.duration, length=750)
        self.bar.pack(fill="x", pady=8)
        label(
            f"单段差仅记录    ·    跨段 {jog.J5_ENTRY_LIMIT_DEG:g}°    ·    跟随 ±{jog.J5_SWEEP_TRACK_DEG:g}°    ·    单端位移 ±{jog.J5_WINDOW_LIMIT_DEG:g}° / {jog.J5_PROGRESS_MS} ms    ·    最低进度 {jog.J5_MIN_PROGRESS_DEG:g}° / {jog.J5_CONFIRM_MS} ms",
            10,
            "#536d80",
        )
        self.started = None
        self.bind_hold()

    def bind_hold(self):
        root = self.root
        self.button.bind("<ButtonPress-1>", self.press)
        self.button.bind("<Leave>", lambda _: self.release("鼠标移出了按钮"))
        root.bind("<ButtonRelease-1>", lambda _: self.release("鼠标左键已松开"))
        root.bind("<Escape>", lambda _: self.release("按下了 Esc"))
        self.button.bind("<FocusOut>", lambda _: self.release("按钮失去焦点"))
        root.bind("<Unmap>", lambda _: self.release("窗口已隐藏"))
        root.after_idle(self.preview)
        root.after(10, self.tick)

    def preview(self):
        if self.used or self.down is not None:
            return
        self.start_ok = False
        try:
            usb = jog.USB(jog.DEVICE)
            with closing(usb.port):
                match, text = start_preview(usb, self.args[0])
            self.start_ok = match
        except Exception as exc:
            text = f"尚未确认起点，{str(exc)[:90]}"
        self.button.config(
            text="按住运行   ·   松开停止"
            if self.start_ok
            else "等待原起点   ·   运行已锁定",
            bg="#12685d" if self.start_ok else "#536d80",
            cursor="hand2" if self.start_ok else "arrow",
        )
        self.status.config(text=text, fg="#12685d" if self.start_ok else "#92410d")

    def press(self, event):
        if not self.start_ok or self.used or self.down is not None or event.send_event:
            return
        self.button.focus_set()
        self.down = clock()
        self.status.config(text="保持按住，正在确认本机操作")

    def release(self, why):
        if self.down is None:
            return
        self.down = None
        if self.running:
            self.hold.cancel(why)
            self.checking = None
        elif not self.used:
            self.status.config(text=f"{why}，未启动。请重新按住按钮")

    def close(self):
        self.release("关闭窗口")
        if not self.running:
            self.root.destroy()
        else:
            self.status.config(text="已取消，正在核对失能状态")

    def worker(self):
        try:
            success, msg = run(
                *self.args,
                self.hold.check,
                lambda m: self.messages.put((None, m)),
                self.model,
            )
        except Exception as exc:
            success, msg = False, str(exc)[:110]
        if not success and self.hold.reason and ("取消" in msg or "cancelled" in msg):
            msg += f"（{self.hold.reason}）"
            print(msg, flush=True)
        self.messages.put((success, msg))

    def start_check(self):
        self.bar.config(maximum=6)
        self.status.config(text="1 / 2　检查静止状态、禁入区和起点，请继续按住")

    def poll_hold(self, now):
        if self.down is not None:
            x, y = self.root.winfo_pointerxy()
            if self.root.focus_get() != self.button:
                self.release("按钮失去焦点")
            elif self.root.winfo_containing(x, y) != self.button:
                self.release("鼠标移出了按钮")
            elif self.running and not self.hold.check(refresh=True):
                self.release(self.hold.reason)
            elif not self.used and now - self.down >= 0.6:
                self.used = self.running = True
                self.refresh.config(state="disabled")
                self.hold.fresh = self.checking = now
                self.button.config(text="继续按住   ·   松开停止", bg="#934212")
                self.start_check()
                threading.Thread(target=self.worker, daemon=False).start()

    def tick(self):
        now = clock()
        self.poll_hold(now)
        while not self.messages.empty():
            success, msg = self.messages.get_nowait()
            self.checking = None
            self.status.config(text=msg)
            if success is not None:
                self.running = False
                self.down = None
                self.button.config(
                    text="本次测试结束，关闭窗口退出", bg="#536d80", cursor="arrow"
                )
                self.status.config(fg="#12685d" if success else "#a13713")
                return
            if msg.startswith(f"J{self.axis} 正在"):
                self.started = now
                self.bar.config(maximum=self.duration, value=0)
                self.status.config(
                    text=f"2 / 2　J{self.axis} 正在运动，继续按住。松开即请求停机"
                )
            else:
                self.started = None
                self.button.config(text="停止中   ·   请松开", bg="#536d80")
        if self.started is not None:
            self.bar["value"] = min(self.duration, now - self.started)
        elif self.checking is not None:
            self.bar["value"] = min(5.95, now - self.checking)
        self.root.after(10, self.tick)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("reference", type=Path)
    p.add_argument("baseline", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    if args.output.exists():
        p.error("本轮已使用，请核对上次结果")
    root = tk.Tk()
    Panel(root, strict_loads(args.reference.read_text()), args.baseline, args.output)
    root.mainloop()
