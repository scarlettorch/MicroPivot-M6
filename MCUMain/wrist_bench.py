"""Local jog-v7 J6 round trip from a measured pose, one press per trial."""

import argparse
from contextlib import closing
from pathlib import Path
import queue
import tkinter as tk
from tkinter import ttk

import numpy as np

import jog
import j6_cable
from approach import Check, STAGE, STATION
from bench_probe import check_pose, probe
from j5_panel import HeldUSB, Hold, Panel
from twin_workspace import strict_loads


def amplitude(level):
    jog.require(
        type(level) is int and level in (1, 2), "仅支持 J6 负向 0.5° 或 1° 往返"
    )
    return jog.DEGREES[level]


class WristUSB(HeldUSB):
    axis = 6

    def __init__(self, usb, held, notify, *, level=1, cable_test=False):
        amplitude(level)
        jog.require(not cable_test or level == 2, "J6 线束检查仅允许负向 1° 往返")
        super().__init__(usb, held, notify)
        self.prepare = "cable-test" if cable_test else f"prepare 6 - {level}"


def preflight(usb, reference, model, *, level=1, cable_test=False):
    """No preparation or enable. Recheck the six axes and the wrist corridor."""
    q = check_pose(reference, np.asarray(reference["q_deg"]))
    distance = amplitude(level) + 0.65
    report = jog.inspect(usb)
    info = report["info"]
    if cable_test:
        bounds = j6_cable.check_board(info)
        jog.require(
            level == 2
            and info["phase"] == "idle"
            and info.get("j6_check") is True
            and info.get("cancelled") is False
            and info.get("drive_trace") is True
            and abs(q[5] - sum(bounds) / 2) <= 0.25,
            "J6 专用固件或起点不匹配",
        )
    else:
        jog.require("j6_check" not in info, "请使用 J6 线束检查模式")
    jog.require(
        (
            info["phase"] == "idle"
            and info.get("seq") == 0
            or info["phase"] == "done"
            and reference.get("phase") == "done"
            and info.get("disabled") is True
            and info.get("axis") == 6
            and info.get("reason") == "complete"
            and info.get("failed_axis") == 0
            and info.get("advance") is False
        )
        and info["zone_revision"] == STATION
        and info["firmware"] == jog.FIRMWARE
        and info.get("paired_xout") is True,
        "主控未处于空闲状态，或工位版本不匹配",
    )
    for axis, ref in zip(report["axes"], q, strict=True):
        jog.require(
            axis["drive_state"] == 0
            and axis["mapping_ok"] is True
            and axis["timeout_ticks"] == 2000
            and axis["mode_id"] == 1
            and abs(axis["speed_rad_s"]) <= 0.05
            and abs(axis["q_deg"] - ref) < 0.1,
            f"J{axis['id']} 位置或驱动状态变化，请重新核对起点",
        )
    jog.require(q[5] - distance > STAGE[5], "当前角度不适合负向测试")
    for delta in (-distance, 0.65):
        end = q.copy()
        end[5] += delta
        if cable_test:
            j6_cable.check(end[5], bounds=bounds)
        model.path(q, end)
    return report["axes"][5]["q_deg"]


def run_once(reference, output, held, notify, model, *, level=1, cable_test=False):
    output.mkdir(exist_ok=False)
    usb = jog.USB(jog.DEVICE)
    with closing(usb.port):
        preflight(usb, reference, model, level=level, cable_test=cable_test)
        gate = WristUSB(usb, held, notify, level=level, cable_test=cable_test)
        try:
            result = probe(
                gate,
                reference,
                output,
                level=level,
                sign=-1,
                model=model,
                cable_test=cable_test,
            )
        except Exception as exc:
            if not gate.started:
                return False, f"未启动。{str(exc)[:105]}"
            if isinstance(exc, (OSError, TimeoutError)) or not usb.port.is_open:
                return False, "通信异常，未确认失能。请立即用电源开关停机。"
            try:
                end = jog.inspect(usb)
            except Exception:
                return False, "未确认六轴失能。请立即用电源开关停机。"
            info = end["info"]
            detail = (
                jog.stop_description(info) if info["phase"] == "fault" else str(exc)
            )
            return False, f"六轴回报失能。{detail[:100]}"
    return bool(result["disabled"] and result["returned_within_0_15_deg"]), (
        f"六轴已失能。J6 输出位移 {result['out_deg']:+.3f}°，"
        f"回程停稳后偏移 {result['delta_deg'][5]:+.3f}°。"
    )


class WristPanel(Panel):
    axis = 6

    def __init__(self, root, reference, output, *, level=1, cable_test=False):
        self.root, self.reference, self.output = root, reference, output
        self.model = Check()
        self.hold = Hold()
        self.messages = queue.Queue()
        self.checking = self.started = self.down = None
        self.running = self.used = self.start_ok = False
        self.level = level
        self.cable_test = cable_test
        distance = amplitude(level)
        self.duration = jog.duration_ms(6, level) / 1000
        root.title("MicroPivot M6  ·  J6 实机往返")
        root.configure(bg="#eaf1f3")
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.resizable(False, False)
        body = tk.Frame(root, bg="white", padx=28, pady=22)
        body.pack(padx=16, pady=16)

        def label(text, size=11, color="#1a3850", weight="normal"):
            w = tk.Label(
                body,
                text=text,
                fg=color,
                bg="white",
                anchor="w",
                font=("Noto Sans CJK SC", size, weight),
                justify="left",
                wraplength=690,
            )
            w.pack(fill="x", pady=5)
            return w

        label("MicroPivot M6   /   实机单轴调试", 11, "#146c61", "bold")
        label(f"J6 朝复位方向转 {distance:g}° 后返回", 18, weight="bold")
        q = reference["q_deg"][5]
        label(
            f"{q:.2f}°    →    {q - distance:.2f}°    →    {q:.2f}°       ·       动作 {self.duration:.2f} 秒"
        )
        label("仅使能 J6。J1 至 J5 保持失能。一次按住只执行一轮。")
        if cable_test:
            lo, hi = j6_cable.snapshot_bounds(reference)
            label(
                f"主控 J6 限位 {lo:.2f}° 至 {hi:.2f}°    ·    规划预留 {j6_cable.MARGIN:g}°    ·    不自动重试"
            )
        label(
            "先确认空载、机构已停稳、线束有余量。人和物品离开活动范围，电源开关在手边。",
            11,
            "#954316",
            "bold",
        )
        label(
            f"按住约 {round(self.duration + 7)} 秒，先检测起点。提示可以松开后再松手。\n松开、移出按钮、窗口失焦或按 Esc 会请求停止。"
        )
        self.button = tk.Label(
            body,
            text="正在读取",
            font=("Noto Sans CJK SC", 14, "bold"),
            bg="#536d80",
            fg="white",
            pady=18,
            takefocus=True,
        )
        self.button.pack(fill="x", pady=12)
        self.status = label("仅读取六轴状态", 11, "#154866", "bold")
        self.bar = ttk.Progressbar(body, maximum=self.duration, length=680)
        self.bar.pack(fill="x", pady=9)
        self.refresh = ttk.Button(body, text="重新读取失能位置", command=self.preview)
        self.refresh.pack(anchor="w")
        self.bind_hold()

    def preview(self):
        if self.used or self.down is not None:
            return
        self.start_ok = False
        try:
            jog.require(not self.output.exists(), "本轮已结束")
            usb = jog.USB(jog.DEVICE)
            with closing(usb.port):
                angle = preflight(
                    usb,
                    self.reference,
                    self.model,
                    level=self.level,
                    cable_test=self.cable_test,
                )
            text = f"J6 实测 {angle:.2f}°   ·   六轴失能   ·   驱动通信超时 100 ms"
            self.start_ok = True
        except Exception as exc:
            text = f"未启动。{str(exc)[:120]}"
        self.button.config(
            text="按住执行 J6 往返   ·   松开停止" if self.start_ok else "已锁定",
            bg="#116b61" if self.start_ok else "#536d80",
            cursor="hand2" if self.start_ok else "arrow",
        )
        self.status.config(text=text, fg="#12685d" if self.start_ok else "#92410d")

    def worker(self):
        try:
            result = run_once(
                self.reference,
                self.output,
                self.hold.check,
                lambda msg: self.messages.put((None, msg)),
                self.model,
                level=self.level,
                cable_test=self.cable_test,
            )
        except Exception as exc:
            result = False, f"本轮中止。{str(exc)[:110]}"
        print(result, flush=True)
        self.messages.put(result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--level", type=int, choices=(1, 2), default=1)
    parser.add_argument(
        "--cable-test", action="store_true", help="专用 J6 线束检查固件，仅限 --level 2"
    )
    args = parser.parse_args()
    if args.cable_test and args.level != 2:
        parser.error("线束检查需要 --level 2")
    ref = strict_loads(args.reference.read_text())
    check_pose(ref, np.asarray(ref["q_deg"]))
    root = tk.Tk()
    WristPanel(root, ref, args.output, level=args.level, cable_test=args.cable_test)
    root.mainloop()
