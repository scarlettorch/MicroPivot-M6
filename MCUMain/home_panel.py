"""Attended staged return from the post-sweep pose, one powered axis at a time."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import queue
import tkinter as tk
from tkinter import ttk

import numpy as np

from approach import Check, STAGE, STATION, on_path, read_pair
from bench_feedback import capture, validate_snapshot
from bench_probe import entry_limits_match
from j5_panel import HeldUSB, Hold, Panel, clock
import jog
from jog import require
from twin_workspace import strict_loads

ORIGIN = np.array([-92.8961, 34.25442, 47.92479, 2.26072, 0.93646, -92.31828])
RESUME = np.array([-92.88025, 36.24658, 48.98067, 2.25896, 2.72780, -92.31992])
OFFSETS = np.array(
    [-0.14013, 0.81868, 0.34771, 0.27549, jog.J5_ENTRY_OFFSET_DEG, 0.95096]
)
TOL = 0.65
MAX_LEGS = 80


class HomeUSB(HeldUSB):
    """The relaxed UI refresh interval applies only during a confirmed OFF trace."""

    def __init__(self, usb, hold, notify, step):
        super().__init__(usb, hold.check, notify, home_step=step)
        self.hold = hold

    def begin_archive(self):
        require(self.started and self.stopped, "尚未结束当前段")
        self.hold.saving_disabled_trace(True)


def entry_issues(q):
    """Explain the staged profile's angle checks without preparing a move."""
    q = np.asarray(q, dtype=float)
    require(q.shape == (6,) and np.isfinite(q).all(), "六轴角度无效")
    remaining = STAGE - q
    issues = []
    for j in (0, 5):
        if abs(remaining[j]) > TOL:
            issues.append(f"J{j + 1} 固定轴距目标 {remaining[j]:+.2f}°")
    for j in range(1, 5):
        if remaining[j] < -TOL:
            issues.append(f"J{j + 1} 需反向 {abs(remaining[j]):.2f}°")
        elif q[j] < ORIGIN[j] - TOL:
            issues.append(f"J{j + 1} 低于起点 {ORIGIN[j] - q[j]:.2f}°")
    if not issues and not on_path(q, ORIGIN):
        issues.append("当前姿态超出分段复位路径")
    return issues


def choose(q):
    """Stay in the approach corridor and never command past the staging pose."""
    q = np.asarray(q, dtype=float)
    issues = entry_issues(q)
    require(not issues, "，".join(issues))
    remaining = STAGE - q
    if max(abs(remaining)) <= TOL:
        return None
    if max(abs(q - ORIGIN)) < 0.12:
        return 2, 3
    fraction = (q - ORIGIN) / (STAGE - ORIGIN)
    candidates = []
    for j in range(1, 5):
        if remaining[j] <= TOL:
            continue
        for level in range(jog.HOME_LEVELS[j], 0, -1):
            end = q.copy()
            end[j] += jog.DEGREES[level]
            f = (end[2] - ORIGIN[2]) / (STAGE[2] - ORIGIN[2])
            error = abs(end - ORIGIN - f * (STAGE - ORIGIN))
            if (
                STAGE[j] - end[j] >= 0.06
                and max(error[1], error[4]) < 3.8
                and error[3] < 1.85
            ):
                candidates.append((fraction[j], j + 1, level))
                break
    require(candidates, "剩余距离内没有合适的复位段")
    _, axis, level = min(candidates)
    return axis, level


def destination(q, step):
    axis, level = step
    jog.home_duration(axis, level)
    end = np.array(q, dtype=float)
    end[axis - 1] += jog.DEGREES[level]
    return end


def preview_plan(q, model):
    """Nominal path only. Live steps are always replanned from fresh angles."""
    q = np.array(q, dtype=float)
    steps = []
    clearance = model.path(q, STAGE)
    for _ in range(MAX_LEGS):
        step = choose(q)
        if step is None:
            return steps, q, clearance
        end = destination(q, step)
        clearance = min(clearance, model.path(q, end))
        steps.append(step)
        q = end
    raise RuntimeError("复位段数超限")


def controller_ok(info):
    require(
        info.get("firmware") == jog.FIRMWARE
        and info.get("zone_revision") == STATION
        and entry_limits_match(info, 6)
        and info.get("drive_trace") is True
        and (
            (
                info["phase"] == "idle"
                and info.get("home_steps") is True
                and info.get("wrist_confirm") is True
                and info["seq"] == 0
            )
            or (
                info["phase"] == "done"
                and info.get("disabled") is True
                and info.get("home_leg") is True
                and info.get("entry_active") is True
                and info.get("reason") == "complete"
                and info.get("failed_axis") == 0
            )
        ),
        "主控状态、复位固件或工位不匹配",
    )


def measured(usb, expected):
    info = jog.ask(usb, "info")
    controller_ok(info)
    q, pm = read_pair(usb)
    require(max(abs(q - np.asarray(expected))) < 0.12, "失能位置发生变化")
    gap = abs(q - pm - OFFSETS)
    require(max(gap) <= jog.J5_ENTRY_LIMIT_DEG, f"J{gap.argmax() + 1} 跨段偏差超限")
    choose(q)
    return q, pm, info


def ready(usb, reference, model):
    validate_snapshot(reference)
    require(
        reference["revision"] == STATION and reference["phase"] in ("idle", "done"),
        "起点记录无效",
    )
    q, _, info = measured(usb, reference["q_deg"])
    require(info["phase"] == reference["phase"], "主控状态已改变")
    if info["phase"] == "idle":
        require(
            any(max(abs(q - p)) < 0.12 for p in (ORIGIN, RESUME)),
            "起点与实测复位路径不匹配",
        )
    steps, end, clearance = preview_plan(q, model)
    return q, steps, end, clearance, info


def validate_leg(before, settled, step, row):
    axis, level = step
    idx = axis - 1
    r = row["result"]
    controller_ok(r)
    require(
        row["complete"]
        and row["moved"]
        and r["axis"] == axis
        and r["cycles"] * 8 == jog.home_duration(*step)
        and r["trace_count"] == r["cycles"]
        and row.get("encoder_log")
        and r["entry_peak_deg"] <= jog.J5_ENTRY_LIMIT_DEG
        and r["max_lag_deg"] <= jog.J5_SWEEP_TRACK_DEG,
        "本段未完整通过",
    )
    q, pm = before
    end, final_pm = settled
    for travel in (end - q, final_pm - pm):
        require(
            np.isfinite(travel).all() and max(abs(np.delete(travel, idx))) <= 0.18,
            "非运动轴出现位移",
        )
        require(
            travel[idx] > 0.06 and abs(travel[idx] - jog.DEGREES[level]) <= TOL,
            f"J{axis} 停稳后位移 {travel[idx]:+.3f}° 超出本段容差",
        )
    require(max(abs(end - row["after"]["q_deg"])) < 0.12, "失能后位置变化")
    choose(end)


def write_record(path, row):
    with path.open("x") as file:
        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=file)


def capture_still(usb, output, name):
    with (output / f"{name}.jsonl").open("x") as log:
        snap = capture(usb, 3, log)
    write_record(output / f"{name}.json", snap)
    return snap


def run_steps(usb, reference, output, hold, notify, model, initial_info, count=0):
    """A fresh press is needed after any pause. No recovery from a fault here."""
    require(hold.check(), "操作已取消")
    start = capture_still(usb, output, "before")
    require(max(abs(np.array(start["q_deg"]) - reference["q_deg"])) < 0.1, "起点变化")
    q, steps, _, margin, info = ready(usb, start, model)
    require(info == initial_info, "上次核对后主控状态有变化")
    print("预检", len(steps), "段，最小模型间隙", margin, "mm", flush=True)
    while count < MAX_LEGS:
        q, pm, current = measured(usb, q)
        require(info == current, "主控状态变化")
        step = choose(q)
        if step is None or not hold.check():
            final = capture_still(usb, output, "after")
            end, _, last = measured(usb, final["q_deg"])
            require(last == info and max(abs(end - q)) < 0.12, "停稳复测发生变化")
            model.path(q, end)
            complete = all(choose(v) is None for v in (q, final["q_deg"], end))
            if not complete:
                require(
                    not hold.check()
                    and (
                        hold.reason == "鼠标左键已松开"
                        or (
                            isinstance(hold.reason, str)
                            and hold.reason.startswith("界面刷新超时")
                        )
                    ),
                    "复位暂停，需复核",
                )
            return complete, final, count, info
        axis, level = step
        end = destination(q, step)
        clearance = model.path(q, end)
        count += 1
        prefix = f"第 {count} 段  ·  J{axis} {q[axis - 1]:.2f}° → {end[axis - 1]:.2f}°"
        print(prefix, "间隙", round(clearance, 2), "mm", flush=True)
        notify(prefix + "，请继续按住", q)
        gate = HomeUSB(
            usb,
            hold,
            lambda text: notify(prefix + "　" + text, q),
            step,
        )
        try:
            row = jog.trial(
                gate,
                axis,
                1,
                level,
                previous=q,
                advance=True,
                glide=True,
                home_leg=True,
            )
        finally:
            hold.saving_disabled_trace(False)
        write_record(output / f"leg-{count:02d}.json", row)
        info = row["result"]
        print(
            "段结果",
            info["reason"],
            "输出",
            info["last_deg"],
            "电机",
            info["pm_deg"],
            "跟随",
            info["max_lag_deg"],
            "力矩",
            info["peak_nm"],
            "失能",
            info["disabled"],
            flush=True,
        )
        require(row["complete"] and row["moved"], jog.stop_description(info))
        after, post_motor, last = measured(usb, row["after"]["q_deg"])
        require(info == last, "复测时主控状态变化")
        validate_leg((q, pm), (after, post_motor), step, row)
        model.path(q, after)
        q = after
        write_record(
            output / f"settled-{count:02d}.json",
            dict(q_deg=q.tolist(), pm_deg=post_motor.tolist()),
        )
        notify(f"第 {count} 段完成，六轴已失能。正在复查下一段", q)
    raise RuntimeError("本轮已达到分段上限")


def stop_message(state, detail):
    """Drive OFF alone cannot establish that the wrist has stopped moving."""
    info = state["info"]
    moving = [f"J{a['id']}" for a in state["axes"] if abs(a["speed_rad_s"]) > 0.05]
    if moving:
        return (
            "六轴已失能，"
            + "、".join(moving)
            + " 仍有速度反馈。请远离活动范围，使用独立电源开关停机"
        )
    if (
        info["phase"] == "fault"
        and info.get("failed_axis")
        and info["failed_axis"] != info["axis"]
    ):
        return f"J{info['axis']} 运行时失能的 J{info['failed_axis']} 异常，{detail}。请远离活动范围，核对断力保持"
    return "六轴已失能，本轮停止。" + detail


def angles(q):
    return "    ".join(f"J{i} {x:.2f}°" for i, x in enumerate(q, 1))


class HomePanel(Panel):
    def __init__(self, root, reference, output):
        self.root, self.reference, self.output = root, reference, output
        self.model = Check()
        self.messages = queue.Queue()
        self.hold = Hold()
        self.count = 0
        self.start_ok = self.used = self.running = False
        self.checking = self.down = None
        root.title("MicroPivot M6  ·  分段复位")
        root.configure(bg="#edf3f6")
        root.resizable(False, False)
        root.protocol("WM_DELETE_WINDOW", self.close)
        body = tk.Frame(root, bg="white", padx=26, pady=20)
        body.pack(padx=14, pady=14)

        def label(text, size=11, fg="#18384a", bold=False, height=1):
            widget = tk.Label(
                body,
                text=text,
                font=("sans", size, "bold" if bold else "normal"),
                anchor="w",
                justify="left",
                bg="white",
                fg=fg,
                wraplength=840,
                height=height,
            )
            widget.pack(fill="x", pady=5)
            return widget

        label("MicroPivot M6    /    实机调试", 10, "#12685d", True)
        label("分段复位    ·    每次使能一个关节", 18, bold=True)
        label("目标    " + angles(STAGE), 11, bold=True)
        self.pose = label("当前    " + angles(reference["q_deg"]))
        label("J1 和 J6 保持失能。J2 至 J5 按实测位置交替前进，J3 暂停在约 117°。")
        label(
            "确认空载、线束无干涉、人员离开活动范围，电源开关在手边。",
            11,
            "#92410d",
            True,
        )
        label(
            "按住连续执行。段间会停顿并保存数据，继续按住将启动下一段。\n运动时松开、移出按钮、失焦或按 Esc 均请求停机。",
            11,
            height=2,
        )
        self.button = tk.Label(
            body,
            text="等待核对起点",
            font=("sans", 14, "bold"),
            bg="#536d80",
            fg="white",
            pady=18,
            cursor="arrow",
            takefocus=True,
        )
        self.button.pack(fill="x", pady=10)
        self.status = label("正在核对六轴状态", 11, "#174d79", True, height=2)
        self.refresh = ttk.Button(body, text="重新读取失能位置", command=self.preview)
        self.refresh.pack(anchor="w", pady=4)
        self.bar = ttk.Progressbar(body, maximum=100, length=850)
        self.bar.pack(fill="x", pady=6)
        label(
            "进度按停稳后的实测角度计算    ·    阶段容差 ±0.65°    ·    保存的 J3 复位角仍为 120°",
            10,
            "#536d80",
        )
        self.bind_hold()

    def start_check(self):
        self.status.config(text="正在复查静止状态、禁入区和起点，请继续按住")

    def show_q(self, q):
        self.pose.config(text="当前    " + angles(q))
        self.bar.config(
            maximum=100,
            value=100
            * np.clip(
                1
                - np.sum(np.maximum(0, abs(STAGE[1:5] - q[1:5]) - TOL))
                / np.sum(abs(STAGE[1:5] - ORIGIN[1:5]) - TOL),
                0,
                1,
            ),
        )

    def preview(self):
        if self.used or self.down is not None:
            return
        self.start_ok = False
        try:
            usb = jog.USB(jog.DEVICE)
            with closing(usb.port):
                # The previous result may belong to a wrist diagnostic. Show
                # measured geometry even when the sequencer cannot resume it.
                state = jog.inspect(usb)
                current = np.array([a["q_deg"] for a in state["axes"]])
                self.show_q(current)
                if state["info"]["phase"] == "fault":
                    raise RuntimeError(
                        stop_message(state, jog.stop_description(state["info"]))
                    )
                issues = entry_issues(current)
                require(not issues, "，".join(issues))
                q, steps, _, _, self.info = ready(usb, self.reference, self.model)
            self.show_q(q)
            self.start_ok = bool(steps)
            if steps:
                a, k = steps[0]
                msg = f"六轴已失能，预计剩余 {len(steps)} 段，下一段 J{a} +{jog.DEGREES[k]:g}°。按住后先检查静止状态"
            else:
                msg = "已在阶段复位容差内，无需启动"
        except Exception as exc:
            msg = "启动锁定，" + str(exc)[:100]
        self.status.config(text=msg, fg="#12685d" if self.start_ok else "#92410d")
        self.button.config(
            text="按住分段复位   ·   松开停止" if self.start_ok else "已锁定",
            bg="#12685d" if self.start_ok else "#536d80",
            cursor="hand2" if self.start_ok else "arrow",
        )
        print(msg, flush=True)

    def worker(self):
        usb = None
        try:
            directory = self.output / f"from-{self.count:02d}"
            directory.mkdir(parents=True, exist_ok=False)
            usb = jog.USB(jog.DEVICE)
            complete, final, count, info = run_steps(
                usb,
                self.reference,
                directory,
                self.hold,
                lambda text, q: self.messages.put(("update", text, q)),
                self.model,
                self.info,
                self.count,
            )
            kind = "done" if complete else "paused"
            msg = (
                f"已完成 {count} 段，达到阶段复位目标，六轴已失能，可以松开"
                if complete
                else f"已完成 {count} 段，六轴已失能。再次按住可继续复位"
            )
            data = (final, count, info)
        except Exception as exc:
            kind, data = "error", None
            print("异常", repr(exc), self.hold.reason, flush=True)
            try:
                state = jog.inspect(usb)
                info = state["info"]
                reason = (
                    f"J{info['failed_axis'] or info['axis']}  "
                    + jog.stop_description(info)
                    if info["phase"] == "fault"
                    else str(exc)[:95]
                )
                msg = stop_message(state, reason)
                if self.hold.reason:
                    msg += f"（{self.hold.reason}）"
                print(json.dumps(state), flush=True)
            except Exception:
                msg = "无法确认失能，请立即使用独立电源开关停机"
        finally:
            if usb is not None:
                usb.port.close()
        print(msg, flush=True)
        self.messages.put((kind, msg, data))

    def tick(self):
        self.poll_hold(clock())
        while not self.messages.empty():
            kind, msg, data = self.messages.get_nowait()
            self.checking = None
            self.status.config(text=msg, fg="#a13713" if kind == "error" else "#174d79")
            if kind == "update":
                self.show_q(data)
                continue
            self.running = False
            self.down = None
            if data is not None:
                self.reference, self.count, self.info = data
                self.show_q(np.array(self.reference["q_deg"]))
            if kind == "paused" and self.count > 0:
                self.hold = Hold()
                self.used = False
                self.refresh.config(state="normal")
                self.button.config(text="按住继续分段复位   ·   松开停止", bg="#12685d")
            else:
                self.button.config(
                    text="本次操作结束，关闭窗口退出", bg="#536d80", cursor="arrow"
                )
                return
        self.root.after(10, self.tick)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("本轮已有记录，请核对上次结果")
    root = tk.Tk()
    HomePanel(root, strict_loads(args.reference.read_text()), args.output)
    root.mainloop()
