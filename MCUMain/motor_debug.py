"""Tk debug window for six-axis status and guarded joint moves."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from threading import Event
from pathlib import Path
import tkinter as tk
from tkinter import ttk

import numpy as np

import desk_run
from jog import require

try:
    import mujoco as mj
    from PIL import Image, ImageTk
except ImportError:  # The status controls remain usable without the renderer.
    mj = None
    Image = ImageTk = None


MAX_DEBUG_STEP_DEG = 20.0
DEFAULT_MOVE_MS = 8000


def relative_debug_target(current, axis, delta, *, max_step=MAX_DEBUG_STEP_DEG, limits=None):
    """Create an absolute target for one relative joint move.

    The controller protocol accepts absolute MOVEJ targets.  This helper keeps
    the other five joints at the freshly sampled feedback angle, which makes a
    single-joint test explicit and avoids reusing an old GUI target.
    """
    current = np.asarray(current, dtype=float)
    require(current.shape == (6,) and np.isfinite(current).all(), "当前角度无效")
    require(type(axis) is int and 0 <= axis < 6, "关节编号无效")
    require(np.isfinite(delta), "角度增量无效")
    target = current.copy()
    target[axis] += float(delta)
    return validate_debug_target(current, target, max_step=max_step, limits=limits)


def validate_debug_target(current, target, *, max_step=MAX_DEBUG_STEP_DEG, limits=None):
    """Validate one explicit joint target using the same desk checks as runs."""
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    require(current.shape == (6,) and target.shape == (6,), "需要六个关节角")
    require(
        np.isfinite(current).all() and np.isfinite(target).all(), "角度必须是有限数"
    )
    require(
        max(abs(target - current)) <= max_step + 1e-6,
        f"单次点动每轴最多 {max_step:g}°，请分段输入",
    )
    try:
        desk_run.DeskCheck(limits).path(current, target)
    except (ValueError, RuntimeError, KeyError) as exc:
        raise ValueError(str(exc)[:160]) from exc
    return target.tolist()


def split_debug_path(current, target, *, max_step=MAX_DEBUG_STEP_DEG, limits=None):
    """Split a long debug move into checked waypoints."""
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    require(current.shape == (6,) and target.shape == (6,), "需要六个关节角")
    steps = max(1, int(np.ceil(np.max(np.abs(target - current)) / max_step)))
    waypoints = []
    previous = current.copy()
    for index in range(1, steps + 1):
        waypoint = current + (target - current) * (index / steps)
        waypoints.append(validate_debug_target(previous, waypoint, max_step=max_step, limits=limits))
        previous = waypoint
    return waypoints


class MotorDebugPanel:
    """A read-only status table plus explicit guarded joint target controls."""

    def __init__(self, parent):
        self.parent = parent
        self.window = tk.Toplevel(parent)
        self.window.title("MicroPivot M6 / 六轴电机调试")
        self.window.geometry("1280x900")
        self.window.minsize(1100, 760)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.busy = False
        self.cancel = Event()
        self.moving = False
        self._closed = False
        self._target_initialized = False
        self._rows = []
        self._sim_model = self._sim_data = self._sim_renderer = None
        self._sim_frame = None
        self._build()
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.refresh()
        self.window.after(700, self._poll)

    def _poll(self):
        """Keep the feedback columns current while the panel is idle."""
        if self._closed:
            return
        if not self.busy:
            self.refresh()
        self.window.after(700, self._poll)

    def _build(self):
        top = ttk.Frame(self.window, padding=12)
        top.pack(fill="both", expand=True)
        ttk.Label(
            top,
            text="六轴状态与关节点动",
            font=("Noto Sans CJK SC", 14, "bold"),
        ).pack(anchor="w")
        ttk.Label(
            top,
            text="状态读取不会使能电机。点动使用当前位置复查、关节限位检查和工作区路径检查。",
        ).pack(anchor="w", pady=(2, 8))

        table = ttk.Frame(top)
        table.pack(fill="x")
        headings = ("关节", "当前位置 °", "目标 °", "速度 rad/s", "力矩 Nm", "驱动状态", "单轴增量 °", "操作")
        widths = (9, 15, 15, 14, 12, 12, 13, 12)
        for col, title in enumerate(headings):
            ttk.Label(table, text=title, width=widths[col]).grid(
                row=0, column=col, padx=3, pady=3, sticky="w"
            )
        self.deltas = []
        self.axis_buttons = []
        for axis in range(6):
            values = [tk.StringVar(value="—") for _ in range(5)]
            ttk.Label(table, text=f"J{axis + 1}", width=9).grid(
                row=axis + 1, column=0, padx=3, sticky="w"
            )
            for col, value in enumerate(values, 1):
                ttk.Label(
                    table, textvariable=value, width=(15, 15, 14, 12, 12)[col - 1]
                ).grid(row=axis + 1, column=col, padx=3, sticky="w")
            delta = tk.StringVar(value="1.000")
            ttk.Entry(table, textvariable=delta, width=13).grid(
                row=axis + 1, column=6, padx=3, sticky="w"
            )
            button = ttk.Button(
                table, text="点动", width=10,
                command=lambda index=axis: self.move_relative(index),
            )
            button.grid(row=axis + 1, column=7, padx=3, sticky="w")
            self.deltas.append(delta)
            self.axis_buttons.append(button)
            self._rows.append(values)

        actions = ttk.Frame(top)
        actions.pack(fill="x", pady=(12, 6))
        self.refresh_btn = ttk.Button(actions, text="读取状态", command=self.refresh)
        self.refresh_btn.pack(side="left")
        self.home_btn = ttk.Button(actions, text="回到复位", command=self.home)
        self.home_btn.pack(side="left", padx=6)
        ttk.Button(actions, text="停止当前任务", command=self.stop).pack(side="left")
        self.release_btn = ttk.Button(actions, text="释放保持", command=self.release)
        self.release_btn.pack(side="left", padx=6)
        self.load_home_btn = ttk.Button(actions, text="加载复位角", command=self.load_home)
        self.load_home_btn.pack(side="left", padx=6)
        self.save_home_btn = ttk.Button(actions, text="保存当前为复位", command=self.save_home)
        self.save_home_btn.pack(side="left", padx=6)

        entry_frame = ttk.LabelFrame(top, text="六轴绝对目标角度 °", padding=8)
        entry_frame.pack(fill="x", pady=(3, 6))
        self.targets = [tk.StringVar(value="0.000") for _ in range(6)]
        for axis, value in enumerate(self.targets):
            ttk.Label(entry_frame, text=f"J{axis + 1}").grid(
                row=0, column=axis, padx=(0, 3), sticky="w"
            )
            ttk.Entry(entry_frame, textvariable=value, width=10).grid(
                row=1, column=axis, padx=(0, 5), sticky="ew"
            )
            entry_frame.columnconfigure(axis, weight=1)
        self.move_ms = tk.StringVar(value=str(DEFAULT_MOVE_MS))
        ttk.Label(entry_frame, text="时长 ms").grid(
            row=0, column=6, padx=(4, 3), sticky="w"
        )
        ttk.Entry(entry_frame, textvariable=self.move_ms, width=10).grid(
            row=1, column=6, padx=(4, 0), sticky="ew"
        )
        self.move_btn = ttk.Button(
            entry_frame, text="发送关节点动", command=self.move_target
        )
        self.move_btn.grid(row=1, column=7, padx=(8, 0), sticky="ew")

        config_frame = ttk.LabelFrame(top, text="MCU Flash 持久化配置", padding=8)
        config_frame.pack(fill="x", pady=(3, 6))
        ttk.Label(config_frame, text="关节").grid(row=0, column=0, padx=4)
        ttk.Label(config_frame, text="限位最小 °").grid(row=0, column=1, padx=4)
        ttk.Label(config_frame, text="限位最大 °").grid(row=0, column=2, padx=4)
        ttk.Label(config_frame, text="状态").grid(row=0, column=3, padx=4)
        self.limit_mins, self.limit_maxs, self.limit_notes, self.limit_buttons = [], [], [], []
        for axis in range(6):
            ttk.Label(config_frame, text=f"J{axis + 1}").grid(row=axis + 1, column=0, padx=4, sticky="w")
            low, high = tk.StringVar(), tk.StringVar()
            ttk.Entry(config_frame, textvariable=low, width=12).grid(row=axis + 1, column=1, padx=4)
            ttk.Entry(config_frame, textvariable=high, width=12).grid(row=axis + 1, column=2, padx=4)
            note = tk.StringVar(value="未读取")
            ttk.Label(config_frame, textvariable=note, width=16).grid(row=axis + 1, column=3, padx=4)
            button = ttk.Button(config_frame, text="写入限位", command=lambda i=axis: self.save_limit(i))
            button.grid(row=axis + 1, column=4, padx=4)
            self.limit_mins.append(low)
            self.limit_maxs.append(high)
            self.limit_notes.append(note)
            self.limit_buttons.append(button)
        self.read_config_btn = ttk.Button(config_frame, text="读取 MCU 配置", command=self.refresh)
        self.read_config_btn.grid(row=1, column=5, padx=8, sticky="w")
        self.save_mcu_home_btn = ttk.Button(
            config_frame, text="保存当前角度为 MCU 复位角", command=self.save_home
        )
        self.save_mcu_home_btn.grid(row=2, column=5, padx=8, sticky="w")

        sim_frame = ttk.LabelFrame(top, text="实时三维模拟（跟随 MCU 反馈角度）", padding=6)
        sim_frame.pack(fill="both", expand=True, pady=(3, 0))
        self.sim_image = ttk.Label(sim_frame, text="等待角度反馈…", anchor="center")
        self.sim_image.pack(fill="both", expand=True)
        self._init_sim()

        self.note = ttk.Label(
            top, text="正在读取主控…", foreground="#086e73", wraplength=730
        )
        self.note.pack(fill="x", pady=(8, 0))

    def _set_busy(self, busy):
        self.busy = busy
        state = "disabled" if busy else "normal"
        for button in (
            self.refresh_btn,
            self.move_btn,
            self.release_btn,
            self.home_btn,
            self.load_home_btn,
            self.save_home_btn,
            *self.axis_buttons,
            self.read_config_btn,
            self.save_mcu_home_btn,
            *self.limit_buttons,
        ):
            button.configure(state=state)

    def _submit(self, work, done):
        if self.busy:
            return
        self._set_busy(True)
        job = self.pool.submit(work)

        def poll():
            if not job.done():
                self.window.after(100, poll)
                return
            self.moving = False
            self._set_busy(False)
            try:
                done(job.result())
            except (
                OSError,
                TimeoutError,
                ValueError,
                RuntimeError,
                KeyError,
                TypeError,
            ) as exc:
                self.note.configure(text=f"未完成：{str(exc)[:180]}")

        self.window.after(100, poll)

    @staticmethod
    def _connect():
        return desk_run.connect()

    @staticmethod
    def _read(usb):
        status = desk_run.ask(usb, "desk-status")
        if status.get("state") == "running":
            telemetry = desk_run.ask(usb, "desk-telemetry")
            config = usb.get_joint_config() if getattr(usb, "native", False) else None
            return status, telemetry, config
        info = desk_run.ask(usb, "info")
        inspect = desk_run.ask(usb, "inspect") if info.get("state") == "monitor" else {}
        config = usb.get_joint_config() if getattr(usb, "native", False) else None
        return info, inspect, config

    def _init_sim(self):
        if mj is None:
            self.sim_image.configure(text="未安装 mujoco/Pillow，状态调试仍可使用")
            return
        try:
            xml = Path(__file__).resolve().parent / "model" / "m6.xml"
            self._sim_model = mj.MjModel.from_xml_path(str(xml))
            self._sim_data = mj.MjData(self._sim_model)
            self._sim_renderer = mj.Renderer(self._sim_model, height=390, width=520)
        except Exception as exc:
            self.sim_image.configure(text=f"三维模拟初始化失败：{exc}")
            self._sim_model = self._sim_data = self._sim_renderer = None

    def _render_sim(self, q):
        if self._sim_renderer is None or len(q) != 6:
            return
        try:
            self._sim_data.qpos[:6] = np.radians(np.asarray(q, dtype=float))
            mj.mj_forward(self._sim_model, self._sim_data)
            self._sim_renderer.update_scene(self._sim_data, camera="overview")
            image = ImageTk.PhotoImage(Image.fromarray(self._sim_renderer.render()))
            self._sim_frame = image
            self.sim_image.configure(image=image, text="")
        except Exception as exc:
            self.sim_image.configure(text=f"三维模拟更新失败：{exc}")

    def refresh(self):
        def read():
            usb = self._connect()
            try:
                return self._read(usb)
            finally:
                usb.port.close()

        def done(result):
            status, telemetry, config = result
            q = telemetry.get("q_deg", status.get("q_deg", []))
            target = telemetry.get("target_deg") or q
            velocity = telemetry.get(
                "velocity_rad_s", telemetry.get("speed_rad_s", [0] * 6)
            )
            effort = telemetry.get("effort_nm", [0] * 6)
            reply = telemetry.get("reply_state", [0] * 6)
            for axis, row in enumerate(self._rows):
                row[0].set(f"{float(q[axis]):+.3f}")
                row[1].set(f"{float(target[axis]):+.3f}")
                row[2].set(f"{float(velocity[axis]):+.4f}")
                row[3].set(f"{float(effort[axis]):+.3f}")
                row[4].set(str(reply[axis]))
                # Initialize the editable target once.  Later polling must
                # leave user-entered targets untouched while the live table
                # continues to update.
            self._render_sim(q)
            if config:
                limits = config.get("limits_deg", [])
                valid = config.get("limit_valid", [])
                for axis in range(min(6, len(limits))):
                    if len(limits[axis]) == 2:
                        self.limit_mins[axis].set(f"{float(limits[axis][0]):.3f}")
                        self.limit_maxs[axis].set(f"{float(limits[axis][1]):.3f}")
                    self.limit_notes[axis].set("已写入 Flash" if valid[axis] else "模型默认")
            if not self._target_initialized:
                for value, angle in zip(self.targets, target, strict=True):
                    value.set(f"{float(angle):.3f}")
                self._target_initialized = True
            mode = status.get("state", "unknown")
            phase = status.get("phase", "-")
            self.note.configure(
                text=f"主控状态 {mode}  phase={phase}  power={status.get('power', False)}"
            )

        self._submit(read, done)

    def _parse_target(self):
        try:
            target = [float(value.get()) for value in self.targets]
            duration = int(self.move_ms.get())
        except ValueError as exc:
            raise ValueError("目标角度和时长必须是数字") from exc
        require(1000 <= duration <= 120000, "时长应在 1000–120000 ms")
        return target, duration

    def move_target(self):
        if self.busy:
            return
        try:
            target, duration = self._parse_target()
        except (ValueError, RuntimeError) as exc:
            self.note.configure(text=str(exc))
            return
        self.cancel.clear()
        self.moving = True

        def move():
            usb = desk_run.connect(self.cancel)
            try:
                status, telemetry, config = self._read(usb)
                limits = config
                current = telemetry.get("q_deg", status.get("q_deg"))
                waypoints = split_debug_path(current, target, limits=limits)
                duration_each = max(
                    1000,
                    ((duration + len(waypoints) - 1) // len(waypoints) + 19) // 20 * 20,
                )
                if status.get("state") == "running":
                    require(
                        status.get("phase") == 5 and status.get("power"),
                        "当前不在保持状态",
                    )
                    report = None
                    for waypoint in waypoints:
                        report = desk_run.next_target(usb, waypoint, duration_each)
                else:
                    report = desk_run.execute(usb, waypoints[0], duration_each)
                    for waypoint in waypoints[1:]:
                        report = desk_run.next_target(usb, waypoint, duration_each)
                return report
            finally:
                usb.port.close()

        self.note.configure(text="正在发送关节点动，完成后保持目标姿态…")
        self._submit(
            move,
            lambda report: self.note.configure(
                text="关节点动完成，六轴保持中。"
                if report.get("hold") is not False
                else "关节点动完成。"
            ),
        )

    def move_relative(self, axis):
        """Move only one joint by the entered relative angle."""
        if self.busy:
            return
        try:
            delta = float(self.deltas[axis].get())
            duration = int(self.move_ms.get())
            require(1000 <= duration <= 120000, "时长应在 1000–120000 ms")
        except (ValueError, RuntimeError) as exc:
            self.note.configure(text=str(exc))
            return
        self.cancel.clear()
        self.moving = True

        def move():
            usb = desk_run.connect(self.cancel)
            try:
                status, telemetry, config = self._read(usb)
                limits = config
                current = np.asarray(telemetry.get("q_deg", status.get("q_deg")), dtype=float)
                target = relative_debug_target(current, axis, delta, limits=limits)
                waypoints = split_debug_path(current, target, limits=limits)
                duration_each = max(
                    1000, ((duration + len(waypoints) - 1) // len(waypoints) + 19) // 20 * 20
                )
                report = None
                if status.get("state") == "running":
                    require(status.get("phase") == 5 and status.get("power"), "当前不在保持状态")
                    for waypoint in waypoints:
                        report = desk_run.next_target(usb, waypoint, duration_each)
                else:
                    report = desk_run.execute(usb, waypoints[0], duration_each)
                    for waypoint in waypoints[1:]:
                        report = desk_run.next_target(usb, waypoint, duration_each)
                return report
            finally:
                usb.port.close()

        self.note.configure(text=f"正在点动 J{axis + 1} {delta:+.3f}°，完成后保持目标姿态…")
        self._submit(
            move,
            lambda report: self.note.configure(
                text=f"J{axis + 1} 点动完成，六轴保持中。"
                if report.get("hold") is not False else f"J{axis + 1} 点动完成。"
            ),
        )

    def load_home(self):
        angles = None
        try:
            usb = self._connect()
            try:
                if getattr(usb, "native", False):
                    config = usb.get_joint_config()
                    valid = config.get("home_valid", [])
                    if len(valid) == 6 and all(valid):
                        angles = config["home_deg"]
            finally:
                usb.port.close()
        except (OSError, TimeoutError, RuntimeError, ValueError, KeyError):
            angles = None
        if angles is None:
            angles = desk_run.load_home()
            self.note.configure(text="未读到 MCU 复位角，已加载电脑上的复位文件。")
        else:
            self.note.configure(text="已从 MCU Flash 加载复位角。")
        for value, angle in zip(self.targets, angles, strict=True):
            value.set(f"{float(angle):.3f}")

    def home(self):
        self.load_home()
        self.move_target()

    def save_home(self):
        if self.busy:
            return

        def work():
            usb = desk_run.connect()
            try:
                status = usb.state() if getattr(usb, "native", False) else desk_run.ask(usb, "desk-status")
                q = status.get("q_deg")
                require(isinstance(q, list) and len(q) == 6, "当前角度反馈无效")
                if getattr(usb, "native", False):
                    usb.set_home(q)
                else:
                    from desk_save_home import save_home
                    save_home(usb)
                return {"q_deg": q}
            finally:
                usb.port.close()

        self.note.configure(text="正在读取停稳姿态并保存为新的复位角…")
        self._submit(
            work,
            lambda result: self.note.configure(
                text="已保存当前姿态为复位角：" + " ".join(f"{x:.3f}°" for x in result["q_deg"])
            ),
        )

    def save_limit(self, axis):
        if self.busy:
            return
        try:
            minimum = float(self.limit_mins[axis].get())
            maximum = float(self.limit_maxs[axis].get())
            require(minimum < maximum, "限位最小值必须小于最大值")
        except (ValueError, RuntimeError) as exc:
            self.note.configure(text=str(exc))
            return

        def work():
            usb = self._connect()
            try:
                require(getattr(usb, "native", False), "当前固件未提供 MCU Flash 配置协议")
                return usb.set_joint_limit(axis + 1, minimum, maximum)
            finally:
                usb.port.close()

        self.note.configure(text=f"正在把 J{axis + 1} 限位写入 MCU Flash…")
        self._submit(work, lambda _: self.note.configure(text=f"J{axis + 1} 限位已写入 MCU Flash。"))

    def stop(self):
        if self.moving:
            self.cancel.set()
            self.note.configure(text="已请求取消，等待主控确认…")
            return
        if self.busy:
            self.note.configure(text="正在读取或确认主控状态，请等待本次回复")
            return

        def work():
            usb = self._connect()
            try:
                return desk_run.stop(usb)
            finally:
                usb.port.close()

        self.note.configure(text="正在停止当前任务并确认回到监视态…")
        self._submit(
            work, lambda _: self.note.configure(text="已停止当前任务，六轴处于监视态。")
        )

    def release(self):
        def work():
            usb = self._connect()
            try:
                return desk_run.release(usb)
            finally:
                usb.port.close()

        self.note.configure(text="正在释放保持并确认六轴失能…")
        self._submit(
            work, lambda _: self.note.configure(text="已释放保持，六轴确认失能。")
        )

    def close(self):
        self._closed = True
        if self.moving:
            self.stop()
            return
        self.pool.shutdown(wait=False, cancel_futures=True)
        if self._sim_renderer is not None:
            try:
                self._sim_renderer.close()
            except Exception:
                pass
        self.window.destroy()
