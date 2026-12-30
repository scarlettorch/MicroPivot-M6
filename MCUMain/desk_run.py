"""USB client for the M6_DESK_MOVE six-axis joint firmware.

The desk firmware dispatches one synchronous MOVEJ job at a time. The host
sequences the operator edges: submit a job, wait for alignment, arm the power
transition, then hold desk-start for the whole move. A target remains powered
and controlled until the explicit release command. Examples:

  .venv/bin/python desk_run.py inspect
  .venv/bin/python desk_run.py status
  .venv/bin/python desk_run.py plan-home
  .venv/bin/python desk_run.py plan-pose 7 -122 178 -126 3 -179
  .venv/bin/python desk_run.py run --angles -91.9 58.7 74.7 -2.3 69.5 -83.1 --ms 8000
  .venv/bin/python desk_run.py run --home --ms 8000
"""

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import secrets
import time
from threading import Event

from m6 import ROOT, USB
from jog import require

DEVICE = Path(
    "/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Joint_Control_"
    "30313939303551100018000F-if00"
)
HOME = ROOT / "config/home.json"
# firmware/src/desk_limits.h · tracking + settling drift + half a PM code.
POS_ENVELOPE_RAD = (.0702, .0702, .0702, .1602, .2202, .1202)
POS_ENVELOPE_DEG = tuple(map(math.degrees, POS_ENVELOPE_RAD))
POSVEL_SPEED_CAP_RAD_S = 0.55
POSVEL_ACCEL_RAD_S2 = 1.00

# m6_session_phase order from motor/session.h.
PHASES = (
    "locked",
    "aligned",
    "powered",
    "hold",
    "moving",
    "handoff",
    "restrained",
    "settled",
    "inhibiting",
    "observing",
    "stopped",
    "unconfirmed",
)

FAULTS = {
    0: "无故障",
    1: "输入检查",
    2: "截止时间",
    3: "对齐失败",
    4: "状态转换失败",
    5: "控制周期失败",
    6: "停止请求",
    7: "运动超时",
}
LIFT_FAULTS = {
    0: "无故障",
    1: "配置",
    2: "规划",
    3: "许可",
    4: "周期截止",
    5: "反馈",
    6: "跟随",
    7: "过载",
    8: "停稳超时",
    9: "工作区",
    10: "运动超时",
}


def native_port():
    """Auto-select the second CDC on this board only. No fallback on errors."""
    from protocol_v1_client import protocol_device_path

    port = os.environ.get("M6_PROTOCOL_PORT") or protocol_device_path(DEVICE)
    return port if "M6_PROTOCOL_PORT" in os.environ or Path(port).exists() else None


class MotionCancelled(RuntimeError):
    pass


def connect(cancel=None):
    port = native_port()
    if port:
        from protocol_v1_client import NativeProtocolClient
        usb = NativeProtocolClient(port)
    else:
        usb = USB(str(DEVICE))
    if cancel is not None:
        usb.cancel = cancel
    return usb


def phase_name(value):
    return PHASES[value] if 0 <= value < len(PHASES) else f"phase-{value}"


def check_cancel(usb):
    """The thread owning the serial port sends STOP. Never queue it behind a move."""
    event = getattr(usb, "cancel", None)
    if isinstance(event, Event) and event.is_set():
        usb.cancel = None
        stop(usb)
        raise MotionCancelled("已取消任务，主控已返回监视态")


def ask(usb, line):
    check_cancel(usb)
    reply = usb.command(line)
    require(reply.get("ok") is True, reply)
    return reply


def monitor_state(usb):
    info = ask(usb, "info")
    require(info["firmware"] == "joint-program", info)
    require(info["state"] == "monitor" and info["usb_motion"] is True, info)

    def settle_aux(current):
        if current.get("aux_latched") is True and current.get("aux_contact") == "closed":
            reply = usb.command("ack-fault")
            if reply.get("ok") is True:
                return ask(usb, "info")
        return current

    if getattr(usb, "native", False) is not True:
        info = settle_aux(info)
    if getattr(usb, "native", False) is not True and info.get("fault") == 1 and info.get("reason") == "drive":
        reply = ask(usb, "desk-clear-drives")
        require(
            reply.get("ok") is True and reply.get("observed_disabled_mask") == 63,
            reply,
        )
        info = ask(usb, "info")
        info = settle_aux(info)
    aux_disabled = info.get("aux_pin") in ("disabled", "none", "")
    if not aux_disabled and info["aux_contact"] != "closed":
        contact = info.get("aux_contact", "unknown")
        if contact == "open":
            raise RuntimeError(
                "H1.7/PE2 辅助停止输入为开路。实机任务未下发。"
                "请释放自锁急停，并确认 H1.7 与 H1.9/GND 之间的常闭回路接通"
            )
        raise RuntimeError(f"H1.7/PE2 辅助停止输入异常：{contact}")
    if not aux_disabled:
        require(
            info["aux_latched"] is False and info["desk_inhibit"] is False,
            "H1.7 辅助停止输入仍处于锁定状态，请先清除停止锁存",
        )
    else:
        require(
            info["aux_latched"] is False and info["desk_inhibit"] is False,
            "主控软件停止仍处于锁定状态，请先清除故障",
        )
    require(
        info["fault"] == 0
        and info["observed_disabled_mask"] == 63
        and info["watchdog_ok_mask"] == 63,
        "主控存在故障或六轴未确认失能",
    )
    reply = ask(usb, "inspect")
    require(
        reply["observed_disabled_mask"] == 63
        and reply["watchdog_ok_mask"] == 63
        and reply["timeout_ticks"] == [2000] * 6
        and len(reply["q_deg"]) == 6
        and all(abs(v) <= 0.05 for v in reply["speed_rad_s"]),
        "六轴映射或静止检查未通过",
    )
    return reply


def print_inspect(reply):
    print("J1-J6 q_deg:")
    print("  " + " ".join(f"{v:+9.3f}" for v in reply["q_deg"]))
    print("静默观测: " + reply["stop_state"] + f" ({reply['quiet_ms']} ms)")


def wait_phase(
    usb, predicate, label, timeout_s=30, run_seq=None, accept_completed=False
):
    deadline = time.monotonic() + timeout_s
    last = None
    while time.monotonic() < deadline:
        last = ask(usb, "desk-status")
        if last["state"] == "fault":
            raise RuntimeError(
                f"主控进入故障 state=fault fault={last['fault']} "
                f"axis={last['axis']} mask={last['disabled_mask']} phase="
                f"{phase_name(last['phase'])}"
            )
        if (
            run_seq is not None
            and last["state"] == "monitor"
            and last.get("run_seq", 0) > run_seq
        ):
            if last.get("last_fault", 0):
                raise RuntimeError(
                    "任务在运动前被主控拒绝："
                    f"{FAULTS.get(last.get('last_fault'), last.get('last_fault'))}，"
                    f"底层={LIFT_FAULTS.get(last.get('lift_fault'), last.get('lift_fault'))}，"
                    f"轴={last.get('lift_axis', 0)}"
                )
            if accept_completed and last.get("last_confirmed_mask") == 63:
                return last
            raise RuntimeError("主控已结束本次任务，但未观察到预期运行阶段")
        if predicate(last):
            return last
        time.sleep(0.05)
    raise RuntimeError(f"等待 {label} 超时，最后状态 {last}")


def release(usb):
    """Release an indefinite target hold and wait for confirmed disable."""
    ask(usb, "desk-release")
    if getattr(usb, "native", False) is True:
        return usb.wait_disabled(20)
    wait_phase(usb, lambda s: s["state"] == "monitor", "释放保持并回到监视模式", 20)
    return monitor_state(usb)


def stop(usb, timeout_s=20):
    """Request a controlled stop without closing the USB session.

    This is deliberately separate from ``release``.  A stop cancels the
    current desk job and waits for the controller to return to monitor mode,
    while a release is the normal end of an already completed powered hold.
    The helper is used by the protocol bridge and the desktop debug panel so
    they cannot accidentally send a raw motor command.
    """
    ask(usb, "desk-stop")
    if getattr(usb, "native", False) is True:
        return usb.wait_disabled(timeout_s)
    status = wait_phase(
        usb,
        lambda current: current["state"] == "monitor",
        "停止当前任务并回到监视模式",
        timeout_s,
    )
    return status


def hold_report(
    usb,
    tolerance_deg=None,
    timeout_s=8.0,
    *,
    stable_samples=6,
    velocity_limit_rad_s=0.20,
    position_step_limit_deg=0.10,
):
    """Wait for a position and velocity-stable powered hold.

    A position-only check can pass while a joint is still crossing the target.
    That made a queued ``desk-next`` command change direction during the
    mechanical settling interval.  Real desk telemetry includes measured
    joint velocity, so require several consecutive quiet samples before
    returning.  Older replay fixtures without that field keep the previous
    position-only behaviour.
    """
    deadline = time.monotonic() + timeout_s
    require(stable_samples >= 1, "停稳采样数必须为正数")
    window = deque(maxlen=stable_samples)
    limits = [1.7 if tolerance_deg is None else tolerance_deg] * 6
    if getattr(usb, "native", False) is True and usb.profile.get("fixed_target") is True:
        # Only the commissioned J4 residual is accepted by the fixed PM firmware.
        if tolerance_deg is None and usb.profile.get("j4_arrive_deg") == 2.2:
            limits[3] = 2.2
    while True:
        reply = ask(usb, "desk-telemetry")
        errors = [
            q - target for q, target in zip(reply["q_deg"], reply["target_deg"])
        ]
        worst = max(range(6), key=lambda i: abs(errors[i]))
        position_ok = all(abs(e) <= limit for e, limit in zip(errors, limits, strict=True))
        q = [float(value) for value in reply["q_deg"]]
        velocity = reply.get("velocity_rad_s")
        if velocity is None:
            velocity_ok = True
        else:
            velocity_ok = len(velocity) == 6 and all(
                math.isfinite(float(value))
                and abs(float(value)) <= velocity_limit_rad_s
                for value in velocity
            )
        if position_ok and velocity_ok:
            window.append(q)
            # Adjacent samples can each move 0.05° while the wrist is
            # still drifting. Compare the full span of the latest window.
            if velocity is None:
                return reply, errors, worst
            if len(window) == stable_samples:
                spans = [max(axis) - min(axis) for axis in zip(*window, strict=True)]
                if max(spans) <= position_step_limit_deg:
                    return reply, errors, worst
                worst = max(range(6), key=spans.__getitem__)
        else:
            window.clear()
        if time.monotonic() >= deadline:
            if not position_ok:
                worst = max(range(6), key=lambda i: abs(errors[i]) - limits[i])
            raise RuntimeError(
                f"保持未稳定到 {limits[worst]}°/{position_step_limit_deg:.2f}°/"
                f"{velocity_limit_rad_s:.3f} rad/s：J{worst + 1} "
                f"误差 {errors[worst]:+.3f}°"
            )
        time.sleep(0.05)


def _native_move(usb, current, angles, duration_ms, release_after=False):
    duration_ms = (duration_ms + 19) // 20 * 20
    task = usb.move(current, angles, duration_ms)
    final = ask(usb, "desk-status")
    require(final["phase"] == 5 and final["power"] and not final["fault"],
            "主控任务结束，未确认保持")
    telemetry, errors, worst = hold_report(usb)
    after = release(usb) if release_after else final
    print(f"到位  最大误差 J{worst + 1} {errors[worst]:+.3f}°  "
          + ("已释放" if release_after else "保持中"))
    return dict(final, task=task, hold=not release_after, after=after,
                telemetry=telemetry, error_deg=errors)


def execute(usb, angles, duration_ms, release_after=False):
    before = monitor_state(usb)
    duration_ms = minimum_duration_ms(before["q_deg"], angles, duration_ms)
    if getattr(usb, "native", False) is True:
        return _native_move(usb, before["q_deg"], angles, duration_ms, release_after)
    prior = ask(usb, "desk-status")
    run_seq = prior.get("run_seq", 0)
    target_done_seq = prior.get("target_done_seq", 0)
    start = before["q_deg"]
    print("起点: " + " ".join(f"{v:+.3f}" for v in start))
    print("目标: " + " ".join(f"{v:+.3f}" for v in angles))
    ask(usb, f"desk-job {duration_ms} " + " ".join(f"{v:.4f}" for v in angles))
    wait_phase(
        usb,
        lambda s: s["state"] == "running"
        and s["phase"] >= 1
        and s["phase"] < 2
        and not s["power"],
        "对齐完成",
        15,
        run_seq,
    )
    ask(usb, "desk-arm")
    wait_phase(usb, lambda s: s["power"], "上电确认", 15, run_seq)
    wait_phase(
        usb,
        lambda s: s["state"] == "running"
        and s["phase"] >= 3
        and s["phase"] < 5
        and s["power"],
        "保持就绪",
        15,
        run_seq,
    )
    if isinstance(getattr(usb, "cancel", None), Event):
        usb.cancel.wait(.5)
    else:
        time.sleep(.5)
    ask(usb, "desk-start")
    final = wait_phase(
        usb,
        lambda s: s["state"] == "running"
        and s["phase"] == 5
        and s["power"]
        and s["started"]
        and s.get("target_done_seq", 0) > target_done_seq,
        "到达目标并进入持续保持",
        timeout_s=duration_ms / 1000 + 40,
        run_seq=run_seq,
        accept_completed=True,
    )
    completed_without_hold = not (
        final.get("state") == "running" and final.get("phase", -1) == 5
    )
    if release_after:
        after = release(usb)
    elif completed_without_hold:
        after = monitor_state(usb)
    else:
        after = ask(usb, "desk-status")
    hold = not release_after and not completed_without_hold
    status = "保持中" if hold else "已释放"
    telemetry = errors = None
    if hold:
        telemetry, errors, worst = hold_report(usb)
        status += (
            f"  最大误差 J{worst + 1} {errors[worst]:+.3f}°"
        )
    print("到达: " + " ".join(f"{v:+.3f}" for v in angles) + "  " + status)
    return dict(final, hold=hold, after=after, telemetry=telemetry, error_deg=errors)


def next_target(usb, angles, duration_ms):
    """Send another final target while the current target is held powered."""
    prior = ask(usb, "desk-status")
    require(
        prior["state"] == "running"
        and prior["phase"] == 5
        and prior["power"]
        and prior["started"]
        and not prior.get("next_pending"),
        "当前不在可控保持状态",
    )
    run_seq = prior.get("run_seq", 0)
    target_done_seq = prior.get("target_done_seq", 0)
    current = ask(usb, "desk-telemetry")["q_deg"]
    duration_ms = minimum_duration_ms(current, angles, duration_ms)
    if getattr(usb, "native", False) is True:
        return _native_move(usb, current, angles, duration_ms)
    ask(usb, f"desk-next {duration_ms} " + " ".join(f"{v:.4f}" for v in angles))

    def next_done(status):
        if status.get("next_error"):
            raise RuntimeError("主控拒绝下一目标：路径或工作区检查未通过")
        return (
            status["state"] == "running"
            and status["phase"] == 5
            and status["power"]
            and status.get("target_done_seq", 0) > target_done_seq
        )

    final = wait_phase(
        usb,
        next_done,
        "下一目标到位并保持",
        timeout_s=duration_ms / 1000 + 40,
        run_seq=run_seq,
    )
    telemetry, errors, worst = hold_report(usb)
    print(
        "到位并保持: "
        + " ".join(f"{v:+.3f}" for v in angles)
        + f"  最大误差 J{worst + 1} {errors[worst]:+.3f}°"
    )
    return dict(final, telemetry=telemetry, error_deg=errors)


def cycle(
    usb,
    cycles,
    duration_ms,
    hold_ms,
    seed,
    release_final=False,
    *,
    xyz_mm=20.0,
    rpy_deg=8.0,
    max_joint_deg=12.0,
):
    limits = live_limits(usb)
    home = load_home(limits)
    if limits is not None and usb.profile.get("fixed_target"):
        from desk_home import home as return_home
        return_home(usb, duration_ms)
    else:
        execute(usb, home, duration_ms)
    for index in range(cycles):
        point_seed = seed + index if seed is not None else secrets.randbits(32)
        angles, tcp, request = random_plan_near(
            home,
            point_seed,
            xyz_mm=xyz_mm,
            rpy_deg=rpy_deg,
            max_joint_deg=max_joint_deg,
            limits=live_limits(usb),
        )
        print(
            f"随机点 {index + 1}/{cycles}: TCP "
            + " ".join(f"{v:+.2f}" for v in tcp[:3])
            + "  关节解 "
            + " ".join(f"{v:+.3f}" for v in angles)
        )
        if hold_ms:
            time.sleep(hold_ms / 1000)
        next_target(usb, angles, duration_ms)
        if hold_ms:
            time.sleep(hold_ms / 1000)
        if limits is not None and usb.profile.get("fixed_target"):
            return_home(usb, duration_ms)
        else:
            next_target(usb, home, duration_ms)
        if hold_ms:
            time.sleep(hold_ms / 1000)
    if release_final:
        release(usb)
    return {"cycles": cycles, "held_at_home": not release_final}


def load_home(limits=None):
    if limits is not None:
        from desk_home import _flash_home
        saved = _flash_home(limits)
        if saved is not None:
            return saved.tolist()
    data = json.loads(HOME.read_text())
    require(data["serial"] == "30313939303551100018000F", data)
    return data["q_deg"]


def minimum_duration_ms(start_deg, goal_deg, minimum_ms):
    """Match the desk drive ramp estimate, 20 ms rounding and 1 s settle allowance."""
    require(len(start_deg) == 6 and len(goal_deg) == 6, "需要 6 个关节角")
    seconds = 0.0
    for start, goal in zip(start_deg, goal_deg):
        delta = abs(float(goal) - float(start)) * math.pi / 180.0
        velocity = POSVEL_SPEED_CAP_RAD_S
        acceleration = POSVEL_ACCEL_RAD_S2
        if delta <= velocity * velocity / acceleration:
            travel = 2.0 * math.sqrt(delta / acceleration)
        else:
            travel = delta / velocity + velocity / acceleration
        seconds = max(seconds, travel)
    computed = math.ceil(seconds * 1000.0 / 20.0) * 20 + 1000
    return max(minimum_ms, computed)


def live_limits(usb):
    """Use GET_JOINT_CONFIG for native previews. Shell-only builds lack this op."""
    if getattr(usb, "native", False) is not True:
        return None
    profile = usb.profile or usb.hello()
    if "GET_JOINT_CONFIG" not in profile.get("ops", ()):
        return None
    return usb.get_joint_config()


def joint_intervals(config):
    """Return raw and command bounds. An r21+ controller supplies both.
    A legacy list contains raw bounds only, with the old default allowance.
    """
    import numpy as np
    from model.generate import LIMIT_DEG

    defaults = np.asarray(LIMIT_DEG, dtype=float)
    raw = config["limits_deg"] if isinstance(config, dict) else config
    limits = np.column_stack((-defaults, defaults)) if raw is None else np.asarray(raw, dtype=float)
    require(limits.shape == (6, 2) and np.isfinite(limits).all()
            and (limits[:, 0] < limits[:, 1]).all()
            and (np.abs(limits) <= defaults[:, None] + .00002).all(), "主控限位无效")
    low = np.maximum(-defaults, limits[:, 0])
    high = np.minimum(defaults, limits[:, 1])
    if isinstance(config, dict) and "target_limits_deg" in config:
        targets = np.asarray(config["target_limits_deg"], dtype=float)
        require(targets.shape == (6, 2) and np.isfinite(targets).all()
                and (targets[:, 0] <= targets[:, 1]).all()
                and (targets[:, 0] >= low - .00002).all()
                and (targets[:, 1] <= high + .00002).all(), "主控目标限位无效")
        return low, high, np.maximum(low, targets[:, 0]), np.minimum(high, targets[:, 1])
    pad = np.asarray(POS_ENVELOPE_DEG) + 1.
    return low, high, low + pad, high - pad


class DeskCheck:
    """Host twin geometry used by pose and random-target planning."""

    def __init__(self, limits=None):
        import mujoco as mj
        from twin_workspace import load_zones
        from zones import ZoneChecker

        self.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.data = mj.MjData(self.model)
        self.zones = ZoneChecker(self.model)
        self.cfg = load_zones()
        self.limits = limits

    def path(self, q, target, tool=None):
        import numpy as np
        from twin_workspace import BARE, load_zones

        require(self.cfg == load_zones(), "config changed")
        tool = BARE if tool is None else tool
        steps = max(2, math.ceil(float(np.max(np.abs(target - q))) / 0.15) + 1)
        poses = np.linspace(q, target, steps)
        check = self.zones.check(self.cfg["spec"], poses.tolist(), tool)
        require(check["ok"], check)
        _, _, low, high = joint_intervals(self.limits)
        for axis in range(6):
            require(poses[:, axis].min() >= low[axis] and
                    poses[:, axis].max() <= high[axis],
                    f"J{axis + 1} 超出主控目标范围")
        return check["clearance_mm"]


def pose_plan_near(xyz, rpy, current, *, tool=None, max_joint_delta=20.0, limits=None):
    """Plan in the host twin from the live pose, like the desk preview."""
    import numpy as np

    from home_preview import select_target
    from twin_workspace import BARE

    tool = BARE if tool is None else tool
    check = DeskCheck(limits)
    target = select_target(
        check,
        xyz=[float(v) for v in xyz],
        rpy=[float(v) for v in rpy],
        stage=np.array(current, dtype=float),
        seconds=10,
        tool=tool,
        max_joint_delta=max_joint_delta,
    )
    return target["end_deg"], target["end_tcp"]


def random_plan_near(
    home, seed, *, xyz_mm=20.0, rpy_deg=8.0, max_joint_deg=12.0, tool=None, limits=None
):
    """Return one validated random joint target and its TCP pose."""
    import random

    import numpy as np
    from m6 import Controller
    from protocol_v1_planner import PlanError, plan
    from twin_workspace import BARE

    tool = BARE if tool is None else tool
    check = DeskCheck(limits)
    from planning import tool_command

    # The C controller is command-oriented; select the profile immediately
    # before the FK rather than relying on init-time state.
    controller = Controller()
    controller.command(tool_command(tool))
    fk = controller.command("fk " + " ".join(f"{v:.4f}" for v in home))["tcp"]
    home_list = [float(v) for v in home]
    rng = random.Random(int(seed))
    last_error = None
    for _ in range(64):
        xyz = [fk[i] + rng.uniform(-xyz_mm, xyz_mm) for i in range(3)]
        rpy = [
            ((fk[3 + i] + rng.uniform(-rpy_deg, rpy_deg) + 180) % 360) - 180
            for i in range(3)
        ]
        request = dict(
            kind="MOVEP", xyz_mm=xyz, rpy_deg=rpy, duration_s=10
        )
        try:
            target = plan(
                home_list,
                tool,
                check.cfg["spec"],
                request,
                check.zones,
            )
        except (PlanError, RuntimeError, ValueError) as exc:
            last_error = exc
            continue
        end = np.asarray(target["end_deg"], dtype=float)
        delta = np.abs(end - np.asarray(home))
        if float(np.max(delta)) > max_joint_deg:
            last_error = RuntimeError(
                f"随机点单轴位移超过 {max_joint_deg:g}°"
            )
            continue
        if float(np.min(np.degrees(check.model.jnt_range[:, 1]) - np.abs(end))) <= 2.65:
            last_error = RuntimeError("随机点距关节限位不足 2.65°")
            continue
        try:
            check.path(np.asarray(home, dtype=float), end, tool)
        except RuntimeError as exc:
            last_error = exc
            continue
        return target["end_deg"], target["end_tcp"], request
    raise RuntimeError(f"没有找到安全的随机目标：{last_error}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("inspect")
    sub.add_parser("status")
    sub.add_parser("clear")
    sub.add_parser("release")
    home_plan = sub.add_parser("plan-home", help="只读预览固定目标复位路径")
    home_plan.add_argument("--ms", type=int, default=8000)
    plan = sub.add_parser("plan-pose")
    plan.add_argument("xyz_rpy", nargs=6, type=float)
    run = sub.add_parser("run")
    run.add_argument("--angles", nargs=6, type=float)
    run.add_argument("--pose", nargs=6, type=float, metavar=("X", "Y", "Z", "R", "P", "Y"))
    run.add_argument("--home", action="store_true")
    run.add_argument("--ms", type=int, default=8000)
    nxt = sub.add_parser("next")
    nxt.add_argument("--angles", nargs=6, type=float, required=True)
    nxt.add_argument("--ms", type=int, default=4000)
    cyc = sub.add_parser("cycle")
    cyc.add_argument("--cycles", type=int, default=1)
    cyc.add_argument("--ms", type=int, default=4000)
    cyc.add_argument("--hold-ms", type=int, default=500)
    cyc.add_argument("--seed", type=int)
    cyc.add_argument("--xyz-mm", type=float, default=20.0)
    cyc.add_argument("--rpy-deg", type=float, default=8.0)
    cyc.add_argument("--max-joint-deg", type=float, default=12.0)
    cyc.add_argument("--release", action="store_true")
    args = parser.parse_args()

    usb = connect()
    try:
        if args.action == "inspect":
            print_inspect(monitor_state(usb))
            return
        if args.action == "status":
            print(json.dumps(ask(usb, "desk-status"), ensure_ascii=False))
            return
        if args.action == "clear":
            reply = ask(usb, "desk-clear")
            print(json.dumps(reply, ensure_ascii=False))
            return
        if args.action == "release":
            print(json.dumps(release(usb), ensure_ascii=False))
            return
        if args.action == "plan-home":
            require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
            from dataclasses import asdict
            from desk_home import preview
            print(json.dumps(asdict(preview(usb, args.ms)), ensure_ascii=False))
            return
        if args.action == "plan-pose":
            xyz = args.xyz_rpy[:3]
            rpy = args.xyz_rpy[3:]
            current = monitor_state(usb)["q_deg"]
            end, tcp = pose_plan_near(xyz, rpy, current, limits=live_limits(usb))
            print("目标 TCP: " + " ".join(f"{v:+.2f}" for v in tcp[:3]))
            print("关节解:   " + " ".join(f"{v:+9.3f}" for v in end))
            return
        if args.action == "run":
            require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
            if args.home:
                if getattr(usb, "native", False) is True and usb.hello().get("fixed_target"):
                    from desk_home import home
                    print(json.dumps(home(usb, args.ms), ensure_ascii=False))
                    return
                angles = load_home()
            elif args.pose:
                current = monitor_state(usb)["q_deg"]
                angles, tcp = pose_plan_near(args.pose[:3], args.pose[3:], current, limits=live_limits(usb))
                print("目标 TCP: " + " ".join(f"{v:+.2f}" for v in tcp[:3]))
                print("逆解目标: " + " ".join(f"{v:+.3f}" for v in angles))
            elif args.angles:
                angles = list(args.angles)
            else:
                parser.error("run 需要 --angles、--pose 或 --home")
            print(json.dumps(execute(usb, angles, args.ms), ensure_ascii=False))
            return
        if args.action == "next":
            require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
            print(json.dumps(next_target(usb, list(args.angles), args.ms), ensure_ascii=False))
            return
        if args.action == "cycle":
            require(1 <= args.cycles <= 20, "--cycles 范围 1..20")
            require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
            require(args.hold_ms >= 0, "--hold-ms 不能为负")
            require(args.xyz_mm > 0, "--xyz-mm 必须大于 0")
            require(args.rpy_deg > 0, "--rpy-deg 必须大于 0")
            require(args.max_joint_deg > 0, "--max-joint-deg 必须大于 0")
            print(json.dumps(
                cycle(
                    usb,
                    args.cycles,
                    args.ms,
                    args.hold_ms,
                    args.seed,
                    args.release,
                    xyz_mm=args.xyz_mm,
                    rpy_deg=args.rpy_deg,
                    max_joint_deg=args.max_joint_deg,
                ),
                ensure_ascii=False,
            ))
            return
    finally:
        usb.port.close()


if __name__ == "__main__":
    main()
