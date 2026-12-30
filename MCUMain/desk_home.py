"""Measured-pose homing for the control-v1 fixed-target POS_VEL desk."""
from dataclasses import dataclass
import ctypes as ct
import json
import time

import mujoco as mj
import numpy as np

import desk_run
from jog import require
from m6 import F6, FP, ROOT
from model.generate import LIMIT_DEG
from tools.trip_compare import Cell, workcell
from twin_workspace import BARE, load_zones


def drive_profile(start, goal, duration_ms, period=0.005):
    """Sample the independent drive ramps at the desk speed/acceleration caps."""
    q = np.asarray(start, dtype=float)
    target = np.asarray(goal, dtype=float)
    duration = duration_ms / 1000.0
    delta = np.abs(np.deg2rad(target - q))
    accel = desk_run.POSVEL_ACCEL_RAD_S2
    speed = np.minimum(
        np.clip(delta / (0.75 * duration), 0.005, desk_run.POSVEL_SPEED_CAP_RAD_S),
        np.sqrt(accel * delta),
    )
    ramp = speed / accel
    decel_at = np.divide(delta, speed, out=np.zeros_like(delta), where=speed > 0)
    end = ramp + decel_at
    t = np.arange(0, max(end) + period, period)[:, None]
    x = np.where(
        t < ramp,
        0.5 * accel * t**2,
        np.where(
            t < decel_at,
            speed * (t - 0.5 * ramp),
            delta - 0.5 * accel * np.maximum(end - t, 0.0) ** 2,
        ),
    )
    return q + np.sign(target - q) * np.rad2deg(x)


# Alignment uses tracking + passive drift + half a PM code. Powered
# retargets check the measured sweep without this startup allowance.
ALIGN_RAD = desk_run.POS_ENVELOPE_RAD
INTERIOR = np.asarray(LIMIT_DEG) - np.asarray(desk_run.POS_ENVELOPE_DEG) - 1.0


@dataclass(frozen=True)
class Leg:
    goal: tuple
    ms: int
    clearance: float


@dataclass(frozen=True)
class Route:
    start: tuple
    held: bool
    revision: str
    legs: tuple
    holding_goal: bool = False


def _angles(q):
    x = np.asarray(q, dtype=float)
    require(x.shape == (6,) and np.isfinite(x).all(), "需要六个有效关节角")
    return x


def _target(q):
    x = _angles(q)
    axis = int(np.argmax(np.abs(x) - INTERIOR))
    require(abs(x[axis]) <= INTERIOR[axis],
            f"J{axis + 1} 目标余量不足，当前可规划范围约 ±{INTERIOR[axis]:.2f}°")
    return x


def _saved(cfg):
    data = json.loads(desk_run.HOME.read_text())
    require(data["zone_revision"] == cfg["revision"], "复位记录与工位不一致")
    return _target(desk_run.load_home())


def _flash_home(config):
    if not isinstance(config, dict) or "home_valid" not in config:
        return None
    flags = config["home_valid"]
    require(isinstance(flags, list) and len(flags) == 6 and
            all(type(value) is bool for value in flags), "主控复位标记无效")
    if not any(flags):
        return None
    require(all(flags), "主控复位角不完整，请重新保存六轴复位姿态")
    return _angles(config["home_deg"])


EDGE_HOME_MS = 3500


def wrist_approach(start, home, limits):
    """Return an intermediate waypoint only for a saved J6 upper-edge home.

    The same one-sided approach reduced gearbox hysteresis on this bench.
    The 12 degrees are travel, never a substitute for the Flash bounds.
    """
    if not isinstance(limits, dict) or limits.get("target_limits_deg") is None:
        return None
    low, high, inner_low, inner_high = desk_run.joint_intervals(limits)
    q = _angles(start)
    goal = _angles(home)
    via = high[5] - 12.
    if (abs(goal[5] - high[5]) > .00001 or goal[5] > inner_high[5]
            or via < inner_low[5] or q[5] <= via + .5
            or np.any(q < low - 1.) or np.any(q > high + 1.)):
        return None
    result = goal.copy()
    result[5] = via
    return result


class Planner:
    def __init__(self, *, goal=None, limits=None, flash_home=None):
        self.limits = limits
        self.check = desk_run.DeskCheck(limits)
        self.cfg = self.check.cfg
        # The Flutter snapshot and native GET_JOINT_CONFIG describe the
        # controller's home. A legacy file never grants extended recovery.
        self.flash_home = _angles(flash_home) if flash_home is not None else _flash_home(limits)
        if goal is not None:
            self.goal = _angles(goal)
        elif self.flash_home is not None:
            self.goal = self.flash_home.copy()
        else:
            self.goal = _saved(self.cfg)
        self.low, self.high, self.inner_low, self.inner_high = desk_run.joint_intervals(limits)
        self.check_target(self.goal)
        self.cell = workcell(self.cfg["spec"])
        lib = ct.CDLL(str(ROOT / "build/libm6.so"))
        if not hasattr(lib, "m6_bare_segment"):
            raise RuntimeError("请先在 MCUMain 运行 cmake --build build 以更新工位检查库")
        self.sweep = lib.m6_bare_segment
        self.sweep.argtypes = [ct.POINTER(Cell), FP, FP, FP, ct.c_bool]
        self.sweep.restype = ct.c_bool

    def check_target(self, q):
        for i, (lo, hi) in enumerate(zip(self.inner_low, self.inner_high)):
            require(lo <= q[i] <= hi,
                    f"J{i+1} 目标 {q[i]:.2f}° 不在可规划范围 {lo:.2f}° 至 {hi:.2f}°")

    def direct_home_only(self, q):
        # Match the controller's normal one-degree startup allowance.
        return bool(np.any((q < self.low - 1.) | (q > self.high + 1.)))

    def segment(self, start, goal, minimum_ms, held):
        q, target = _angles(start), _angles(goal)
        self.check_target(target)
        require(np.all(np.abs(q) <= 180), "实测起点超出编码器有符号角度范围")
        saved_return = (not held and self.flash_home is not None and
                        np.array_equal(target, self.flash_home) and
                        np.array_equal(target, self.goal))
        if not saved_return and not held:
            require(np.all(np.abs(q) <= np.asarray(LIMIT_DEG) + 1),
                    "超出模型范围时仅可直达主控已保存的复位姿态")
        if held:
            for i, (lo, hi) in enumerate(zip(self.low, self.high)):
                require(lo <= q[i] <= hi, f"J{i+1} 带电保持时起点超出已设置的关节限位")
        if self.direct_home_only(q):
            require(np.array_equal(target, self.goal), "超出设置限位时仅可直达已保存的复位姿态")
            require(self.sweep(ct.byref(self.cell), F6(*target), F6(*target),
                               F6(*ALIGN_RAD), True), "复位目标的工位余量不足")
        recovery = bool(np.any((q < self.inner_low) | (q > self.inner_high)))
        error = F6() if held or recovery else F6(*ALIGN_RAD)
        ok = self.sweep(ct.byref(self.cell), F6(*q), F6(*target), error, recovery)
        if not ok and not held and not recovery:
            # 静止起点带跟踪包络会触边（例如失电后贴近桌面）时，按精确几何
            # 放行；目标仍须满足正常包络，主控运行期按实测姿态逐周期复检。
            exact = self.sweep(ct.byref(self.cell), F6(*q), F6(*target), F6(), False)
            goal_ok = self.sweep(ct.byref(self.cell), F6(*target), F6(*target),
                                 F6(*ALIGN_RAD), False)
            ok = exact and goal_ok
            recovery = ok
        if not ok:
            require(self.sweep(ct.byref(self.cell), F6(*q), F6(*q), F6(), recovery),
                    "当前姿态与工位边界或禁入区冲突")
            raise RuntimeError("复位路径未通过主控工位检查")
        ms = desk_run.minimum_duration_ms(q, target, minimum_ms)
        ms = ((ms + 19) // 20) * 20
        require(1000 <= ms <= 120000, "复位时长不在范围内")
        path = drive_profile(q, target, ms)
        result = self.check.zones.check(self.cfg["spec"], path, BARE, measured_start=q,
                                        recovery_home=target if saved_return else None)
        require(result["ok"], result)
        for pose in np.radians(path):
            self.check.data.qpos[:] = pose
            mj.mj_forward(self.check.model, self.check.data)
            require(self.check.data.ncon == 0, "复位路径出现模型接触")
        return Leg(tuple(target.tolist()), ms, result["clearance_mm"])

    def plan(self, start, minimum_ms=8000, held=False):
        q = _angles(start)
        require(self.cfg == load_zones(), "工位已修改")
        require(1000 <= minimum_ms <= 120000, "复位时长不在范围内")
        # A held home is handled by the caller without submitting a new goal.
        # Do not retry a failed upper-edge approach as an unplanned direct move.
        approach = (wrist_approach(q, self.goal, self.limits)
                    if self.flash_home is not None and np.array_equal(self.goal, self.flash_home)
                    else None)

        def options():
            if approach is not None:
                yield (approach, self.goal)
                return
            yield (self.goal,)
            if self.direct_home_only(q):
                return
            straight = np.clip(q, self.inner_low + .001, self.inner_high - .001)
            for indices in ([1, 2], [4], [1, 2, 3, 4], [0]):
                via = straight.copy()
                via[indices] = self.goal[indices]
                yield (via, self.goal)
            for shoulder, elbow, wrist in ((0, 20, 25), (20, 55, 10), (40, 80, 25)):
                via = straight.copy()
                via[[1, 2, 4]] = shoulder, elbow, wrist
                via = np.clip(via, self.inner_low + .001, self.inner_high - .001)
                yield (via, self.goal)
                turned = via.copy()
                turned[0] = self.goal[0]
                yield (via, turned, self.goal)

        reason = None
        for waypoints in options():
            legs = []
            current = q
            try:
                for point in waypoints:
                    if point is not self.goal and np.max(np.abs(current - point)) < .1:
                        continue
                    duration = (max(minimum_ms, EDGE_HOME_MS)
                                if approach is not None and point is self.goal else minimum_ms)
                    legs.append(self.segment(current, point, duration, held or bool(legs)))
                    current = point
                return Route(tuple(q.tolist()), held, self.cfg["revision"], tuple(legs))
            except RuntimeError as exc:
                if reason is None:
                    reason = exc
        raise RuntimeError(f"未找到通过检查的复位路径，首选路线失败原因为{reason}")


def check_stop(s, *, clearing=False):
    """Explain both the physical input and the acknowledgement state."""
    aux = s["aux"]
    # The default MCU image does not sample PE2.  Native STATE keeps the
    # legacy zero-valued fields for wire compatibility, so only reject a
    # physical input error when a build actually reports one.
    require(aux >= 0, "H1.7 辅助停止输入读取异常，请检查接线")
    require(aux == 0, "H1.7 辅助停止触点断开，请检查物理急停和辅助开关")
    if not clearing:
        require(not s["aux_latched"],
                "H1.7 触点已闭合，停止仍锁存。确认现场、失能和停稳后点击‘清除故障’。")


def _live(usb):
    desk_run.check_cancel(usb)
    s = usb.state()
    check_stop(s)
    require(s["watchdog_ok_mask"] == 63 and s["timeout_ticks"] == [2000] * 6,
            "驱动通信超时配置不匹配，确认六轴失能后请检查并清除故障")
    require(not s["fault"] and not s["aux"] and not s["aux_latched"]
            and not s["desk_inhibit"] and not s["task_id"]
            and s["drive_state"] == [int(s["enabled"])] * 6,
            f"复位前状态异常，故障 {s['fault']}，请检查主控和六轴状态")
    if s["enabled"]:
        require(s["phase"] == 5, "仍在运动中")
    else:
        require(s["locked"] and s["mode"] == "LOCKED", "主控未锁定，请重新读取状态")
    return s


def observe(usb):
    require(getattr(usb, "native", False) is True, "需要 USB 原生协议")
    s = _live(usb)
    require(usb.profile.get("fixed_target") and usb.profile.get("profile") == "desk-posvel",
            "需要固定目标 POS_VEL 固件")
    if s["enabled"]:
        desk_run.hold_report(usb)
        current = _live(usb)
        require(current["enabled"] and current["target_deg"] == s["target_deg"], "保持状态已改变")
        return current
    # Sampling only. Do not acknowledge a stop or issue a motion request.
    for _ in range(45):
        if s["stop_state"] == "observed_still" and s["quiet_ms"] >= 3000:
            return s
        time.sleep(.15)
        s = _live(usb)
        require(not s["enabled"], "采样期间驱动状态改变")
    raise RuntimeError("未取得连续停稳的起点")


def preview(usb, minimum_ms=8000):
    s = observe(usb)
    planner = Planner(limits=desk_run.live_limits(usb))
    require(usb.profile["station"] == planner.cfg["revision"], "主控工位不匹配")
    if _holding_goal(s, planner.goal):
        return Route(tuple(s["q_deg"]), True, planner.cfg["revision"], (), holding_goal=True)
    return planner.plan(s["q_deg"], minimum_ms, s["enabled"])


def _holding_goal(state, goal):
    return state["enabled"] and np.allclose(state["target_deg"], goal, atol=.001, rtol=0)


def home(usb, minimum_ms=8000, *, route=None):
    """Validate the complete route, then recheck every leg against fresh XOUT."""
    planner = Planner(limits=desk_run.live_limits(usb))
    s = observe(usb)
    require(usb.profile["station"] == planner.cfg["revision"], "主控工位不匹配")
    if route is not None:
        require(route.revision == planner.cfg["revision"] and route.held == s["enabled"],
                "工位或使能状态已改变，请重新预览")
    if _holding_goal(s, planner.goal):
        errors = np.subtract(s["q_deg"], planner.goal).tolist()
        return dict(hold=True, telemetry=s, error_deg=errors, legs=0)
    if route is None:
        route = planner.plan(s["q_deg"], minimum_ms, s["enabled"])
    else:
        require(not route.holding_goal and 1 <= len(route.legs) <= 3
                and np.array_equal(route.legs[-1].goal, planner.goal)
                and np.max(np.abs(np.subtract(route.start, s["q_deg"]))) <= .1,
                "起点或目标已改变，请重新预览")
        # Check the whole supplied route before sending its first destination.
        current = route.start
        for index, leg in enumerate(route.legs):
            planner.segment(current, leg.goal, leg.ms, route.held or index > 0)
            current = leg.goal
    for index, leg in enumerate(route.legs):
        fresh = _live(usb)
        require(fresh["enabled"] == (route.held or index > 0)
                and fresh["target_deg"] == s["target_deg"]
                and (fresh["enabled"] or (fresh["stop_state"] == "observed_still"
                                         and fresh["quiet_ms"] >= 3000))
                and np.max(np.abs(np.subtract(s["q_deg"], fresh["q_deg"]))) <= .1,
                "复位起点变化，未下发下一段")
        current_home = _flash_home(desk_run.live_limits(usb))
        require((current_home is None) == (planner.flash_home is None)
                and planner.cfg == load_zones() and np.array_equal(
                    planner.goal, _saved(planner.cfg) if current_home is None else current_home),
                "工位或复位角已改变")
        checked = planner.segment(fresh["q_deg"], leg.goal, leg.ms, fresh["enabled"])
        print(f"复位 {index + 1}/{len(route.legs)}  {checked.ms} ms  "
              f"预计最小余量 {checked.clearance:.2f} mm", flush=True)
        desk_run.check_cancel(usb)
        report = desk_run._native_move(usb, fresh["q_deg"], list(leg.goal), checked.ms)
        s = report["telemetry"]
        require(s["enabled"] and s["phase"] == 5 and not s["fault"]
                and np.allclose(s["target_deg"], leg.goal, atol=.001, rtol=0), "未确认本段保持")
    return dict(report, legs=len(route.legs))
