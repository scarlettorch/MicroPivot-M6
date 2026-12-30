"""Transfer one reviewed, fixed excursion between two local applications.

No USB or run command here. The web service runs with read-only firmware.
The separate, hold-to-run fixture panel rechecks its own fresh preflight.
"""

import math
from pathlib import Path
import time
from uuid import uuid4

import mujoco as mj
import numpy as np

from commission import check_axis
from m6 import ROOT
from planning import rotation, vector
from trace_path import sample_path
from twin_workspace import BARE, FILE, atomic_json, load_zones, strict_loads
from zones import ZoneChecker

PROFILE = "j2-unloaded-150mdeg-return-800ms"
LIFETIME = 900
START_TOLERANCE = 0.12


def _now():
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def _boot():
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


def excursion(q, tool):
    """Preview motor/fixture.c::fixture_delta at 5 ms, including the return."""
    if tool != BARE:
        raise ValueError("fixture_locked")
    start = vector(q, 6, 180)
    qs = []
    for ms in range(0, 801, 5):
        t = min(ms, 800 - ms) / 400
        row = start.copy()
        row[1] += 0.15 * t * t * (3 - 2 * t)
        qs.append(row)
    peak = sample_path(start, tool, "joint", qs[80])
    return dict(q_deg=qs, peak_index=80, end_tcp=peak["end_tcp"], duration_s=0.8)


def check_excursion(checker, spec, trace):
    # The MCU samples once more before anchoring the motion. Bound that
    # change (.12 deg) plus the per-axis feedback windows (.12/.30 deg).
    # This does not account for stopping distance or post-fault motion.
    pad = float(max(checker.reach @ np.radians([0.24, 0.42, 0.24, 0.24, 0.24, 0.24])))
    checked = checker.check(spec, trace["q_deg"], BARE)
    checked["window_mm"] = pad
    checked["clearance_mm"] -= pad
    if checked["clearance_mm"] <= 0:
        checked.update(
            ok=False, reason="bounds" if checked["zone"] == "bounds" else "keepout"
        )
    return checked


def fixture_issues(state, model):
    """Explain the software checks, never infer physical clearance or support."""
    issues = []
    if state.get("estop") is not True:
        issues.append("主控未锁定")
    if state.get("tool") != BARE:
        issues.append("工具参数不符")
    if vector(state["tcp"], 6, 2000)[2] < 50:
        issues.append("模型 TCP 高度低于工装下限 50 mm")
    axes = state.get("axes")
    if not isinstance(axes, list) or len(axes) != 6:
        return issues + ["缺少六轴复读结果"]
    q = vector(state["q_deg"], 6, 180)
    effort = vector(state["effort_nm"], 6, 28)
    limits = np.degrees(model.jnt_range[:, 1]).round(5)
    timeout = []
    for i, a in enumerate(axes):
        label = f"J{i + 1}"
        if (
            not isinstance(a, dict)
            or a.get("ok") is not True
            or a.get("source") != "can_readonly"
        ):
            issues.append(f"{label} 缺少只读反馈")
            continue
        try:
            check_axis(a, i + 1, 9)
        except (KeyError, ValueError, TypeError, OverflowError):
            issues.append(f"{label} 参数、失能状态或反馈不符")
            continue
        if type(a.get("timeout_ticks")) is not int or a["timeout_ticks"] != 2000:
            timeout.append(label)
        if max(abs(q[i]), abs(a["q_deg"])) >= limits[i] - 2:
            issues.append(f"{label} 距模型限位不足或等于 2°")
        if abs(q[i] - a["q_deg"]) > START_TOLERANCE:
            issues.append(f"{label} 复读角度变化过大")
        if max(abs(effort[i]), abs(a["effort_nm"])) > 0.35:
            issues.append(f"{label} 转矩反馈超过 0.35 N·m")
        if max(a["mos_c"], a["motor_c"]) >= 55:
            issues.append(f"{label} 温度达到 55 °C")
        if abs(a["pm_rad"]) >= 12:
            issues.append(f"{label} PM 超出工装范围")
    if timeout:
        group = "六轴" if len(timeout) == 6 else "、".join(timeout)
        issues.append(f"{group} TIMEOUT 未确认为 2000 计数")
    return issues


def close_to(q, start):
    return (
        max(abs(a - b) for a, b in zip(vector(q, 6, 180), vector(start, 6, 180)))
        <= START_TOLERANCE
    )


def _job(path):
    return path.with_name("j2-target.json")


def stage(path, config, start):
    atomic_json(
        _job(path),
        dict(
            profile=PROFILE,
            config=config,
            start_deg=start,
            boot=_boot(),
            created=_now(),
        ),
    )


def _stamp(path):
    s = path.stat()
    return (s.st_dev, s.st_ino, s.st_ctime_ns, s.st_mtime_ns, s.st_size)


class FixtureTwin:
    def __init__(self, path=FILE):
        self.path = Path(path)
        self.ticket = _job(self.path)
        self.claimed = False
        try:
            self.stamps = _stamp(self.path), _stamp(self.ticket)
            self.config = load_zones(self.path)
            job = strict_loads(self.ticket.read_text(encoding="utf-8"))
            if (
                not isinstance(job, dict)
                or set(job) != {"profile", "config", "start_deg", "boot", "created"}
                or job["boot"] != _boot()
                or job["profile"] != PROFILE
                or job["config"] != self.config
                or type(job["created"]) not in (int, float)
            ):
                raise ValueError
            self.start = vector(job["start_deg"], 6, 180)
            self.created = job["created"]
            if not self.unchanged():
                raise ValueError
        except (
            OSError,
            ValueError,
            TypeError,
            KeyError,
            OverflowError,
            RecursionError,
        ) as exc:
            raise ValueError("未找到与当前区域匹配的有效孪生目标，禁止试验。") from exc
        self.checker = ZoneChecker(mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml")))

    def unchanged(self):
        # Subtracting floating timestamps can round a full lifetime down.
        if not self.created <= _now() < self.created + LIFETIME:
            return False
        if self.stamps[0] != _stamp(self.path):
            return False
        if self.claimed:
            return not _job(self.path).exists()
        return self.stamps[1] == _stamp(self.ticket)

    def verify(self, q, tcp):
        if self.claimed or not self.unchanged() or not close_to(q, self.start):
            raise ValueError("起点偏离孪生目标、目标过期或区域已变化")
        tcp = vector(tcp, 6, 2000)
        tip = self.checker.positions(q, BARE)[-1]
        frame = self.checker.data.xmat[self.checker.flange].reshape(3, 3)
        if (
            tcp[2] < 50
            or math.dist(tip, tcp[:3]) > 0.01
            or not np.allclose(frame, rotation(tcp[3:]), atol=2e-5)
        ):
            raise ValueError("预检位姿与裸快换座模型不符或过低")
        trace = excursion(q, BARE)
        check = check_excursion(self.checker, self.config["spec"], trace)
        if not check["ok"] or not self.unchanged():
            raise ValueError("工装路径受限或区域已变化")
        # Claim this exact inode once. Reopening the panel needs a new target.
        claimed = self.ticket.with_name(".j2-" + uuid4().hex)
        self.ticket.rename(claimed)
        self.ticket = claimed
        self.claimed = True
        try:
            actual = _stamp(claimed)
            if (
                actual[:2] != self.stamps[1][:2]
                or actual[3:] != self.stamps[1][3:]
                or strict_loads(claimed.read_text())
                != dict(
                    profile=PROFILE,
                    config=self.config,
                    start_deg=self.start,
                    boot=_boot(),
                    created=self.created,
                )
            ):
                raise ValueError("孪生目标已替换")
            self.stamps = (self.stamps[0], actual)
            if not self.unchanged():
                raise ValueError("区域或目标已变化")
        finally:
            # A consumed ticket is never read again. During hold, compare the
            # zone stamp, expiry and absence of a replacement ticket only.
            claimed.unlink(missing_ok=True)
        return (
            f"区域 {self.config['revision'][:8]}　J2 峰值目标 {trace['q_deg'][80][1]:.3f}°"
            f"　模型余量 {check['clearance_mm']:.2f} mm"
        )
