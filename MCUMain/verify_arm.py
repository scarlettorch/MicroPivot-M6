"""One-shot, read-only v13 diagnostics. No power, timeout write or motion API."""

from datetime import datetime
import json
import math
from pathlib import Path
import threading
import time

from commission import WRIST_DEVICE, check_axis, check_pose, feedback, require, vector
from drive_timeout import BenchFeedbackError, TICKS, inspect_or_apply
from m6 import ROOT
from planning import numbers, vector as pose_vector
from trace_path import sample_path
from twin_workspace import BARE, atomic_json, live_tool
from zones import ZoneChecker

SAMPLES = 61
PERIOD_S = 0.05
READS = frozenset(
    {
        "info",
        "timeout-status",
        "state",
        "bench-cycle19",
        *(f"axis {n}" for n in range(1, 7)),
    }
)


def _now():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


class _BenchReads:
    """Constrain the shared maintenance client to its query-only commands."""

    def __init__(self, usb):
        self._usb = usb
        self.port = usb.port

    def command(self, cmd):
        require(cmd in READS, "自检拒绝非诊断请求")
        r = self._usb.command(cmd)
        if cmd == "state" and r.get("ok") is True:
            _check_state(r)
        return r


def _check_state(s):
    require(
        s.get("ok") is True
        and s.get("estop") is True
        and s.get("actuation", False) is False
        and live_tool(dict(s, api=9)) == BARE,
        "需主控锁定、六轴静止失能、裸快换座",
    )
    vector(s, "tcp")
    for i, row in enumerate(
        zip(
            vector(s, "drive_state"),
            vector(s, "velocity_rad_s"),
            vector(s, "effort_nm"),
        ),
        1,
    ):
        feedback(i, *row)


def _span(rows):
    values = [max(a) - min(a) for a in zip(*rows, strict=True)]
    require(max(values) <= 0.15, f"J{values.index(max(values)) + 1} 读数极差超过 0.15°")
    return values


def _fk(q):
    return sample_path(q, BARE, "joint", q)["end_tcp"]


def _plan(usb, seed, dz, log, checker, cfg, *, rpy_deg=None, xy_mm=None):
    """Check a board answer, including every IK candidate, without fallback."""
    target = seed["tcp"].copy()
    target[2] += dz
    if xy_mm is not None:
        target[:2] = pose_vector(xy_mm, 2, 2000)
    if rpy_deg is not None:
        target[3:] = pose_vector(rpy_deg, 3, 180)
    entry = dict(dz_mm=dz, goal=target)
    log.append(entry)
    summary = dict(
        dz_mm=dz,
        line_ok=False,
        error=None,
        delta_deg=None,
        solutions=0,
        zone_check=None,
    )
    for verb in ("solutions", "plan-line"):
        require(not usb.port.in_waiting, "存在未请求的主控回包")
        before = time.monotonic()
        r = usb.command(verb + " " + numbers(target))
        json.dumps(r, allow_nan=False)
        entry[verb] = r
        require(time.monotonic() - before < 1, "主控求解回包超时")
        # A geometric rejection is a valid negative result. Never reinterpret
        # a CAN error, malformed response or lost lock as a geometric rejection.
        errors = ("ik_failed",) if verb == "solutions" else ("line_failed", "duration")
        if (
            type(r) is dict
            and set(r) == {"ok", "error"}
            and r["ok"] is False
            and r["error"] in errors
        ):
            return dict(summary, error=r["error"])
        require(
            r.get("ok") is True
            and r.get("actuation") is False
            and r.get("source") == "can_readonly"
            and not r.get("error")
            and not r.get("fault"),
            "主控求解异常",
        )
        start = vector(r, "start_deg")
        _span([seed["q_deg"], start])
        if verb == "solutions":
            solutions = r["solutions_deg"]
            require(
                type(solutions) is list and 1 <= len(solutions) <= 8, "候选解数量异常"
            )
            for q in solutions:
                check_pose(_fk(q), target, 0.011)
            summary.update(
                solutions=len(solutions),
                delta_deg=[a - b for a, b in zip(solutions[0], start)],
            )
            continue
        end = vector(r, "end_deg")
        check_pose(_fk(start), vector(r, "start_tcp"))
        check_pose(_fk(end), vector(r, "end_tcp"))
        check_pose(r["end_tcp"], target, 0.011)
        trace = sample_path(start, BARE, "line", target)
        require(
            type(r["segments"]) is int
            and r["segments"] == trace["segments"]
            and type(r["duration_s"]) in (float, int)
            and 0 < r["duration_s"] <= 120
            and abs(r["duration_s"] - trace["duration_s"]) <= 0.01
            and max(abs(a - b) for a, b in zip(end, trace["q_deg"][-1])) <= 0.01,
            "主控和本地直线路径不符",
        )
        summary.update(line_ok=True, delta_deg=[a - b for a, b in zip(end, start)])
        if cfg["revision"] is not None:
            summary["zone_check"] = checker.check(cfg["spec"], trace["q_deg"], BARE)
    return summary


class ArmVerification:
    """Use the mirror's serial owner. Interleave monitoring between samples."""

    def __init__(self, model, directory=ROOT / "build/readings"):
        self.busy = threading.Lock()
        self.directory = Path(directory)
        self.checker = ZoneChecker(model)

    def run(self, request, arm, lock, workspace):
        if request != {} or type(request) is not dict:
            raise ValueError("自检只接受空对象")
        if Path(arm.device) != WRIST_DEVICE:
            raise ValueError("仅支持已登记的 v13 主控")
        if not self.busy.acquire(blocking=False):
            raise ValueError("已有实机自检进行中")
        try:
            stamp = datetime.now().astimezone()
            path = self.directory / stamp.strftime("verify-%Y%m%d-%H%M%S-%f.json")
            result = dict(
                ok=False,
                actuation=False,
                motion_permitted=False,
                report_file=path.name,
                started_at=stamp.isoformat(),
                unverified=[
                    "joint_calibration",
                    "restraint",
                    "power_cutoff",
                    "load_transfer",
                    "loaded_stop",
                    "six_axis_actuation",
                ],
            )
            raw = dict(samples=[], plans=[], diagnostic=dict(log=[]))
            try:
                self._verify(arm, lock, workspace, result, raw)
                result["ok"] = True
            except (
                ValueError,
                TypeError,
                OverflowError,
                KeyError,
                OSError,
                AttributeError,
                RecursionError,
            ) as exc:
                result["error"] = str(exc)[:180] or "诊断失败"
                if isinstance(exc, BenchFeedbackError) and exc.detail:
                    result["feedback"] = exc.detail
            result["checked_at"] = _now()
            atomic_json(path, dict(summary=result, evidence=raw))
            return result
        finally:
            self.busy.release()

    def _verify(self, arm, lock, workspace, result, raw):
        cfg = workspace.config()
        require(cfg["ok"] is True, "工作区文件读取失败")
        result["zone_revision"] = cfg["revision"]
        usb = None
        angles = []
        temps = [0] * 6
        speed = [0.0] * 6
        effort = [0.0] * 6
        pm = []
        start = time.monotonic()

        def track(state, axes):
            # STATE and the six detail replies are different acquisitions.
            # Include both, and all sweeps around the timing run, in extrema.
            _check_state(state)
            require(len(axes) == 6, "轴数不符")
            for i, a in enumerate(axes):
                check_axis(a, i + 1, 9)
                require(
                    a["source"] == "can_readonly" and a["ok"] is True, "轴数据来源异常"
                )
                require(
                    type(a["timeout_ticks"]) is int and a["timeout_ticks"] == TICKS,
                    f"J{i + 1} TIMEOUT 不是 100 ms，未修改",
                )
                temps[i] = max(temps[i], a["mos_c"], a["motor_c"])
                require(temps[i] < 55, f"J{i + 1} 温度超出诊断范围")
                speed[i] = max(
                    speed[i], abs(state["velocity_rad_s"][i]), abs(a["velocity_rad_s"])
                )
                effort[i] = max(
                    effort[i], abs(state["effort_nm"][i]), abs(a["effort_nm"])
                )
            angles.extend((state["q_deg"], [a["q_deg"] for a in axes]))
            pm.append([math.degrees(a["pm_rad"]) for a in axes])
            _span(angles)
            _span(pm)

        def sample():
            nonlocal usb
            if usb is not None:
                require(
                    arm.usb is usb and not usb.port.in_waiting,
                    "USB 会话中断或回包未清空",
                )
            before = time.monotonic()
            s = arm.snapshot(fixture=True, locked_wrist=True)
            require(time.monotonic() - before < 0.25, "采样迟到")
            require(s.get("ok") is True, str(s.get("error", "采样失败")))
            require(
                s["api"] == 9
                and s["firmware"] == "wrist-v13"
                and s["wrist_phase"] == "locked",
                "v13 不在初始锁定状态",
            )
            if usb is None:
                usb = arm.usb
            require(
                usb is not None and usb is arm.usb and not usb.port.in_waiting,
                "USB 会话变化或有多余数据",
            )
            track(s, s["axes"])
            require(0 <= s["fk_error_mm"] <= 0.01, "正解位置复核异常")
            json.dumps(s, allow_nan=False)
            raw["samples"].append(dict(s, received_at=_now()))
            return s

        for i in range(SAMPLES):
            if i:
                time.sleep(PERIOD_S)
            require(time.monotonic() - start < 12, "整轮自检超时")
            with lock:
                state = sample()
                if i == 0:
                    result["firmware"] = state["firmware"]
                    inspect_or_apply(
                        _BenchReads(usb),
                        raw["diagnostic"],
                        apply=False,
                        bench=True,
                        wrist=True,
                    )
                    result["bench"] = raw["diagnostic"]["bench"]
                    axes = []
                    for row in raw["diagnostic"]["log"]:
                        if row["command"].startswith("axis "):
                            axes.append(row["reply"])
                        elif row["command"] == "state":
                            track(row["reply"], axes)
                            axes = []
                if i == SAMPLES - 2:
                    result["plans"] = [
                        _plan(usb, state, dz, raw["plans"], self.checker, cfg)
                        for dz in (1, 5)
                    ]
        samples = raw["samples"]
        require(
            any(s["q_deg"] != state["q_deg"] for s in samples), "无法确认关节反馈在刷新"
        )
        require(time.monotonic() - start < 12, "整轮自检超时")
        require(cfg == workspace.config(), "现场区域在检查中发生变化")
        result.update(
            samples=len(samples),
            q_deg=state["q_deg"],
            tcp=state["tcp"],
            drive_state=state["drive_state"],
            timeout_ticks=[a["timeout_ticks"] for a in state["axes"]],
            max_fk_error_mm=max(s["fk_error_mm"] for s in samples),
            max_temp_c=temps,
            span_deg=_span(angles),
            pm_span_deg=_span(pm),
            peak_speed_rad_s=speed,
            peak_effort_nm=effort,
        )
