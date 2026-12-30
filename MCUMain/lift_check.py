"""Compare the v9 board's fixed lift preview with the current CAD model.

Only two kinds of board queries occur here: a refreshed telemetry snapshot
and the literal read-only lift-plan. There is no motion or handoff endpoint.
"""

import ctypes as ct
from datetime import datetime
import math
import threading
import time

from commission import check_axis, check_pose, require, vector
from lift_geometry import coupler_height, sweep
from m6 import F6, FP, ROOT
from trace_path import sample_path
from twin_workspace import BARE, live_tool
from zones import ZoneChecker


class _Audit(ct.Structure):
    _fields_ = [
        ("samples", ct.c_uint),
        ("delta_deg", F6),
        ("pm_delta_deg", F6),
        ("peak_deg_s", F6),
        ("min_dz_mm", ct.c_float),
        ("max_xy_mm", ct.c_float),
        ("end_dz_mm", ct.c_float),
        ("max_backstep_mm", ct.c_float),
    ]


class _CodeAudit(ct.Structure):
    _fields_ = [
        ("samples", ct.c_uint),
        ("combinations", ct.c_uint),
        ("min_mixed_dz_mm", ct.c_float),
        ("min_dz_mm", ct.c_float),
        ("end_dz_mm", ct.c_float),
        ("max_xy_mm", ct.c_float),
        ("max_backstep_mm", ct.c_float),
    ]


def _code_audit(model, start_deg, pm_rad):
    """Use the same C routine as the standalone M6_LIFT preflight."""
    audit = ct.CDLL(str(ROOT / "build/libm6.so")).m6_lift_code_audit
    audit.argtypes = [FP, FP, ct.POINTER(_CodeAudit), ct.POINTER(F6), ct.c_uint]
    audit.restype = ct.c_char_p
    r = _CodeAudit()
    groups = (F6 * 601)()
    error = audit(F6(*start_deg), F6(*pm_rad), ct.byref(r), groups, len(groups))
    if error:
        raise ValueError(error.decode())
    require(r.samples == len(groups) and r.combinations > 0, "编码检查不完整")
    low, delta, mixed_delta = coupler_height(model, start_deg, groups, r.combinations)
    return dict(
        source="host",
        encoding="nearest",
        above_start=r.min_mixed_dz_mm >= 0,
        coupler_min_z_mm=low,
        coupler_min_dz_mm=delta,
        coupler_mixed_min_dz_mm=mixed_delta,
        **{name: getattr(r, name) for name, _ in r._fields_},
    )


def _motor_audit(plan, axes):
    """Evaluate MIT position quantization from the paired readbacks on the host."""
    audit = ct.CDLL(str(ROOT / "build/libm6.so")).m6_lift_audit
    audit.argtypes = [FP, FP, ct.POINTER(ct.c_int), FP, ct.POINTER(_Audit)]
    audit.restype = ct.c_char_p
    r = _Audit()
    pm = [a["pm_rad"] for a in axes]
    error = audit(
        F6(*plan["start_deg"]),
        F6(*pm),
        (ct.c_int * 6)(*(a["sign"] for a in axes)),
        F6(*(a["pvt_max"][0] for a in axes)),
        ct.byref(r),
    )
    if error:
        raise ValueError(error.decode())
    for j, a in enumerate(axes):
        d = plan["end_deg"][j] - plan["start_deg"][j]
        require(abs(d - r.delta_deg[j]) <= 0.01, "关节末点不符")
        require(abs(d * a["sign"] - r.pm_delta_deg[j]) <= 0.01, "电机方向不符")
    return dict(
        source="host",
        samples=r.samples,
        period_ms=5,
        pm_rad=pm,
        delta_deg=list(r.delta_deg),
        pm_delta_deg=list(r.pm_delta_deg),
        peak_deg_s=list(r.peak_deg_s),
        min_dz_mm=r.min_dz_mm,
        max_xy_mm=r.max_xy_mm,
        end_dz_mm=r.end_dz_mm,
        max_backstep_mm=r.max_backstep_mm,
    )


def _check_snapshot(s):
    require(live_tool(s) == BARE and s["estop"] is True, "需锁定主控并核对裸快换座")
    axes = s["axes"]
    require(isinstance(axes, list) and len(axes) == 6, "六轴配置不完整")
    for i, a in enumerate(axes, 1):
        require(a["ok"] is True and a["source"] == "can_readonly", "轴来源不符")
        check_axis(a, i, 9)
        ticks = a["timeout_ticks"]
        require(type(ticks) is int and 0 <= ticks <= 0xFFFFFFFF, "TIMEOUT 格式异常")
        require(max(a["mos_c"], a["motor_c"]) < 55, "温度超出本次检查范围")
    return [a["timeout_ticks"] for a in axes]


def _validate_plan(plan):
    require(
        plan.get("ok") is True
        and plan.get("source") == "can_readonly"
        and plan.get("actuation") is False
        and plan.get("duration_s") == 3
        and type(plan.get("segments")) is int
        and plan["segments"] > 0,
        "未确认板上只读抬升规划",
    )
    for k in ("start_deg", "end_deg", "start_tcp", "end_tcp"):
        vector(plan, k)
    goal = plan["start_tcp"].copy()
    goal[2] += 5
    check_pose(plan["end_tcp"], goal, 0.011)
    return goal


def _consistent(state, plan, ticks):
    require(_check_snapshot(state) == ticks, "轴参数已变化")
    for q in (state["q_deg"], [a["q_deg"] for a in state["axes"]]):
        require(
            max(abs(v - w) for v, w in zip(q, plan["start_deg"])) <= 0.15,
            "实测起点变化，请重新检查",
        )


class LiftCheck:
    def __init__(self, model):
        self.cad = ZoneChecker(model)
        self.busy = threading.Lock()

    def run(self, request, arm, usb_lock, workspace):
        if request != {}:
            raise ValueError("只接受空对象，固定检查 +5 mm")
        if not self.busy.acquire(blocking=False):
            raise ValueError("已有检查进行中")
        try:
            return self._run(arm, usb_lock, workspace)
        finally:
            self.busy.release()

    def _run(self, arm, usb_lock, workspace):
        cfg = workspace.config()
        require(cfg["ok"], "现场区域配置不可读")
        with usb_lock:
            before = arm.snapshot(fixture=True)
            ticks = _check_snapshot(before)
            try:
                t0 = time.monotonic()
                plan = arm.read("lift-plan")
                goal = _validate_plan(plan)
                require(time.monotonic() - t0 < 1.0, "板上规划回包超时")
            except (OSError, ValueError, KeyError, TypeError, OverflowError):
                arm.close()
                raise
            _consistent(before, plan, ticks)

        # Rebuild the path from the board seed, not a previous browser sample.
        # Only the board's endpoint and knot count are available for comparison.
        q0 = plan["start_deg"]
        start = sample_path(q0, BARE, "joint", q0)["end_tcp"]
        check_pose(start, plan["start_tcp"])
        trace = sample_path(
            q0, BARE, "line", [*start[:2], start[2] + 5], max_step_deg=0.04
        )
        qs = trace["q_deg"]
        error = max(abs(a - b) for a, b in zip(qs[-1], plan["end_deg"]))
        require(
            trace["segments"] == plan["segments"]
            and error <= 0.01
            and 0 < trace["duration_s"] <= plan["duration_s"],
            "板上与本地直线末点、用时或分段不符",
        )
        check_pose(trace["end_tcp"], goal, 0.011)
        audit = _motor_audit(plan, before["axes"])
        codes = _code_audit(self.cad.model, q0, audit["pm_rad"])
        links = sweep(self.cad.model, qs)
        xy = [self.cad.positions(q, BARE)[-1][:2] for q in qs]
        zone = self.cad.check(cfg["spec"], qs, BARE) if cfg["revision"] else None
        with usb_lock:
            after = arm.snapshot(fixture=True)
            _consistent(after, plan, ticks)
            for a, b in zip(before["axes"], after["axes"]):
                pm_change = a["sign"] * math.degrees(b["pm_rad"] - a["pm_rad"])
                joint_change = b["q_deg"] - a["q_deg"]
                require(
                    abs(pm_change) <= 0.15 and abs(pm_change - joint_change) <= 0.15,
                    "前后电机位置与关节反馈不一致",
                )
        require(cfg == workspace.config(), "现场区域已变化")
        return dict(
            ok=True,
            source="can_readonly",
            api=9,
            actuation=False,
            checked_at=datetime.now().astimezone().isoformat(timespec="seconds"),
            plan=plan,
            motor_audit=audit,
            code_audit=codes,
            samples=len(qs),
            endpoint_error_deg=error,
            max_tcp_xy_mm=max(math.dist(p, xy[0]) for p in xy),
            links=links,
            zone_revision=cfg["revision"],
            zone_check=zone,
            timeout_ticks=ticks,
            drive_state=after["drive_state"],
            clearance_confirmed=False,
            note="只读定姿几何采样。最低点为相对底座的模型坐标，未测量接触、承重、线缆、制动及自碰。",
        )
