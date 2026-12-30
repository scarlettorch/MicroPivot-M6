"""试验后的整机只读复核。一次独占会话，不续期、不复位、不向电机发送目标。"""

import argparse
from contextlib import closing
from datetime import datetime
import json
import math
import sys
import time

import mujoco as mj
import numpy as np

from commission import SIGNS, WRIST_DEVICE, check_pose, number, require, vector
from lift_check import _check_snapshot
from m6 import ROOT, USB
from model.generate import OFFSETS
from planning import rotation, rpy
from twin_workspace import atomic_json
from verify_arm import _check_state, _fk, _plan, _span
from wrist_trace import QUERIES, read_records, signed_peaks, terminal


class ReadOnly:
    """Allow only this tool's literal reads and numeric board previews."""

    READS = QUERIES | {"state", "lift-audit", *(f"axis {i}" for i in range(1, 7))}

    def __init__(self, usb):
        self.usb = usb
        self.port = usb.port
        self.deadline = time.monotonic() + 5.0

    def command(self, cmd):
        if cmd not in self.READS:
            words = cmd.split(" ")
            require(
                len(words) == 7
                and words[0] in ("solutions", "plan-line")
                and cmd.isascii()
                and cmd.isprintable(),
                "拒绝非诊断请求",
            )
            require(
                all(
                    abs(float(v)) <= limit
                    for v, limit in zip(words[1:], (10000, 10000, 10000, 360, 360, 360))
                ),
                "预演目标不符",
            )
        require(not self.port.in_waiting, "串口有未请求的回包")
        start = time.monotonic()
        require(start < self.deadline, "复核超时")
        reply = self.usb.command(cmd)
        require(time.monotonic() - start < 1, "复核回包超时")
        require(type(reply) is dict, "回包格式不符")
        json.dumps(reply, allow_nan=False)
        if cmd != "info":
            require(reply.get("actuation", False) is False, "回包能力不符")
        return reply


def sample(usb, cell):
    state = usb.command("state")
    _check_state(state)
    q = vector(state, "q_deg")
    check_pose(_fk(q), vector(state, "tcp"))
    geometry = cell.verify(q, state["tcp"])
    axes = []
    for i in range(1, 7):
        axis = usb.command(f"axis {i}")
        require(not axis.get("fault") and not axis.get("error"), f"J{i} 反馈异常")
        require(axis.get("drive_state") == 0, f"J{i} 未确认失能")
        axes.append(axis)
    ticks = _check_snapshot(dict(state, axes=axes, api=9))
    require(ticks == [2000] * 6, "TIMEOUT 变化，未写入")
    _span([q, [a["q_deg"] for a in axes]])
    return dict(
        at=datetime.now().astimezone().isoformat(),
        state=state,
        axes=axes,
        geometry=geometry,
    )


def audit(usb, model, state):
    """Check the board's 5 mm fixed lift and its unloaded static model."""
    reply = usb.command("lift-audit")
    if reply in (
        {"ok": False, "error": "line_failed"},
        {"ok": False, "error": "duration"},
    ):
        return reply
    require(
        reply.get("ok") is True
        and reply.get("actuation") is False
        and reply.get("source") == "timeout_setup"
        and reply.get("samples") == 601
        and reply.get("period_ms") == 5
        and reply.get("timeout_ticks") == [2000] * 6,
        "板上抬升审查异常",
    )
    start = vector(reply, "start_deg")
    _span([state["q_deg"], start])
    delta = vector(reply, "delta_deg")
    motor = vector(reply, "pm_delta_deg")
    require(
        max(abs(a * s - b) for a, s, b in zip(delta, SIGNS, motor)) < 0.0001,
        "关节方向与 PM 方向不符",
    )
    require(
        min(vector(reply, "peak_deg_s")) >= 0
        and all(
            number(reply.get(k))
            for k in ("min_dz_mm", "max_xy_mm", "end_dz_mm", "max_backstep_mm")
        ),
        "缺少量化审查结果",
    )
    end = _fk([a + b for a, b in zip(start, delta)])
    expected = _fk(start)
    expected[2] += 5
    check_pose(end, expected, 0.011)
    data = mj.MjData(model)
    data.qpos[:] = np.radians(start)
    mj.mj_forward(model, data)
    predicted = vector(reply, "estimated_free_arm_nm")
    error = float(np.max(np.abs(data.qfrc_bias - predicted)))
    require(error < 0.001, "主控与本机裸臂重力模型不一致")
    return dict(reply, gravity_model_error_nm=error)


def reach_bound(goal):
    """Necessary reach condition for the bare M6, not an IK solver.

    In the CAD chain J2/J3 leave local Y unchanged, as does J5. Combine
    the two sets of lateral offsets separately on either side of J4.
    """
    base_z = OFFSETS[0][2] + OFFSETS[1][2]
    reach = (
        sum(p[2] for p in OFFSETS[2:5])
        + abs(sum(p[1] for p in OFFSETS[1:4]))
        + abs(sum(p[1] for p in OFFSETS[4:6]))
    )
    axis = rotation(goal[3:])[:, 2]
    tcp_offset = OFFSETS[5][2] + OFFSETS[6][2]
    wrist = np.array(goal[:3]) - axis * tcp_offset - [0, 0, base_z]
    needed = float(np.linalg.norm(wrist))
    return dict(
        wrist_distance_mm=needed,
        upper_bound_mm=reach,
        excess_mm=max(0.0, needed - reach),
        from_down_deg=math.degrees(math.acos(float(np.clip(-axis[2], -1, 1)))),
    )


def poses(seed):
    angles = seed["tcp"][3:]
    rot = rotation(angles)
    yield "keep", 1, angles
    yield "keep", 5, angles
    for angle, name in ((5, "local_y_plus_5"), (-5, "local_y_minus_5")):
        yield name, 5, rpy(rot @ rotation([0, angle, 0]))
    yield "down_keep_yaw", 5, [180, 0, angles[2]]
    # Tilt away from vertical in the radial plane. Retain the projection
    # of tool X to avoid an arbitrary spin. The board checks the full pose.
    x, y = seed["tcp"][:2]
    if math.hypot(x, y) < 1e-6:
        return
    az = math.degrees(math.atan2(y, x))
    for tilt in (9, 10, 15):
        z = rotation([180, -tilt, az])[:, 2]
        side = np.cross(z, rot[:, 0])
        if np.linalg.norm(side) < 1e-6:
            continue
        side /= np.linalg.norm(side)
        frame = np.column_stack([np.cross(side, z), side, z])
        yield f"radial_{tilt}", 5, rpy(frame)


def review(port, cell, report, *, expected=None):
    usb = ReadOnly(port)
    info, result = terminal(usb)
    report.update(info=info, wrist_result=result)
    require(info.get("lift_audit") is True, "主控未提供抬升审查")
    if expected is not None:
        require(
            all(result.get(k) == v for k, v in expected.items()),
            "主控结果与本轮面板记录不符",
        )
    require(
        result["reason"] in ("complete", "response_unresolved"),
        "仅复核已完成并失能的保持、往返或响应不足，其他故障保留原状",
    )
    frames = read_records(usb, info, result)
    report.update(trace=frames, peaks_deg=signed_peaks(frames))
    peak = report["peaks_deg"]["xout_from_xout0"]["positive"]
    require(abs(peak - result["peak_deg"]) < 0.00002, "逐周期记录与主控正向峰值不符")
    scans, evidence, plans = [], [], []
    report.update(
        scans=scans,
        evidence=evidence,
        plans=plans,
        zone_revision=cell.config["revision"],
    )
    scans.append(sample(usb, cell))
    seed = scans[0]["state"]
    report["lift_audit"] = audit(usb, cell.checker.model, seed)
    for name, dz, orientation in poses(seed):
        cell.check()
        line = _plan(
            usb, seed, dz, evidence, cell.checker, cell.config, rpy_deg=orientation
        )
        line.update(orientation=name, goal=evidence[-1]["goal"])
        line["reach"] = reach_bound(line["goal"])
        require(
            not line["solutions"] or line["reach"]["excess_mm"] <= 0.011,
            "板上逆解超过模型几何上界",
        )
        if line["line_ok"]:
            line["duration_s"] = evidence[-1]["plan-line"]["duration_s"]
            line["largest_change_deg"] = max(map(abs, line["delta_deg"]))
        plans.append(line)
    scans.append(sample(usb, cell))
    _span(
        [
            q
            for s in scans
            for q in (s["state"]["q_deg"], [a["q_deg"] for a in s["axes"]])
        ]
    )
    _span([[math.degrees(a["pm_rad"]) for a in s["axes"]] for s in scans])
    cell.check()
    require(
        terminal(usb) == (info, result) and not usb.port.in_waiting,
        "主控状态、试验结果或串口状态已变化",
    )
    report["review_complete"] = True


def collect(cell, *, expected=None, panel_report=None):
    now = datetime.now().astimezone()
    path = ROOT / "build/readings" / now.strftime("arm-review-%Y%m%d-%H%M%S-%f.json")
    report = dict(
        started_at=now.isoformat(),
        review_complete=False,
        actuation=False,
        motion_permitted=False,
    )
    if panel_report is not None:
        report["panel_report"] = panel_report.name
    try:
        cell.check()
        usb = USB(str(WRIST_DEVICE))
        with closing(usb.port):
            review(usb, cell, report, expected=expected)
    except (
        ValueError,
        OSError,
        KeyError,
        TypeError,
        AttributeError,
        OverflowError,
    ) as exc:
        report["error"] = str(exc)
    report["ended_at"] = datetime.now().astimezone().isoformat()
    atomic_json(path, report)
    return path, report


def main(argv=None):
    from j6_panel import Workcell

    argparse.ArgumentParser(description=__doc__).parse_args(argv)
    try:
        path, report = collect(Workcell())
    except (OSError, ValueError, OverflowError, RecursionError) as exc:
        print(f"复核中止，{exc}", file=sys.stderr)
        return 1
    print(path)
    if not report["review_complete"]:
        print("复核中止，" + report["error"], file=sys.stderr)
        return 1
    print(
        "仅完成读数和预演，未执行运动。主控试验结果", report["wrist_result"]["reason"]
    )
    print("两次复读六轴均已失能，TIMEOUT 均为 100 ms。")
    for row in report["plans"]:
        z = row["zone_check"]
        status = row["error"] or ("模型区域通过" if z and z["ok"] else "模型区域未通过")
        print(
            row["dz_mm"], "mm", row["orientation"], row["solutions"], "组逆解", status
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
