"""Offline fault and restart cases for a recorded, disabled MOVEJ preview.

Run python -m tools.home_recovery scans.json ... > recovery.json. Each input
is an independent observation from tools.joint_home_check. No device is opened.
"""

import argparse
import json
from pathlib import Path

import numpy as np

from approach import Check, SYNC_STAGE as STAGE, STATION
from home_preview import wrist_duration_ms
from jog import require
from joint_monitor import feedback_snapshot
from tools.joint_home_check import match_live
from tools.six_loop import run
from twin_workspace import strict_loads


def observation(record):
    if "live" in record:
        snap, plan = record["snapshot"], record["live"]
    else:
        snap, plan, info = record["samples"], record["plan"], record["info"]
        require(
            info["state"] == "monitor"
            and info["fault"] == 0
            and info["motion_permitted"] is False
            and info["observed_disabled_mask"] == info["watchdog_ok_mask"] == 63,
            "主控状态异常",
        )
    match_live(snap, plan)
    require(
        feedback_snapshot(snap["samples"], snap["at"]) == snap,
        "反馈与实时规划不匹配",
    )
    return snap, plan


def exercise(model, record, axis, percent, j5_shift_deg):
    snap, plan = observation(record)
    q = np.array(plan["q_deg"])
    model.path(q, STAGE)
    options = dict(
        joints=STAGE.tolist(),
        expected_revision=STATION,
        encoder_offsets_deg=snap["encoder_offsets_deg"],
        passive=True,
        cable_limited=True,
        target_hold_ms=5000,
    )
    ms = plan["duration_ms"]
    period = plan["period_ms"]
    drop_ms = (ms * percent // 100 // period) * period
    seed = dict(at=snap["at"], q_deg=q.tolist(), revision=STATION, drive_state=[0] * 6)
    interrupted = run(
        **options,
        snapshot=seed,
        duration_ms=ms,
        drop_axis=axis,
        drop_after_joint_ms=drop_ms,
    )
    require(
        not interrupted["completed"]
        and interrupted["reason"] == "exchange"
        and interrupted["failed_move"] == "joints"
        and interrupted["failed_axis"] == axis
        and interrupted["cycles"]
        == interrupted["moves"][0]["cycles"] + drop_ms // period
        and interrupted["replies"] == interrupted["cycles"] * 6 + axis - 1,
        f"J{axis} 未在指定周期报告模拟丢包，{interrupted['reason']}",
    )
    # A new, stationary hypothetical pose. We do not model the unpowered
    # displacement, bus repair or actual drive restart.
    settled = np.array(interrupted["last_deg"])
    settled[4] += j5_shift_deg
    clearance = model.path(settled, STAGE)
    duration = wrist_duration_ms(settled, STAGE)
    fresh = dict(seed, at="synthetic_still_pose", q_deg=settled.tolist())
    resumed = run(**options, snapshot=fresh, duration_ms=duration)
    outcome = dict(
        recorded_at=snap["at"],
        initial_deg=plan["q_deg"],
        dropped_axis=axis,
        initial_duration_ms=ms,
        interrupt_ms=drop_ms,
        reason=interrupted["reason"],
        interrupted_deg=interrupted["last_deg"],
        assumed_j5_change_deg=j5_shift_deg,
        new_start_deg=resumed["start_deg"],
        new_duration_ms=duration,
        reference_clearance_mm=float(clearance),
        recovery_completed=resumed["completed"],
        recovery_error=resumed["reason"],
    )
    if resumed["completed"]:
        hold, joint = resumed["moves"]
        require(
            hold["kind"] == "hold"
            and joint["kind"] == "joints"
            and resumed["start_deg"] == settled.tolist()
            and max(abs(np.subtract(hold["start_deg"], settled))) < 1e-5
            and max(abs(np.subtract(joint["goal_deg"], STAGE))) < 1e-4
            and joint["held_ms"] == options["target_hold_ms"],
            "仿真重规划起点或终点不一致",
        )
        outcome.update(
            final_deg=joint["end_deg"],
            tcp_error_mm=joint["tcp_error_mm"],
            held_ms=joint["held_ms"],
            hold_max_error_deg=max(joint["hold_max_error_deg"]),
            trajectory_clearance_mm=resumed["clearance_mm"],
        )
    return outcome


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path, nargs="+")
    args = parser.parse_args()
    records = [strict_loads(path.read_text()) for path in args.scans]
    model = Check()
    cases = []
    for record in records:
        observation(record)
    for axis in range(1, 7):
        for index, percent in enumerate((25, 50, 75)):
            record = records[len(cases) % len(records)]
            shift = (-15, -25, -35)[(axis + index - 1) % 3]
            cases.append(exercise(model, record, axis, percent, shift))
    report = dict(
        source="offline_mujoco_mit",
        actuation=False,
        motion_permitted=False,
        goal_deg=STAGE.tolist(),
        assumptions="各案例独立，假设通信已恢复、J5 已变位且六轴停稳。失能滑动过程未建模。重力采用空载模型，编码器偏置固定。",
        cases=cases,
    )
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    return int(not all(case["recovery_completed"] for case in cases))


if __name__ == "__main__":
    raise SystemExit(main())
