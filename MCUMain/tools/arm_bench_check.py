"""Offline six-axis sweep and fault coverage from a disabled M6 snapshot."""

import argparse
import json
from pathlib import Path
from math import dist

from approach import STAGE, STATION
from bench_feedback import analyze, validate_snapshot
from jog import require
from protocol_v1_planner import forward
from tools.jog_feedback_check import compare_feedback
from tools.six_loop import run
from twin_workspace import BARE, strict_loads


def displacement(q, axis, error):
    """Geometric sensitivity only, assuming one output angle is in error."""
    tip = forward(q, BARE)[:3]
    offsets = []
    for sign in (-1, 1):
        other = q.copy()
        other[axis - 1] += sign * error
        offsets.append(dist(tip, forward(other, BARE)[:3]))
    return max(offsets)


def sweep(snapshot, rows):
    validate_snapshot(snapshot)
    require(
        snapshot["revision"] == STATION and analyze(rows) == snapshot["observation"],
        "快照与六轴观测不符",
    )
    start = snapshot["q_deg"]
    first = dict(snapshot, q_deg=[a["q_deg"] for a in rows[0]["axes"]])
    velocity = compare_feedback(
        dict(
            start=first,
            end=snapshot,
            seconds=[r["t"] for r in rows],
            axes=[r["axes"] for r in rows],
        ),
        [],
    )
    report = dict(
        source="offline_axis_sweep",
        actuation=False,
        motion_permitted=False,
        measured_at=snapshot["at"],
        phase=snapshot["phase"],
        start_deg=start,
        velocity=velocity,
        axes=[],
        all_simulated_checks_passed=True,
    )
    for i in range(6):
        axis = i + 1
        record = dict(
            axis=axis,
            observation=snapshot["observation"]["axes"][i],
            sensitivity_mm=[
                dict(
                    error_deg=err,
                    start=displacement(start, axis, err),
                    stage=displacement(STAGE.tolist(), axis, err),
                )
                for err in (0.45, 2.0)
            ],
            trials=[],
        )
        for delta in (-10, 10):
            goal = start.copy()
            goal[i] += delta
            trial = run(
                snapshot=snapshot,
                expected_revision=STATION,
                joints=goal,
                duration_ms=6000,
                passive=True,
                return_home=True,
            )
            ok = (
                trial["completed"]
                and trial["replies"] == trial["cycles"] * 6
                and [m["kind"] for m in trial["moves"]] == ["hold", "joints", "return"]
            )
            if ok:
                out = trial["moves"][1]["end_deg"]
                back = trial["moves"][2]["end_deg"]
                ok = (
                    max(abs(a - b) for a, b in zip(out, goal, strict=True)) < 0.1
                    and max(abs(a - b) for a, b in zip(back, start, strict=True)) < 0.1
                )
            record["trials"].append(dict(delta_deg=delta, passed=ok, simulation=trial))
            report["all_simulated_checks_passed"] &= ok
        lost = run(
            snapshot=snapshot,
            expected_revision=STATION,
            joints=STAGE.tolist(),
            duration_ms=30000,
            passive=True,
            drop_axis=axis,
        )
        record["lost_reply_detected"] = (
            not lost["completed"]
            and lost["reason"] == "exchange"
            and lost["failed_axis"] == axis
            and lost["cycles"] == 0
            and lost["replies"] == i
        )
        report["all_simulated_checks_passed"] &= record["lost_reply_detected"]
        report["axes"].append(record)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    snap = strict_loads(args.snapshot.read_text())
    scans = [
        strict_loads(line)
        for line in args.snapshot.with_suffix(".jsonl").read_text().splitlines()
    ]
    result = sweep(snap, scans)
    with args.out.open("x") as f:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2), file=f)
    for a in result["axes"]:
        print(
            "J%d" % a["axis"],
            "±10° 仿真",
            [t["passed"] for t in a["trials"]],
            "丢包检出",
            a["lost_reply_detected"],
            "临时复位姿态下单轴误差 0.45° 和 2° 对应的末端变化量 mm",
            [round(x["stage"], 3) for x in a["sensitivity_mm"]],
        )
    print(
        "静止速度代入虚拟保持检查，未通过",
        result["velocity"]["rejected"],
        "/",
        len(scans),
    )
    raise SystemExit(0 if result["all_simulated_checks_passed"] else 1)
