"""Replay a disabled J5 start against jog_app.c on the host's fake CAN bus."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import subprocess
import tempfile

from bench_feedback import analyze, validate_snapshot
from jog import J5_ENTRY_OFFSET_DEG, J5_ENTRY_STATION, j5_sweep_start, require
from tests.test_jog_firmware import build_mock
from tools.j5_compare import compare
from twin_workspace import strict_loads


def replay_prefix(trace, rows):
    """Apply a recorded forward displacement to each stationary PM origin.

    All three motor deltas in the trace have already been signed and are
    relative to the same PM register read just before enable. MIT is checked
    separately at rest. Do not re-zero the fixed wrist reference.
    """
    info = trace["info"]
    limit = compare(trace)["recorded_entry_limit_deg"]
    ticks = trace["samples"]
    # The last attempted command may have failed before XOUT was read.
    # Keep the fault in the report. Never use a zero-filled row as motion.
    unpaired = None
    if (
        ticks
        and info["phase"] == "fault"
        and ticks[-1]["n"] == info["cycles"]
        and not ticks[-1]["mask"] & 16
    ):
        unpaired = ticks[-1]["ms"]
        ticks = ticks[:-1]
    require(
        ticks
        and info.get("glide") is True
        and info.get("advance") is True
        and info.get("entry_guard") is True
        and info.get("drive_trace") is True
        and info.get("zone_revision") == J5_ENTRY_STATION
        and any(t["ref"] > 0 for t in ticks)
        and all(t["mask"] & 16 and t["ref"] >= 0 for t in ticks),
        "需要同一工位 J5 正向复位段的有效回包",
    )
    results = []
    for row in rows:
        a = row["axes"][4]
        require(
            row["info"].get("entry_limit_deg", row["info"].get("gap_limit_deg"))
            == limit
            and row["info"].get("drive_trace") is True,
            "记录和当前固件的门限或回包格式不同",
        )
        pm, mit = [
            a["q_deg"] + math.degrees(a[key]) - J5_ENTRY_OFFSET_DEG
            for key in ("pm_rad", "mit_rad")
        ]
        first = None
        if max(abs(pm), abs(mit)) > limit:
            first = "before_motion"
        else:
            for tick in ticks:
                if any(abs(pm + tick["out"][4] - dp) > limit for dp in tick["drive"]):
                    first = tick["ms"]
                    break
        results.append(dict(pm_start_deg=pm, mit_start_deg=mit, first_over_ms=first))
    times = [r["first_over_ms"] for r in results if type(r["first_over_ms"]) is int]
    return dict(
        note="仅假设上次正向段的相对位移逐帧重现。仅检查跨段差，不预测实际响应或未记录部分。",
        limit_deg=limit,
        last_recorded_ms=ticks[-1]["ms"],
        unpaired_fault_ms=unpaired,
        recorded_reason=info["reason"],
        before_motion=sum(r["first_over_ms"] == "before_motion" for r in results),
        crossed_in_prefix=len(times),
        first_over_range_ms=[min(times), max(times)] if times else None,
        rows=results,
    )


def replay(snapshot, rows, *, trace=None, sweep=False):
    """Vary only simulated output play, preserving the measured encoder origins."""
    validate_snapshot(snapshot)
    require(
        snapshot["revision"] == J5_ENTRY_STATION
        and snapshot["observation"] == analyze(rows)
        and all(r["info"].get("entry_guard") is True for r in rows)
        and all(
            j5_sweep_start(r["axes"][4]["q_deg"], r["axes"][3]["q_deg"])
            if sweep
            else -6.5 <= r["axes"][4]["q_deg"] < -1
            for r in rows
        ),
        "采样与 J5 起始段不匹配",
    )
    fields = (
        "q_deg",
        "pm_rad",
        "mit_rad",
        "speed_rad_s",
        "effort_nm",
        "motor_c",
        "mos_c",
    )
    scans = []
    for row in rows:
        for a in row["axes"]:
            require(
                type(a["motor_c"]) is int and type(a["mos_c"]) is int,
                "温度应为整数",
            )
        scans.append(" ".join(str(a[k]) for a in row["axes"] for k in fields))
    report = dict(
        source="mock_can_jog_app",
        actuation=False,
        motion_permitted=False,
        phase_at_capture=snapshot["phase"],
        measured_at=snapshot["at"],
        samples=len(rows),
        simulated_profile_deg=10 if sweep else 0.5,
        note="每组实测失能读数独立初始化虚拟主控。模拟电机跟随量化位置，输出端在消除指定空程后跟随。未模拟实际力矩、速度或通讯时延。",
        trials=[],
    )
    if trace is not None:
        report["recorded_prefix"] = replay_prefix(trace, rows)
    with tempfile.TemporaryDirectory() as tmp:
        program = build_mock(Path(tmp))
        for play in (0, 0.01, 0.02, 0.05, 0.5):
            raw = subprocess.run(
                [str(program), "--j5-sweep" if sweep else "--j5-replay"],
                input="".join(f"{play} {scan}\n" for scan in scans),
                text=True,
                capture_output=True,
                check=True,
                cwd=tmp,
                timeout=30,
            )
            outcomes = Counter()
            pm_rejected, mit_rejected = [], []
            for i, line in enumerate(raw.stdout.splitlines()):
                pm, mit, payload = line.split(" ", 2)
                reply = strict_loads(payload)
                if pm == "0":
                    pm_rejected.append(i)
                if mit == "0":
                    mit_rejected.append(i)
                if reply["ok"]:
                    require(reply["disabled"] is True, "模拟器未失能")
                    outcomes[reply["reason"]] += 1
                else:
                    outcomes["before_motion_" + reply["error"]] += 1
            require(outcomes.total() == len(rows), "回放数量不符")
            if not report["trials"]:
                report.update(pm_rejected=pm_rejected, mit_rejected=mit_rejected)
            report["trials"].append(dict(play_deg=play, outcomes=dict(outcomes)))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--sweep", action="store_true", help="模拟 J5 连续正向 10°")
    parser.add_argument("--trace", type=Path, help="另行叠加同一工位的 J5 正向复位记录")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with args.snapshot.with_suffix(".jsonl").open() as f:
        result = replay(
            strict_loads(args.snapshot.read_text()),
            [strict_loads(line) for line in f],
            trace=strict_loads(args.trace.read_text()) if args.trace else None,
            sweep=args.sweep,
        )
    with args.out.open("x") as f:
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2), file=f)
