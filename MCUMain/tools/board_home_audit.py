"""Collect H723 reference and model timing with real, disabled CAN reads."""

import argparse
from contextlib import closing
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from approach import Check, SYNC_STAGE, STATION
from bench_feedback import number
import desk_hold
import j6_cable
from jog import require
import joint_monitor
from m6 import USB


def check_window(r, previous=None):
    require(r.get("ok") is True, r.get("error") or joint_monitor.problem(r))
    require(
        r["kind"] == "home-audit"
        and r["actuation"] is False
        and r["motion_permitted"] is False
        and r["zone_revision"] == STATION
        and r["observed_disabled_mask"] == r["watchdog_ok_mask"] == 63
        and r["period_us"] == 5000
        and all(
            type(r[k]) is int
            for k in ("start", "next", "samples", "token", "max_us", "overruns")
        )
        and 21 <= r["samples"] <= 24001
        and 0 <= r["start"] < r["next"] == min(r["start"] + 20, r["samples"])
        and r["max_us"] > 0
        and 0 <= r["overruns"] <= r["next"] - r["start"]
        and (r["max_us"] >= 5000) == bool(r["overruns"])
        and number(r["drift_deg"])
        and 0 <= r["drift_deg"] < 0.1
        and r["token"] >= 0
        and (r["token"] == 0) == (r["next"] == r["samples"]),
        "板上复位诊断帧异常",
    )
    for key in ("origin_deg", "q_deg", "reference_deg", "gravity_nm", "peak_nm"):
        require(
            isinstance(r[key], list) and len(r[key]) == 6 and all(map(number, r[key])),
            key,
        )
    require(r["start"] == (previous["next"] if previous else 0), "轨迹不连续")
    if previous:
        require(
            previous["token"] > 0
            and (not r["token"] or r["token"] > previous["token"])
            and r["origin_deg"] == previous["origin_deg"]
            and r["samples"] == previous["samples"],
            "轨迹已改变",
        )
    q = np.array(r["origin_deg"])
    t = (r["next"] - 1) / (r["samples"] - 1)
    expected = q + t**3 * (10 - 15 * t + 6 * t * t) * (SYNC_STAGE - q)
    for k in ("origin_deg", "q_deg", "reference_deg"):
        j6_cable.check(r[k][5])
    require(max(abs(q - r["q_deg"])) < 0.1, "实测位置变化")
    require(max(abs(expected - r["reference_deg"])) < 0.001, "参考轨迹不一致")


def capture(usb, directory):
    before = desk_hold.controller(usb)
    require(
        before.get("home_audit") is True
        and not before["fault"]
        and before["observed_disabled_mask"] == before["watchdog_ok_mask"] == 63
        and before["aux_contact"] == "closed"
        and not before["desk_inhibit"],
        "主控未就绪",
    )
    snap = joint_monitor.capture(usb, feedback_only=True)
    require(desk_hold.controller(usb) == before, "主控状态变化")
    (directory / "start.json").write_text(json.dumps(dict(info=before, snapshot=snap)))
    previous = None
    rows = []
    start = time.monotonic()
    with (directory / "windows.jsonl").open("x") as stream:
        while True:
            cmd = f"audit-next {previous['token']}" if previous else "home-audit"
            row = usb.command(cmd)
            print(json.dumps(row, allow_nan=False), file=stream, flush=True)
            check_window(row, previous)
            if previous is None:
                require(
                    max(abs(np.subtract(row["origin_deg"], snap["q_deg"]))) < 0.1,
                    "起点变化",
                )
            previous = row
            rows.append(row)
            if not row["token"]:
                break
    elapsed = time.monotonic() - start
    after = desk_hold.controller(usb)
    require(before == after, "主控状态改变")
    end = usb.command("inspect")
    joint_monitor.check_feedback(end)
    require(
        end["timeout_ticks"] == [2000] * 6
        and max(abs(np.subtract(end["q_deg"], row["origin_deg"]))) < 0.1,
        "终检异常",
    )
    (directory / "end.json").write_text(json.dumps(dict(info=after, scan=end)))
    return rows, elapsed


def compare(rows, elapsed):
    model = Check()
    model.model.body_gravcomp[:] = 0
    start = np.array(rows[0]["origin_deg"])
    clearance = model.path(start, SYNC_STAGE)
    peak_error, last_error = 0.0, 0.0
    for r in rows:
        peak = np.zeros(6)
        for i in range(r["start"], r["next"]):
            u = i / (r["samples"] - 1)
            q = start + u**3 * (10 - 15 * u + 6 * u * u) * (SYNC_STAGE - start)
            model.data.qpos[:] = np.radians(q)
            mj.mj_forward(model.model, model.data)
            require(not model.data.ncon, "参考轨迹发生模型接触")
            peak = np.maximum(peak, abs(model.data.qfrc_bias))
        peak_error = max(peak_error, max(abs(peak - r["peak_nm"])))
        last_error = max(last_error, max(abs(model.data.qfrc_bias - r["gravity_nm"])))
    require(max(peak_error, last_error) < 1e-5, "重力模型不一致")
    return dict(
        actuation=False,
        motion_permitted=False,
        source="H723 disabled CAN audit",
        windows=len(rows),
        samples=rows[-1]["next"],
        planned_samples=rows[0]["samples"],
        planned_duration_ms=(rows[0]["samples"] - 1) * 5,
        completed=rows[-1]["token"] == 0,
        duration_ms=(rows[-1]["next"] - 1) * 5,
        elapsed_seconds=round(elapsed, 3) if elapsed is not None else None,
        max_us=max(r["max_us"] for r in rows),
        overruns=sum(r["overruns"] for r in rows),
        max_drift_deg=max(r["drift_deg"] for r in rows),
        measured_start_deg=start.tolist(),
        measured_last_deg=rows[-1]["q_deg"],
        reference_last_deg=rows[-1]["reference_deg"],
        model_clearance_mm=float(clearance),
        peak_model_nm=np.max([r["peak_nm"] for r in rows], axis=0).tolist(),
        max_gravity_difference_nm=float(max(last_error, peak_error)),
    )


def interrupted(directory, error):
    """Summarize only verified windows. Never reconnect or renew a token."""
    log = directory / "windows.jsonl"
    if not log.exists():
        return
    rows = []
    for line in log.read_text().splitlines():
        try:
            row = json.loads(line)
            check_window(row, rows[-1] if rows else None)
        except (TypeError, RuntimeError, KeyError, ValueError):
            break
        rows.append(row)
    result = (
        compare(rows, None)
        if rows
        else dict(actuation=False, motion_permitted=False, samples=0)
    )
    result.update(completed=False, error=str(error))
    (directory / "interrupted.json").write_text(
        json.dumps(result, indent=2, allow_nan=False)
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=False)
    usb = USB(str(joint_monitor.DEVICE))
    try:
        with closing(usb.port):
            rows, elapsed = capture(usb, args.directory)
    except (RuntimeError, OSError, KeyError, ValueError, TypeError) as exc:
        interrupted(args.directory, exc)
        raise
    report = compare(rows, elapsed)
    (args.directory / "report.json").write_text(
        json.dumps(report, indent=2, allow_nan=False)
    )
    print(report)
    return int(bool(report["overruns"]))


if __name__ == "__main__":
    raise SystemExit(main())
