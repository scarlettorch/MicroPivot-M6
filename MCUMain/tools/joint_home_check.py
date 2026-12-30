"""Compare disabled H723 MOVEJ references against the bare MuJoCo model.

Run from MCUMain with python -m tools.joint_home_check OUTPUT. No drive
commands are used. The archived boot pose is never used as a live pose.
"""

import argparse
from contextlib import closing
import json
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from approach import Check, SYNC_STAGE as STAGE, STATION
import j6_cable
from home_preview import preview
import joint_monitor
from jog import require
from m6 import USB
from planning import rotation
from tools.six_loop import run


def validate_plan(r, source):
    require(
        r.get("ok") is True
        and r.get("source") == source
        and r.get("kind") == "MOVEJ"
        and r.get("zone_revision") == STATION
        and r.get("actuation") is False
        and r.get("motion_permitted") is False
        and r.get("observed_disabled_mask") == 63
        and r.get("watchdog_ok_mask") == 63,
        f"主控复位记录不匹配，{r.get('error', source)}",
    )
    for name in ("q_deg", "mid_deg", "end_deg", "tcp", "peak_gravity_nm"):
        v = r.get(name)
        require(
            isinstance(v, list) and len(v) == 6 and all(map(joint_monitor.number, v)),
            name,
        )
    ms = r["duration_ms"]
    period = r.get("period_ms")
    require(
        type(ms) is int
        and 100 <= ms <= 120000
        and type(period) is int
        and period in (5, 8)
        and ms % period == 0
        and r["samples"] == ms // period + 1
        and r["motion_timeout_ms"]
        == ms + max(10000, ((ms // period + 1) // 2) * period)
        and type(r["sample_us"]) is int
        and r["sample_us"] > 0,
        "板上周期、采样数或超时不匹配",
    )
    require(max(abs(STAGE - r["end_deg"])) < 0.0001, "板上阶段目标与配置不同")
    bounds = j6_cable.check_board(r)
    # A two-knot MOVEJ has a common quintic parameter for all joints.
    u = ((r["samples"] - 1) // 2) / (r["samples"] - 1)
    fraction = u**3 * (10 - 15*u + 6*u*u)
    mid = np.asarray(r["q_deg"]) + fraction * np.subtract(r["end_deg"], r["q_deg"])
    require(np.max(abs(mid - r["mid_deg"])) < .01, "主控中点与复位轨迹不符")
    for key in ("q_deg", "mid_deg", "end_deg"):
        j6_cable.check(r[key][5], bounds=bounds)


def compare(model, r, source):
    validate_plan(r, source)
    q = np.array(r["q_deg"])
    clearance = model.path(q, STAGE)
    # A two-knot MOVEJ is linear in the common quintic time parameter.
    # Use the discrete center tick, which may precede the exact midpoint.
    n = r["samples"]
    u = np.arange(n) / (n - 1)
    s = u**3 * (10 - 15 * u + 6 * u**2)
    path = q + s[:, None] * (STAGE - q)
    mid_error = float(max(abs(path[(n - 1) // 2] - r["mid_deg"])))
    peak = np.zeros(6)
    model.model.body_gravcomp[:] = 0
    data = model.data
    data.qvel[:] = 0
    for pose in np.radians(path):
        data.qpos[:] = pose
        mj.mj_forward(model.model, data)
        require(data.ncon == 0, "复位参考轨迹出现模型接触")
        peak = np.maximum(peak, np.abs(data.qfrc_bias))
    tcp = data.site("tcp")
    position = float(np.linalg.norm(tcp.xpos * 1000 - r["tcp"][:3]))
    matrix = float(np.max(abs(tcp.xmat.reshape(3, 3) - rotation(r["tcp"][3:]))))
    gravity = float(max(abs(peak - r["peak_gravity_nm"])))
    require(
        mid_error < 0.0002 and position < 0.001 and matrix < 1e-5 and gravity < 1e-5,
        f"模型数值不一致，{mid_error=}，{position=}，{matrix=}，{gravity=}",
    )
    return dict(
        source=source,
        executed=False,
        samples=n,
        duration_ms=r["duration_ms"],
        midpoint_max_deg=mid_error,
        endpoint_fk_mm=position,
        rotation_matrix_max=matrix,
        static_peak_difference_nm=gravity,
        nominal_clearance_mm=float(clearance),
    )


def read_plan(usb, source):
    require(source in ("boot", "live"), "未知记录")
    r = usb.command("home-boot" if source == "boot" else "home-preview")
    validate_plan(r, source)
    return r


def match_live(snap, live):
    validate_plan(live, "live")
    gap = live["sample_us"] - snap["samples"][-1]["sample_us"]
    require(
        0 < gap <= joint_monitor.MAX_GAP * 1e6
        and max(abs(np.subtract(snap["q_deg"], live["q_deg"]))) < 0.1,
        "主控重启、反馈过期或当前位置改变",
    )


def synchronized_snapshot(feedback, live):
    """Link a current MOVEJ calculation to the exact stationary observation."""
    require(
        feedback
        == joint_monitor.feedback_snapshot(feedback["samples"], feedback["at"]),
        "停稳观测与原始反馈不一致",
    )
    match_live(feedback, live)
    j6_cable.check_trace([row["q_deg"][5] for row in feedback["samples"]], j6_cable.check_board(live))
    return dict(
        source="joint-movej",
        at=feedback["at"],
        phase=joint_monitor.PHASE,
        actuation=False,
        motion_permitted=False,
        revision=STATION,
        drive_state=[0] * 6,
        q_deg=live["q_deg"],
        observation=feedback["observation"],
        feedback=feedback,
        plan=live,
    )


def validate_synchronized(snapshot):
    require(
        snapshot == synchronized_snapshot(snapshot["feedback"], snapshot["plan"]),
        "同步复位快照内容已变化",
    )


def collect(usb):
    before = joint_monitor.info_for(usb)
    require(
        before["fault"] == 0 and before["observed_disabled_mask"] == 63, "主控状态异常"
    )
    # An out-of-range boot pose must not prevent a fresh measurement after
    # a manual reposition. Retain the failed record for diagnosis.
    boot = usb.command("home-boot")
    if boot.get("ok") is True:
        validate_plan(boot, "boot")
    else:
        require(
            boot.get("ok") is False
            and boot.get("error")
            in (
                "no_boot_sample",
                "workcell",
                "trajectory",
                "limits_or_duration",
                "j6_cable",
                "joint_limit",
                "gravity",
            )
            and boot.get("actuation") is False
            and boot.get("motion_permitted") is False,
            "上电记录异常",
        )
    snap = joint_monitor.capture(usb, feedback_only=True)
    live = read_plan(usb, "live")
    require(
        not boot["ok"] or boot["sample_us"] < snap["samples"][0]["sample_us"],
        "主控重启",
    )
    match_live(snap, live)
    if "j6_limits_deg" in before:
        require(j6_cable.check_board(before) == j6_cable.check_board(live), "J6 限位已变化")
    require(joint_monitor.info_for(usb) == before, "采样期间主控状态变化")
    return boot, snap, live


def collect_fresh(*, on_disconnect=None):
    """Allow one fresh, read-only observation after a host link interruption.

    Each attempt owns its USB session. Never reuse partial measurements, clear a
    board alarm or resend a motion command. Protocol and status errors propagate.
    """
    for attempt in range(2):
        try:
            usb = USB(str(joint_monitor.DEVICE))
            with closing(usb.port):
                return collect(usb)
        except OSError as error:
            if attempt:
                raise
            if on_disconnect is not None:
                on_disconnect(str(error))
            time.sleep(1)


def summarize_axes(windows):
    """Summarize disabled-drive observations without treating them as permits."""
    readings = [window["timing"] for window in windows]
    keys = (
        "axis_over_0_01",
        "axis_over_preview",
        "peak_cycle",
        "max_temp_c",
        "peak_raw_rad_s",
        "peak_step_deg",
        "span_deg",
        "max_abs_nm",
    )
    if not any(set(keys).intersection(r) for r in readings):
        return None  # prior firmware only counted cycles with any axis over
    for r in readings:
        require(
            r.get("actuation") is False
            and r.get("motion_permitted") is False
            and r.get("status_only_proxy") is True
            and r["observed_disabled_mask"] == r["watchdog_ok_mask"] == 63
            and r["cycles"] == 120
            and all(
                isinstance(r.get(k), list)
                and len(r[k]) == 6
                and all(map(joint_monitor.number, r[k]))
                for k in keys
            ),
            "逐轴采样缺失或并非六轴失能状态",
        )
        for key, total in (
            ("axis_over_0_01", "over_0_01"),
            ("axis_over_preview", "over_preview"),
        ):
            require(
                type(r[total]) is int
                and max(r[key]) <= r[total] <= min(120, sum(r[key])),
                "逐轴统计与整机周期计数不一致",
            )
        for j in range(6):
            v = abs(r["peak_raw_rad_s"][j])
            require(
                all(type(r[key][j]) is int for key in keys[:4])
                and 0 <= r["axis_over_preview"][j] <= r["axis_over_0_01"][j] <= 120
                and (v > 0.01) == bool(r["axis_over_0_01"][j])
                and (v > (0.01 if j < 3 else 0.04)) == bool(r["axis_over_preview"][j])
                and 1 <= r["peak_cycle"][j] <= 120
                and 0 <= r["max_temp_c"][j] < 55
                and 0 <= r["max_abs_nm"][j] <= (28 if j < 3 else 10)
                and abs(r["peak_step_deg"][j]) <= r["span_deg"][j] + 1e-6,
                f"J{j + 1} 的采样统计异常",
            )
    axes = []
    for j in range(6):
        idx = max(
            range(len(readings)), key=lambda i: abs(readings[i]["peak_raw_rad_s"][j])
        )
        peak = readings[idx]
        axes.append(
            dict(
                joint=j + 1,
                peak_window=idx + 1,
                peak_cycle=peak["peak_cycle"][j],
                peak_raw_rad_s=peak["peak_raw_rad_s"][j],
                peak_step_deg=peak["peak_step_deg"][j],
                over_0_01=sum(r["axis_over_0_01"][j] for r in readings),
                over_preview=sum(r["axis_over_preview"][j] for r in readings),
                max_window_span_deg=max(r["span_deg"][j] for r in readings),
                max_temp_c=max(r["max_temp_c"][j] for r in readings),
                max_abs_nm=max(r["max_abs_nm"][j] for r in readings),
            )
        )
    return axes


def timing_windows(usb, live):
    """Sample as many disabled CAN cycles as one home move, in 120-tick windows.

    Firmware substitutes six status requests for outputs. USB gaps between
    windows are outside the measurements. This cannot qualify a powered loop.
    """
    validate_plan(live, "live")
    info = joint_monitor.info_for(usb)
    require(
        info["state"] == "monitor"
        and info["fault"] == 0
        and info.get("local_job") is False
        and info["observed_disabled_mask"] == info["watchdog_ok_mask"] == 63,
        "仅允许在六轴失能且无故障的监测模式测时",
    )
    j6_cable.check_board(info)
    count = (live["samples"] + 119) // 120
    last = live["sample_us"]
    windows = []
    for _ in range(count):
        r = usb.command("timing")
        require(r.get("ok") is True, joint_monitor.problem(r))
        require(
            r["actuation"] is False
            and r["motion_permitted"] is False
            and r["status_only_proxy"] is True
            and r["observed_disabled_mask"] == r["watchdog_ok_mask"] == 63
            and r["cycles"] == 120
            and r["reads_per_cycle"] == 19
            and r["budget_us"] == 5000
            and 0 < r["min_us"] <= r["mean_us"] <= r["max_us"]
            and type(r["overruns"]) is int
            and 0 <= r["overruns"] <= r["cycles"]
            and (r["max_us"] >= r["budget_us"]) == (r["overruns"] > 0)
            and 0 <= r["max_delta_deg"] < 0.1,
            f"六轴测时或失能反馈异常，{r}",
        )
        row = usb.command("inspect")
        joint_monitor.check_feedback(row)
        require(
            row["watchdog_ok_mask"] == 63
            and row["sample_us"] > last
            and max(abs(np.subtract(row["q_deg"], live["q_deg"]))) < 0.1
            and max(map(abs, row["speed_rad_s"])) <= 0.05,
            "测时期间主控重启或姿态改变",
        )
        last = row["sample_us"]
        windows.append(dict(timing=r, feedback=row))
        if r["overruns"]:
            break
    require(joint_monitor.info_for(usb) == info, "测时期间主控状态变化")
    worst = max(w["timing"]["max_us"] for w in windows)
    return dict(
        actuation=False,
        motion_permitted=False,
        status_only_proxy=True,
        window_count=len(windows),
        cycles=len(windows) * 120,
        requested_samples=live["samples"],
        worst_us=worst,
        margin_us=5000 - worst,
        overruns=sum(w["timing"]["overruns"] for w in windows),
        axes=summarize_axes(windows),
        windows=windows,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--html", action="store_true")
    parser.add_argument(
        "--timing", action="store_true", help="分窗口实测等量失能 CAN 读周期"
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)

    def save(name, data):
        (args.output / name).write_text(
            json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)
        )

    boot, snap, live = collect_fresh(
        on_disconnect=lambda error: save(
            "disconnect.json", dict(error=error, actuation=False, discarded=True)
        )
    )
    save("scans.json", dict(boot=boot, snapshot=snap, live=live))
    model = Check()
    checks = [compare(model, r, r["source"]) for r in (boot, live) if r["ok"]]
    save("comparison.json", checks)
    print(checks, flush=True)
    if args.timing:
        usb = USB(str(joint_monitor.DEVICE))
        with closing(usb.port):
            data = timing_windows(usb, live)
        save("timing.json", data)
        print(
            "只读 CAN 分窗测时",
            {k: v for k, v in data.items() if k != "windows"},
            flush=True,
        )
    # Simulate from the same live pose used in the board's last plan. Keep
    # the original observations intact and estimate offsets across the window.
    seed = synchronized_snapshot(snap, live)
    options = dict(
        joints=STAGE.tolist(),
        duration_ms=live["duration_ms"],
        snapshot=seed,
        expected_revision=STATION,
        encoder_offsets_deg=snap["encoder_offsets_deg"],
        passive=True,
        cable_limited=True,
        target_hold_ms=5000,
    )
    path = []
    nominal = run(**options, trajectory=path)
    nominal["target"] = None
    report = dict(
        with_gravity_model=nominal, without_feedforward=run(**options, gravity=False)
    )
    save("simulation.json", report)
    require(nominal["completed"], nominal.get("reason"))
    print("仿真到位误差（毫米）", nominal["moves"][1]["tcp_error_mm"], flush=True)
    if args.html:
        html = preview(model, report, np.asarray(path))
        (args.output / "index.html").write_text(html)


if __name__ == "__main__":
    main()
