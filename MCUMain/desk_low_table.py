#!/usr/bin/env python3
"""Run several low-TCP poses, then return to home and hold.

The script accepts either a fresh monitor state or an already powered home
hold. Each target is checked against the workcell and joint limits before
anything is sent. By default each leg has one destination. A rejected
target ends the route so that no unplanned shortcut can be executed.
"""

# Direct execution uses the same project environment as the desktop GUI.
if __name__ == "__main__":
    import os
    import sys
    from pathlib import Path

    local_python = Path(__file__).resolve().parent / ".venv/bin/python"
    if local_python.is_file() and Path(sys.prefix) != local_python.parents[1]:
        os.execv(str(local_python), [str(local_python), *sys.argv])

import argparse
import json
import time

import numpy as np

import desk_run
from jog import require


# Verified near-table targets (J1..J6, degrees). TCP height is 56-84 mm and
# J6 remains inside the allowed cable window.
LOW_TABLE_TARGETS = (
    ("low-11254", [-14.9402, -20.1814, 94.1913, -39.8921, 32.4241, -82.2407]),
    ("low-9694", [-26.6, -8.7, 99.8, 0.0, 71.5, -116.6]),
    ("low-2310", [-67.2287, 1.7391, 114.1979, 17.4915, 50.3587, -85.6508]),
)


def expand_route(targets, home, max_step_deg=None):
    """One MOVEJ per destination unless explicit segmentation is requested."""
    if max_step_deg is None:
        return [(label, list(q)) for label, q in targets] + [("home", list(home))]
    require(max_step_deg > 0 and np.isfinite(max_step_deg), "步长必须为正数")
    previous = np.asarray(home, dtype=float)
    route = []
    for label, target in tuple(targets) + (("home", list(home)),):
        goal = np.asarray(target, dtype=float)
        steps = max(1, int(np.ceil(np.max(np.abs(goal - previous)) / max_step_deg)))
        for index in range(1, steps + 1):
            point = previous + (goal - previous) * (index / steps)
            point_label = label if index == steps else f"{label}-过渡{index}/{steps}"
            route.append((point_label, point.tolist()))
        previous = goal
    return route


def validate_targets(targets, *, check_home_paths=True, require_home_end=False, limits=None):
    home = np.asarray(desk_run.load_home(limits), dtype=float)
    check = desk_run.DeskCheck(limits)
    previous = home
    for label, target in targets:
        q = np.asarray(target, dtype=float)
        require(q.shape == (6,) and np.isfinite(q).all(), f"{label}: 无效关节角")
        check.path(previous, q)
        if check_home_paths:
            check.path(q, home)
        previous = q
    if require_home_end and (not targets or not np.allclose(previous, home, atol=1e-6)):
        require(False, "路径没有回到复位位置")


def check_profile(check, start, goal, minimum_ms):
    """Check a sampled POS_VEL path with independent per-drive ramps.

    This uses the desk defaults, in output-axis rad/s and rad/s². The MCU
    still validates the live start and monitors the measured pose.
    """
    q = np.asarray(start, dtype=float)
    target = np.asarray(goal, dtype=float)
    check.path(q, target)
    from desk_home import drive_profile
    from twin_workspace import BARE

    duration_ms = desk_run.minimum_duration_ms(q, target, minimum_ms)
    poses = drive_profile(q, target, duration_ms)
    result = check.zones.check(check.cfg["spec"], poses.tolist(), BARE)
    require(result["ok"], result)
    return result["clearance_mm"]


def ensure_powered_home(usb, minimum_ms):
    if getattr(usb, "native", False) is True and (usb.profile or usb.hello()).get("fixed_target"):
        from desk_home import home as return_home

        return_home(usb, minimum_ms)
        return
    status = desk_run.ask(usb, "desk-status")
    home = desk_run.load_home()
    check = desk_run.DeskCheck()
    if status.get("state") == "running":
        require(status["phase"] == 5 and status["power"], "当前不在保持状态")
        telemetry = desk_run.ask(usb, "desk-telemetry")
        if np.allclose(telemetry["target_deg"], home, rtol=0, atol=0.001):
            # Do not disturb an already stable hold with a second home move.
            desk_run.hold_report(usb)
            return
        check_profile(check, telemetry["q_deg"], home, minimum_ms)
        desk_run.next_target(usb, home, minimum_ms)
        return

    current = desk_run.monitor_state(usb)["q_deg"]
    check_profile(check, current, home, minimum_ms)
    desk_run.execute(usb, home, minimum_ms)


def leg_duration(targets, index, minimum_ms):
    from desk_home import EDGE_HOME_MS

    if (index and targets[index][0] == "home"
            and targets[index - 1][0] == "home-approach"):
        return max(minimum_ms, EDGE_HOME_MS)
    return minimum_ms


def run_targets(usb, targets, minimum_ms, hold_ms, release_final=False):
    limits = desk_run.live_limits(usb)
    home = np.asarray(desk_run.load_home(limits), dtype=float)
    accepted = []
    check = desk_run.DeskCheck(limits)
    require(
        len(targets) and np.allclose(targets[-1][1], home, rtol=0, atol=1e-6),
        "路线末点必须为复位位置",
    )

    for index, (label, target) in enumerate(targets):
        duration = leg_duration(targets, index, minimum_ms)
        current = desk_run.ask(usb, "desk-telemetry")["q_deg"]
        check_profile(check, current, target, duration)
        result = desk_run.next_target(usb, target, duration)
        accepted.append(label)
        print(
            f"到达 {label}：最大误差 {max(abs(v) for v in result['error_deg']):.3f}°",
            flush=True,
        )
        # Transitional knots still require the controller and host settling
        # checks. Only the named destinations need the extra user dwell.
        if hold_ms and "-过渡" not in label:
            time.sleep(hold_ms / 1000.0)

    if release_final:
        desk_run.release(usb)
        return dict(
            accepted=accepted,
            skipped=[],
            held_at_home=False,
            released=True,
        )

    status = desk_run.ask(usb, "desk-status")
    telemetry = desk_run.ask(usb, "desk-telemetry")
    require(
        status["power"]
        and status["phase"] == 5
        and np.allclose(telemetry["target_deg"], home, rtol=0, atol=0.001),
        "未确认保持在复位目标",
    )
    errors = [
        q - target for q, target in zip(telemetry["q_deg"], home.tolist(), strict=True)
    ]
    print(
        f"已完成 {len(accepted)} 个目标，复位保持中，"
        f"最大误差 {max(abs(v) for v in errors):.3f}°",
        flush=True,
    )
    return dict(
        accepted=accepted,
        skipped=[],
        held_at_home=True,
        released=False,
        home_error_deg=errors,
    )


def prepare_route(points, minimum_ms, max_step_deg=None, limits=None):
    """Validate the complete route against a single configuration before moving."""
    require(len(points) > 0, "点位列表为空")
    home = desk_run.load_home(limits)
    from desk_home import wrist_approach
    via = wrist_approach(points[-1][1], home, limits)
    if via is not None:
        points = [*points, ("home-approach", via.tolist())]
    validate_targets(points, limits=limits)
    targets = expand_route(points, home, max_step_deg)
    check = desk_run.DeskCheck(limits)
    previous = home
    for index, (_, goal) in enumerate(targets):
        check_profile(check, previous, goal, leg_duration(targets, index, minimum_ms))
        previous = goal
    return targets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ms", type=int, default=1000, help="最小规划时长，20 ms 倍数")
    parser.add_argument(
        "--hold-ms",
        type=int,
        default=300,
        help="正式点和复位点的额外停留时间，过渡点仅检查停稳",
    )
    parser.add_argument(
        "--max-step-deg",
        type=float,
        help="默认每个正式目标直达。传入 30 可按原来的 30° 分段",
    )
    parser.add_argument("--release", action="store_true", help="最后释放并失能")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="只按本地配置检查离线路径")
    mode.add_argument("--preview", action="store_true", help="只读主控限位和复位角并检查整条路线")
    parser.add_argument("--points", type=argparse.FileType("r", encoding="utf-8"),
                        help="JSON 六轴角度数组列表，末尾自动追加 Flash 复位角")
    args = parser.parse_args()
    require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
    require(args.hold_ms >= 0, "--hold-ms 不能为负")

    points = LOW_TABLE_TARGETS
    if args.points:
        with args.points:
            rows = json.load(args.points)
        require(isinstance(rows, list) and 1 <= len(rows) <= 100 and all(
            isinstance(row, list) and len(row) == 6 and all(
                type(value) in (int, float) and -180 <= value <= 180 for value in row
            ) for row in rows), "点位文件应包含 1 至 100 组六轴角度")
        points = [(f"point-{i}", row) for i, row in enumerate(rows, 1)]
    if args.dry_run:
        targets = prepare_route(points, args.ms, args.max_step_deg)
        print(
            json.dumps(
                {"ok": True, "targets": [x[0] for x in targets]}, ensure_ascii=False
            )
        )
        return

    usb = desk_run.connect()
    try:
        if args.preview or args.points:
            require(getattr(usb, "native", False) and desk_run.live_limits(usb) is not None,
                    "点位文件及在线预览需要带 Flash 配置的原生 USB 协议")
        if args.max_step_deg is None:
            require(
                getattr(usb, "native", False)
                and usb.hello().get("fixed_target") is True,
                "直达路线需要固定目标版 POS_VEL 固件",
            )
        limits = desk_run.live_limits(usb)
        targets = prepare_route(points, args.ms, args.max_step_deg, limits)
        if args.preview:
            print(json.dumps(dict(ok=True, targets=targets), ensure_ascii=False))
            return
        ensure_powered_home(usb, args.ms)
        result = run_targets(usb, targets, args.ms, args.hold_ms, args.release)
        print(json.dumps(result, ensure_ascii=False))
    finally:
        usb.port.close()


if __name__ == "__main__":
    main()
