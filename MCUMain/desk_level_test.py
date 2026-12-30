#!/usr/bin/env python3
"""Run bare-arm poses with the tool face parallel to the desk.

All targets below solve IK with ``rpy=[180, 0, yaw]``, so the flange face
points straight down (suction-face orientation for the future tool).  The
host validates every segment against the workcell, passive envelopes and the
J6 cable window before it is sent over the native control-v1 protocol.
"""

import argparse
import json
import time

import numpy as np

import desk_home
import desk_run
from jog import require
from protocol_v1_client import Rejected


# (label, precomputed q_deg) with rpy=[180, 0, yaw], checked from the
# 2026-12-27 home pose.  J6 remains inside the cable window for every point.
LEVEL_TARGETS = (
    ("lvl-p1", [-90.0, -0.8, 108.3, 0.0, 70.9, -90.0]),
    ("lvl-p2", [-90.0, -4.3, 112.0, 0.0, 63.6, -90.0]),
    ("lvl-p3", [-90.0, -9.0, 114.7, 0.0, 56.2, -90.0]),
    ("lvl-p4", [-14.0, -2.9, 106.1, 0.0, 71.0, -104.0]),
    ("lvl-p5", [-14.0, -6.4, 109.8, 0.0, 63.8, -104.0]),
    ("lvl-p6", [-14.0, -11.0, 112.5, 0.0, 56.5, -104.0]),
    ("lvl-p7", [-26.6, -8.7, 99.8, 0.0, 71.5, -116.6]),
    ("lvl-p8", [-116.6, -12.0, 103.4, 0.0, 64.6, -116.6]),
    ("lvl-p9", [-116.6, -16.3, 106.0, 0.0, 57.7, -116.6]),
    ("lvl-p10", [-101.3, -19.0, 87.4, 0.0, 73.6, -101.3]),
)


def resolve_targets(start, limits=None):
    """Validate the precomputed bare-arm targets against the host twin."""
    check = desk_run.DeskCheck(limits)
    home = np.asarray(desk_run.load_home(), dtype=float)
    resolved = []
    for label, values in LEVEL_TARGETS:
        q = np.asarray(values, dtype=float)
        check.path(start, q)
        check.path(q, home)
        resolved.append((label, q))
        start = q
    return resolved


def _wait_still(
    client, max_v_rad_s=0.0105, max_step_deg=0.06, samples=3, timeout_s=8.0
):
    """Wait for a genuinely still powered hold before the next plan.

    The MCU rejects EXECUTE with ``start_changed`` when any axis drifts more
    than 0.1 deg between PLAN and EXECUTE.  The move supervisor's own hold
    check tolerates up to 0.2 rad/s, which is not enough to guarantee that.
    The thresholds sit just above the measured hold dither (encoder/drive
    quantization, ~0.06 deg per 50 ms) so they converge reliably.
    """
    previous = None
    stable = 0
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        s = client.state()
        q = [float(v) for v in s["q_deg"]]
        velocity = [abs(float(v)) for v in s["velocity_rad_s"]]
        quiet = (
            previous is not None
            and max(abs(a - b) for a, b in zip(q, previous, strict=True))
            <= max_step_deg
            and max(velocity) <= max_v_rad_s
        )
        stable = stable + 1 if quiet else 0
        if stable >= samples:
            return q
        previous = q
        time.sleep(0.05)
    raise RuntimeError("下一段前未停稳，检查驱动保持与机构余振")


def run(client, minimum_ms, hold_ms, cycles, release_final):
    home = np.asarray(desk_run.load_home(), dtype=float)
    tool = client.get_tool()
    require(tool["tool"]["type"] == "bare", "本轮要求裸臂工具，禁止加载末端")
    accepted = []
    previous = np.asarray(desk_run.load_home(), dtype=float)
    targets = resolve_targets(previous, desk_run.live_limits(client))
    for cycle in range(1, cycles + 1):
        for label, q in targets + [("home", home)]:
            live = np.asarray(_wait_still(client), dtype=float)
            result = None
            for attempt in range(5):
                duration_ms = desk_run.minimum_duration_ms(live, q, minimum_ms)
                try:
                    result = desk_run._native_move(
                        client, live, list(q), duration_ms
                    )
                    break
                except Rejected as exc:
                    if exc.code != "start_changed" or attempt == 4:
                        raise
                    time.sleep(0.15)
                    live = np.asarray(_wait_still(client), dtype=float)
            if result is None:
                raise RuntimeError(f"{label}: 连续重试后主控仍未受理")
            require(
                result["hold"] and not result["fault"],
                f"{label}: 主控未确认保持",
            )
            previous = q
            accepted.append(label)
            print(
                f"cycle {cycle}/{cycles} {label} {duration_ms} ms "
                f"error {max(abs(v) for v in result['error_deg']):.3f} deg",
                flush=True,
            )
            if hold_ms:
                time.sleep(hold_ms / 1000.0)
    # Keep the powered hold at home unless the operator asked for release.
    require(np.allclose(previous, home, atol=1e-6), "末点不是复位位置")
    if release_final:
        desk_run.release(client)
    return {"accepted": accepted, "cycles": cycles, "held_at_home": not release_final}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ms", type=int, default=1000, help="每段最小时长，20 ms 倍数")
    parser.add_argument("--hold-ms", type=int, default=300, help="点位保持时间")
    parser.add_argument("--cycles", type=int, default=1, choices=range(1, 11))
    parser.add_argument("--release", action="store_true", help="最后释放保持")
    parser.add_argument("--dry-run", action="store_true", help="只做离线路径检查")
    args = parser.parse_args()
    require(1000 <= args.ms <= 120000 and args.ms % 20 == 0, "--ms 需为 20 ms 倍数")
    require(args.hold_ms >= 0, "--hold-ms 不能为负")

    client = desk_run.connect()
    try:
        require(getattr(client, "native", False) is True, "需要 if02 原生控制协议")
        client.hello()
        tool = client.get_tool()
        require(tool["tool"]["type"] == "bare", "当前必须为裸臂")
        require(client.profile["tool_rev"] == tool["tool_rev"], "工具版本未同步")
        home = np.asarray(desk_run.load_home(), dtype=float)
        if args.dry_run:
            resolve_targets(home, desk_run.live_limits(client))
            print(json.dumps({"ok": True, "targets": len(LEVEL_TARGETS)}, ensure_ascii=False))
            return
        desk_home.home(client, args.ms)
        result = run(client, args.ms, args.hold_ms, args.cycles, args.release)
        print(json.dumps(result, ensure_ascii=False))
    finally:
        client.port.close()


if __name__ == "__main__":
    main()
