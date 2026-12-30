"""从停机复核存档在 MuJoCo 中重规划抬升、偏航和回位。仅离线，不连接设备。"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from audit_slow import BareFK, PERIOD_MS, _alignment, decoded_positions
from commission import check_pose, require
from lift_check import _check_snapshot
from m6 import ROOT
from protocol_v1_planner import forward
from replay_v1 import Loopback
from tools.trip_compare import compare, goals
from tool_profiles import catalog_tool
from twin_workspace import BARE, load_zones, strict_loads
from verify_arm import _check_state, _span
from wrist_trace import check_terminal_info, check_terminal_result

WIDE = ROOT / "docs/arm-preview-40-20261223.json"
DEFAULT = ROOT / "docs/j6-pd24-cancelled-20261223.json"
# Model limits in core/motion.c. These do not establish real drive limits.
VMAX = np.array([0.35] * 3 + [0.5] * 3)


def snapshot(report, config):
    require(report.get("actuation") is False and report.get("motion_permitted", False) is False,
            "需要只读复核存档")
    require(config["revision"] == report["zone_revision"], "工作区版本已变化")
    info = report["info"]
    check_terminal_info(info)
    if "wrist_result" in report or "review_complete" in report:
        require(report.get("review_complete") is True, "整机复核未完成")
        result = report["wrist_result"]
    else:
        result = report["result"]
    check_terminal_result(info, result)
    require(len(report["scans"]) >= 2, "缺少独立复读")
    last = None
    angles, motors = [], []
    for scan in report["scans"]:
        now = datetime.fromisoformat(scan["at"])
        require(last is None or last < now, "复读时间顺序异常")
        last = now
        state = dict(scan["state"], axes=scan["axes"], api=info["api"])
        _check_state(state)
        require(_check_snapshot(state) == [2000] * 6, "六轴 TIMEOUT 不符")
        require(all(not a.get("fault") and not a.get("error") for a in state["axes"]),
                "逐轴复读异常")
        check_pose(forward(state["q_deg"], BARE), state["tcp"])
        angles.extend([state["q_deg"], [a["q_deg"] for a in state["axes"]]])
        motors.append([math.degrees(a["pm_rad"]) for a in state["axes"]])
    _span(angles)
    _span(motors)
    return state, result["reason"]


class Recorder(Loopback):
    """Record the simulator's actual 5 ms controls, including settling ticks."""

    def __init__(self, q, spec):
        super().__init__(q)
        # Replace replay_v1's example region before any simulated motion.
        self.call("SET_ZONE", expected_rev=self.call("GET_ZONE")["zone_rev"], spec=spec)
        require(
            self.call("GET_ZONE")["spec"] == spec
            and self.call("GET_TOOL")["tool"] == catalog_tool("bare"),
            "仿真工作区或工具与记录不符",
        )
        self.refs = [self.twin.data.ctrl.copy()]
        self.feedback = [self.twin.data.qpos.copy()]

    def advance(self, ms):
        require(ms == PERIOD_MS, "回放周期不符")
        super().advance(ms)
        data = self.twin.data
        require(np.all(np.abs(data.qvel) <= VMAX), "模拟关节超速")
        self.refs.append(data.ctrl.copy())
        self.feedback.append(data.qpos.copy())


def speeds(host, start, end):
    """Revisit the same control samples at the physics timestep, including settling."""
    model = host.twin.model
    data = mj.MjData(model)
    # Each virtual leg starts from rest after the previous virtual DISABLE.
    data.qpos[:] = host.feedback[start]
    mj.mj_forward(model, data)
    peak = np.zeros(6)
    for k in range(start + 1, end + 1):
        data.ctrl[:] = host.refs[k]
        for _ in range(host.twin.substeps):
            mj.mj_step(model, data)
            require(data.ncon == 0, "仿真子步发生接触")
            peak = np.maximum(peak, np.abs(data.qvel))
        mj.mj_forward(model, data)
        require(np.max(np.abs(data.qpos - host.feedback[k])) < 1e-8, "仿真子步位置复算不符")
    require(np.all(peak <= VMAX), "仿真子步关节超速")
    return dict(
        peak_speed_deg_s=float(np.degrees(peak.max())),
        peak_axis=int(np.argmax(peak)) + 1,
        substep_ms=1000 * model.opt.timestep,
        peak_5ms_deg_s=float(np.degrees(np.max(
            np.abs(np.diff(host.feedback[start:end + 1], axis=0))) * 1000 / PERIOD_MS)),
    )


def audit(host, state, spec):
    refs = np.asarray(host.refs, np.float32)
    pm0, signs = _alignment(state)
    # Anchor all legs to one measured pose. PM and joint feedback
    # come from separate reads. Quantization is a static sensitivity check.
    nearest = decoded_positions(refs, pm0, signs, "nearest")
    paths = dict(reference=refs, simulation=np.asarray(host.feedback), nearest=nearest)
    clearance = {}
    for name, q in paths.items():
        speed = np.abs(np.diff(q, axis=0)) * (1000 / PERIOD_MS)
        require(np.all(speed <= VMAX), f"{name} 相邻采样角度变化超限")
        check = host.twin.checker.check(spec, np.degrees(q), BARE)
        require(check["ok"], f"{name} 工作区受限 {check['link']} {check['zone']}")
        clearance[name] = check["clearance_mm"]
    fk = BareFK()
    xyz, decoded = fk(refs), fk(nearest)
    return dict(
        clearance_mm=clearance,
        max_quantization_mm=float(np.linalg.norm(decoded - xyz, axis=1).max()),
        end_return_mm=float(np.linalg.norm(decoded[-1] - xyz[0])),
        sample_ms=PERIOD_MS,
        frames=len(refs),
        **{name + "_deg": np.degrees(q.astype(float)).tolist() for name, q in paths.items()},
    )


def simulate(report, config, *, lift_mm=5, yaw_deg=1, seconds=(3, 2, 3), wide=False):
    state, reason = snapshot(report, config)
    q0 = state["q_deg"]
    spec = config["spec"]
    host = Recorder(q0, spec)
    start = host.call("STATE")["tcp"]
    moves = []
    if wide:
        lift_mm, yaw_deg = 40, 40
        poses = goals(start)
        route = [(key, 6) for key in ("up", "turned", "up", "home")]
    else:
        route = zip(("MOVEL", "MOVEP", "MOVEJ"), seconds, strict=True)
    for kind, duration in route:
        tcp = host.call("STATE")["tcp"]
        if wide:
            target = poses[kind]
            kind = "MOVEL"
            goal = dict(xyz_mm=target[:3], rpy_deg=target[3:])
        elif kind == "MOVEL":
            goal = dict(xyz_mm=[*tcp[:2], tcp[2] + lift_mm])
        elif kind == "MOVEP":
            goal = dict(xyz_mm=tcp[:3], rpy_deg=[*tcp[3:5], tcp[5] + yaw_deg])
        else:
            goal = dict(q_deg=q0)
        move = host.run(kind=kind, duration_s=duration, **goal)
        require(move["tcp_error_mm"] < 0.08 and move["angle_error_deg"] < 0.05,
                f"{kind} 仿真末点误差过大")
        last = len(host.refs) - 1
        first = last - move["elapsed_ms"] // PERIOD_MS
        moves.append(dict(
            kind=kind, goal=goal, duration_s=move["planned"]["duration_s"],
            start_frame=first, end_frame=last,
            end_tcp=move["end_tcp"], **speeds(host, first, last),
            delta_deg=move["delta_deg"], tcp_error_mm=move["tcp_error_mm"],
        ))
    require(math.dist(host.twin.q, q0) < (0.02 if wide else 0.001), "仿真未回到起点")
    profile = wide or (lift_mm == 5 and yaw_deg == 1 and tuple(seconds) == (3, 2, 3))
    port = compare(state, spec, host, moves, wide) if profile else None
    return dict(
        source="offline_mujoco", actuation=False, motion_permitted=False,
        note="仅仿真。最近取整为静态估算，未验证实机负载、制动、跟随或线缆净空。",
        measured_at=report["scans"][-1]["at"], wrist_reason=reason,
        zone_revision=config["revision"], start_deg=q0, start_tcp=start,
        controller_preview=port, radial_in_mm=16 if wide else 0,
        lift_mm=lift_mm, yaw_deg=yaw_deg, moves=moves, **audit(host, state, spec),
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("review", nargs="?", type=Path)
    parser.add_argument("--wide", action="store_true",
                        help="上抬 40 mm 并内收 16 mm，偏航 +40°，转回后下降，每段 6 s")
    parser.add_argument("--output", type=Path, help="新建包含 5 ms 轨迹的 JSON")
    parser.add_argument("--lift-mm", type=float)
    parser.add_argument("--yaw-deg", type=float)
    parser.add_argument("--seconds", type=float, nargs=3)
    args = parser.parse_args(argv)
    if args.wide and any(x is not None for x in (args.lift_mm, args.yaw_deg, args.seconds)):
        parser.error("--wide 使用固定轨迹，不能同时指定其他运动参数")
    args.review = args.review or (WIDE if args.wide else DEFAULT)
    args.lift_mm = 5 if args.lift_mm is None else args.lift_mm
    args.yaw_deg = 1 if args.yaw_deg is None else args.yaw_deg
    args.seconds = args.seconds or (3, 2, 3)
    try:
        require(args.review.is_file() and args.review.suffix == ".json", "需要本地 JSON 文件")
        data = strict_loads(args.review.read_text(encoding="utf-8"))
        config = load_zones()
        result = simulate(data, config, lift_mm=args.lift_mm, yaw_deg=args.yaw_deg,
                          seconds=args.seconds, wide=args.wide)
        require(load_zones() == config, "工作区已变化")
        if args.output:
            require(args.output.suffix == ".json", "输出路径应为 JSON")
            text = json.dumps(result, ensure_ascii=False, allow_nan=False)
            with args.output.open("x", encoding="utf-8") as stream:
                stream.write(text + "\n")
    except (ValueError, TypeError, KeyError, AttributeError, OSError, OverflowError,
            RecursionError) as exc:
        detail = exc.args[0] if exc.args else ""
        if isinstance(detail, dict) and "error" in detail:
            detail = f"{detail['error']} {detail.get('detail', '')}"
        print(f"离线预演中止，{detail}", file=sys.stderr)
        return 1
    print(f"存档 {result['measured_at']}  主控 {result['wrist_reason']}  区域 {config['revision'][:8]}")
    print(f"上抬 {result['lift_mm']:g} mm，内收 {result['radial_in_mm']:g} mm，"
          f"偏航 {result['yaw_deg']:+g}°，返回起点")
    for m in result["moves"]:
        print(f"{m['kind']}  {m['duration_s']:g} s  仿真 J{m['peak_axis']} 子步峰速 {m['peak_speed_deg_s']:.3f}°/s"
              f"  TCP 末点误差 {m['tcp_error_mm']:.5f} mm")
    print(f"含起点和稳定过程共 {result['frames']} 帧，周期 {PERIOD_MS} ms，"
          f"模型最小余量 {min(result['clearance_mm'].values()):.2f} mm，"
          f"位置量化最大偏差 {result['max_quantization_mm']:.4f} mm")
    port = result["controller_preview"]
    if port:
        print(f"控制库比较 {port['samples']} 帧，参考角最大差 "
              f"{max(port['max_reference_difference_deg']):.5f}°，"
              f"上行编码最低相对高度 {port['lift']['min_mixed_dz_mm']:.5f} mm")
        if not port["lift_height_ok"]:
            print("高度检查未通过，编码后的目标可能低于起点。")
    print(result["note"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
