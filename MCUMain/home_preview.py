"""Offline synchronized return from a stationary snapshot. No device access."""

import argparse
import ctypes as ct
from html import escape
import base64
from io import BytesIO
import json
from pathlib import Path
import random

import mujoco as mj
import numpy as np

import joint_monitor
import j6_cable
from approach import Check, MANUAL_ORIGIN, ORIGIN, STAGE, SYNC_STAGE, STATION, choose
from bench_feedback import analyze, validate_snapshot
from jog import ROOT, require
from protocol_v1_planner import PlanError, forward, inverse, plan
from tools.six_loop import run as simulate
from twin_workspace import BARE, strict_loads


def select_target(
    model,
    *,
    point_seed=None,
    xyz=None,
    rpy=None,
    angles=None,
    seconds=10,
    stage=STAGE,
    tool=BARE,
    max_joint_delta=None,
    desk=False,
    limits=None,
):
    """Build an optional second leg. Only the random mode can try another target."""
    if max_joint_delta is None:
        # Explicit GUI/protocol targets should become one move. Keep the
        # random search local so one seed does not explore an unrelated branch.
        max_joint_delta = 20.0 if point_seed is not None else 180.0
    require(sum(v is not None for v in (point_seed, xyz, angles)) <= 1, "目标冲突")
    require(
        rpy is None or xyz is not None or point_seed is not None, "请为姿态指定坐标"
    )
    require(
        type(seconds) in (int, float)
        and 0.1 <= seconds <= 120
        and abs(round(seconds * 200) - seconds * 200) < 1e-9,
        "目标时长须为 5 ms 的整数倍",
    )
    if all(v is None for v in (point_seed, xyz, angles)):
        return None
    if rpy is None:
        rpy = forward(stage.tolist(), tool)[3:]
    rng = random.Random(point_seed) if point_seed is not None else None
    if desk:
        import desk_home

        require(tool == BARE, "桌面目标检查目前要求裸座")
        planner = desk_home.Planner(goal=stage, limits=limits)
    for _ in range((128 if desk else 32) if rng else 1):
        if rng:
            xyz = [rng.randint(-10, 14), rng.randint(-132, -110), rng.randint(174, 203)]
        if angles is None:
            request = dict(
                kind="MOVEP", xyz_mm=list(xyz), rpy_deg=list(rpy), duration_s=seconds
            )
        else:
            request = dict(kind="MOVEJ", q_deg=list(angles), duration_s=seconds)
        if desk:
            # Pin the chosen IK branch for subsequent simulation and MOVEJ.
            # The requested coordinates stay available for the GUI.
            try:
                options = ([angles] if angles is not None else
                           inverse(stage.tolist(), tool, list(xyz) + list(rpy)))
            except PlanError:
                if rng:
                    continue
                raise
            first_error = None
            for goal in options:
                try:
                    q = np.array(goal, dtype=float)
                    require(q.shape == (6,) and np.all(np.isfinite(q)), "需要六个有效关节角")
                    require(max(abs(q - stage)) <= max_joint_delta,
                            f"后续测试段各轴增量限于 {max_joint_delta:g}°")
                    leg = planner.segment(stage, q, round(seconds * 1000), True)
                    pinned = dict(kind="MOVEJ", q_deg=q.tolist(), duration_s=leg.ms / 1000)
                    p = plan(stage.tolist(), tool, model.cfg["spec"], pinned, model.zones)
                    model.path(stage, q, tool)
                    return dict(request=pinned, requested=request, seed=point_seed,
                                end_deg=p["end_deg"], end_tcp=p["end_tcp"])
                except (PlanError, RuntimeError) as exc:
                    first_error = first_error or exc
            if rng:
                continue
            raise first_error or PlanError("ik_failed")
        try:
            p = plan(stage.tolist(), tool, model.cfg["spec"], request, model.zones)
        except PlanError:
            if rng:
                continue
            raise
        q = np.array(p["end_deg"])
        if rng and (
            (np.array_equal(stage, SYNC_STAGE) and not j6_cable.allowed(q[5]))
            or max(abs(q - stage)) > max_joint_delta
            or min(np.degrees(model.model.jnt_range[:, 1]) - abs(q)) <= 2.65
        ):
            continue
        if np.array_equal(stage, SYNC_STAGE):
            j6_cable.check(q[5])
        require(
            max(abs(q - stage)) <= max_joint_delta,
            f"后续测试段各轴增量限于 {max_joint_delta:g}°",
        )
        model.path(stage, q, tool)
        return dict(
            request=request, seed=point_seed, end_deg=p["end_deg"], end_tcp=p["end_tcp"]
        )
    raise RuntimeError("没有找到满足要求的随机目标")


def measured_offsets(snapshot, rows):
    """Use paired PM/XOUT observations for offline physics only."""
    validate_snapshot(snapshot)
    require(analyze(rows) == snapshot["observation"], "编码器采样与静止快照不匹配")
    return np.median(
        [
            [
                a["q_deg"] - np.degrees(a["pm_rad"]) * (-1 if a["id"] == 5 else 1)
                for a in row["axes"]
            ]
            for row in rows
        ],
        axis=0,
    )


def wrist_duration_ms(q, stage=STAGE):
    vector = ct.c_float * 6
    duration = ct.CDLL(str(ROOT / "build/libm6.so")).m6_wrist_duration_ms
    duration.argtypes = [vector, vector]
    duration.restype = ct.c_uint32
    ms = duration(vector(*np.radians(q)), vector(*stage))
    require(ms > 0, "当前姿态超出复位规划范围")
    return ms


def wrist_schedule_ms(q, stage=STAGE):
    vector = ct.c_float * 6
    times = (ct.c_uint32 * 3)()
    schedule = ct.CDLL(str(ROOT / "build/libm6_test_plant.so")).test_wrist_schedule
    schedule.argtypes = [vector, vector, ct.POINTER(ct.c_uint32)]
    schedule.restype = ct.c_bool
    require(schedule(vector(*np.radians(q)), vector(*stage), times), "复位分段规划失败")
    return tuple(times)


def simulation_duration_ms(duration_ms):
    """Quantize a board duration to the host fixture's 5 ms control grid.

    The desk firmware may use an 8 ms CAN/control period.  The host-only MIT
    fixture is intentionally built with the common 5 ms period, so a live
    board duration such as 34296 ms cannot be passed to it verbatim.  Keep the
    board value for display and execution while using the nearest valid fixture
    duration for the offline preview.
    """
    require(
        type(duration_ms) is int and 100 <= duration_ms <= 120000,
        "无效的复位时长",
    )
    return ((duration_ms + 2) // 5) * 5


def cable_snapshot(snapshot):
    """Identify the attended jog profile without treating it as a board MOVEJ."""
    return snapshot.get("source") == "signed_xout" and (
        snapshot.get("observation", {}).get("j6_check") is True
    )


def check(
    snapshot,
    *,
    origin=ORIGIN,
    stage_override=None,
    target_hold_ms=0,
    offset_rows=None,
    wrist_first=False,
    **selection,
):
    q = np.array(snapshot["q_deg"], dtype=float)
    require(
        snapshot["revision"] == STATION and snapshot["drive_state"] == [0] * 6,
        "invalid snapshot",
    )
    offsets = None
    sync = snapshot.get("source") == "joint-movej"
    native = snapshot.get("source") == "control-v1"
    cable = cable_snapshot(snapshot)
    bounds = j6_cable.snapshot_bounds(snapshot)
    if cable:
        require(origin is None and not wrist_first, "J6 检查快照只支持同步复位仿真")
        j6_cable.check(q[5], bounds=bounds)
    if sync:
        from tools.joint_home_check import validate_synchronized

        require(
            origin is None and offset_rows is None and not wrist_first,
            "同步快照路径不符",
        )
        validate_synchronized(snapshot)
        offsets = snapshot["feedback"]["encoder_offsets_deg"]
    elif native:
        require(origin is None and offset_rows is None and not wrist_first, "原生快照路径不符")
        joint_monitor.validate_native(snapshot)
        offsets = snapshot["encoder_offsets_deg"]
    elif snapshot.get("source") == "joint-program":
        require(
            origin is None and offset_rows is None,
            "板上快照已含六轴采样，请使用 --from-snapshot",
        )
        joint_monitor.validate(snapshot)
        offsets = snapshot["encoder_offsets_deg"]
    elif origin is None:
        # Offline path only. The USB approach still requires its original corridor.
        validate_snapshot(snapshot)
    else:
        choose(q, 1, origin=origin)
    model = Check()
    stage = (
        np.asarray(stage_override, dtype=float)
        if stage_override is not None
        else SYNC_STAGE if sync or native or cable else STAGE
    )
    require(stage.shape == (6,) and np.isfinite(stage).all(), "复位目标无效")
    via = q.copy()
    if wrist_first:
        via[4] = stage[4]
        model.path(q, via)
    model.path(via, stage)
    target = select_target(model, stage=stage, desk=native, limits=snapshot if "limits_deg" in snapshot else None, **selection)
    if sync or native or cable:
        j6_cable.check(stage[5], bounds=bounds)
        if target:
            j6_cable.check(target["end_deg"][5], bounds=bounds)
    trajectory = []
    board_duration_ms = None
    if sync:
        board_duration_ms = snapshot["plan"]["duration_ms"]
    args = dict(
        joints=stage.tolist(),
        duration_ms=simulation_duration_ms(board_duration_ms)
        if sync
        else wrist_duration_ms(q, stage)
        if native or cable
        else wrist_duration_ms(q, stage)
        if wrist_first
        else 30000,
        snapshot=snapshot,
        expected_revision=STATION,
        passive=sync
        or native
        or cable
        or (origin is None and not target_hold_ms and not wrist_first),
        cable_limited=sync or native or cable,
        wrist_first=wrist_first,
        target_hold_ms=target_hold_ms,
        encoder_offsets_deg=offsets
        if offset_rows is None
        else measured_offsets(snapshot, offset_rows),
    )
    if target:
        req = target["request"]
        args.update(
            point_xyz_mm=req.get("xyz_mm"),
            point_rpy_deg=req.get("rpy_deg"),
            next_joints=req.get("q_deg"),
            point_duration_ms=round(req["duration_s"] * 1000),
        )
    nominal = simulate(**args, trajectory=trajectory)
    unassisted = simulate(**args, gravity=False)
    model.path(via, stage)
    for run in (nominal, unassisted):
        run["target"] = target
    if (sync or native or cable) and nominal["completed"]:
        j6_cable.check_trace(np.degrees(np.asarray(trajectory)[:, 5]), bounds)
    result = dict(with_gravity_model=nominal, without_feedforward=unassisted)
    if board_duration_ms is not None:
        # The model ran on its 5 ms fixture grid.  Keep the live board plan in
        # the report so the GUI and any subsequent real execution use the
        # actual 8 ms-period duration and timeout.
        for run in (nominal, unassisted):
            if len(run["moves"]) < 2:
                continue
            home = run["moves"][1]
            home["duration_ms"] = board_duration_ms
            home["motion_timeout_ms"] = snapshot["plan"]["motion_timeout_ms"]
    return model, result, np.asarray(trajectory)


def repeat_virtual(model, nominal, rounds, interval_s=1800):
    """Run the framed v1 task lifecycle in memory. No host sleep or USB."""
    from replay_v1 import Loopback

    require(type(rounds) is int and 1 <= rounds <= 30, "需要 1 到 30 轮")
    require(type(interval_s) is int and 0 <= interval_s <= 86400, "间隔秒数无效")
    require(
        nominal["completed"]
        and nominal["actuation"] is False
        and nominal["zone_revision"] == STATION
        and nominal["target"],
        "需要通过联动仿真的目标",
    )
    from tool_profiles import catalog_tool

    host = Loopback(
        nominal["start_deg"], tool=catalog_tool("bare"), spec=model.cfg["spec"]
    )
    log = dict(
        source="virtual_control_v1", actuation=False, interval_s=interval_s, rounds=[]
    )

    def boundary(ready=False):
        s = host.call("STATE")
        require(
            s["mode"] == ("READY" if ready else "LOCKED")
            and s["locked"] is not ready
            and s["enabled"] is ready
            and s["drive_state"] == [int(ready)] * 6
            and s["task_id"] is None
            and s["fault"] is None
            and s["tool_rev"] == s["zone_rev"] == 1,
            "虚拟设备未持续保持" if ready else "虚拟设备未确认停机",
        )
        return s

    stage = np.asarray(nominal["moves"][1]["goal_deg"], dtype=float)
    for i in range(rounds):
        s = boundary()
        if i:
            host.call("SUBSCRIBE", period_ms=0)
            left = interval_s * 1000
            while left:
                chunk = min(left, 120000)
                host.advance(chunk)
                left -= chunk
            after = boundary()
            require(
                after["at_ms"] - s["at_ms"] == interval_s * 1000
                and after["q_deg"] == s["q_deg"],
                "等待期间状态变化",
            )
            host.call("SUBSCRIBE", period_ms=50)
            s = after
        row = dict(start_ms=s["at_ms"], legs=[])
        route = []
        home_ms = nominal["moves"][1]["duration_ms"]
        if nominal.get("wrist_first"):
            via = np.array(s["q_deg"], dtype=float)
            first_ms, pause_ms, home_ms = wrist_schedule_ms(via)
            via[4] = stage[4]
            route.append(
                (
                    dict(kind="MOVEJ", q_deg=via.tolist(), duration_s=first_ms / 1000),
                    via,
                    pause_ms,
                )
            )
        route.append(
            (
                dict(kind="MOVEJ", q_deg=stage.tolist(), duration_s=home_ms / 1000),
                stage,
                nominal.get("target_hold_ms", 0),
            )
        )
        route.append(
            (nominal["target"]["request"], np.array(nominal["target"]["end_deg"]), 0)
        )
        for index, (req, goal, hold_ms) in enumerate(route):
            q = np.array(s["q_deg"])
            if nominal.get("cable_limited"):
                j6_cable.check(q[5], 0, j6_cable.snapshot_bounds(nominal))
                j6_cable.check(goal[5], bounds=j6_cable.snapshot_bounds(nominal))
            model.path(q, goal)
            job = plan(q.tolist(), BARE, model.cfg["spec"], req, model.zones)
            require(max(abs(job["end_deg"] - goal)) < 0.05, "关节分支变化")
            keep = index + 1 < len(route)
            leg = host.run(hold_ms=hold_ms, keep_enabled=keep, **req)
            s = boundary(ready=keep)
            leg["end_mode"] = s["mode"]
            require(
                leg["tcp_error_mm"] < 1
                and leg["angle_error_deg"] < 0.5
                and max(abs(leg["end_deg"] - goal)) < 0.1,
                "虚拟设备未到位",
            )
            if nominal.get("cable_limited"):
                j6_cable.check(leg["end_deg"][5], 0, j6_cable.snapshot_bounds(nominal))
                j6_cable.check_trace([state["q_deg"][5] for state in leg["trace"]], j6_cable.snapshot_bounds(nominal))
            leg.pop("trace")
            row["legs"].append(leg)
        row["stop_ms"] = s["at_ms"]
        log["rounds"].append(row)
        host.events.clear()
        host.log.clear()
        host.messages.clear()
    return log


def preview(model, result, trajectory, count=181):
    from PIL import Image

    nominal = result["with_gravity_model"]
    require(nominal["completed"] and len(trajectory) > 1, "no completed trajectory")
    camera = mj.MjvCamera()
    camera.lookat[:] = [0, -0.01, 0.225]
    camera.azimuth, camera.elevation, camera.distance = 170, -14, 0.76
    frames = []
    hold_ms = nominal.get("target_hold_ms", 0)
    home_ms = (
        sum(m["cycles"] for m in nominal["moves"][:2]) * nominal["period_ms"] - hold_ms
    )
    indices = np.unique(
        np.append(
            np.linspace(0, len(trajectory) - 1, count).round().astype(int),
            [nominal.get("wrist_ready_ms", 0), home_ms, home_ms + hold_ms],
        )
    )
    target = nominal["target"]
    title = "J5 优先复位" if nominal.get("wrist_first") else "同步复位"
    description = ""
    if nominal.get("cable_limited"):
        q6 = np.degrees(np.asarray(trajectory)[:, 5])
        lo, hi = j6_cable.snapshot_bounds(nominal)
        j6_cable.check_trace(q6, (lo, hi))
        margin = min(q6.min() - lo, hi - q6.max())
        description = (
            f"J6 限位为 {lo:.3f}° 至 {hi:.3f}°。"
            f"同步复位目标为 {SYNC_STAGE[5]:g}°，仿真中距限位边界最近 {margin:.3f}°。"
        )
    if target:
        title += "与" + (
            "指定位姿" if target["request"]["kind"] == "MOVEP" else "指定关节角"
        )
        xyz = "，".join(f"{v:.2f}" for v in target["end_tcp"][:3])
        angles = "，".join(f"{v:.2f}" for v in target["end_tcp"][3:])
        description += f"目标坐标为（{xyz}）mm，姿态 RPY 为（{angles}）°。"
    if nominal.get("wrist_first"):
        description += f"先让 J5 到 {nominal['wrist_target_deg']:.2f}°，其余轴保持当前位置。随后 J5 保持，五轴联动。"
        move = nominal["moves"][1]
        description += (
            f"计划用时 {move['duration_ms'] / 1000:g} 秒，"
            f"运动超时为 {move['motion_timeout_ms'] / 1000:g} 秒。"
        )
    torques = ""
    if hold_ms:
        home = nominal["moves"][1]
        if not target:
            title += "与到位保持"
        description += f"复位后六轴保持 {hold_ms / 1000:g} 秒。"
        torques = "<section><article><h2>复位阶段的六轴力矩估计</h2><table><thead><tr><th>关节</th><th>复位峰值（N·m）</th><th>到位保持峰值（N·m）</th><th>保持误差峰值（°）</th></tr></thead><tbody>"
        for i, (peak, holding, error) in enumerate(
            zip(
                home["peak_effort_nm"],
                home["hold_peak_nm"],
                home["hold_max_error_deg"],
                strict=True,
            ),
            1,
        ):
            torques += f"<tr><td>J{i}</td><td>{peak:.3f}</td><td>{holding:.3f}</td><td>{error:.3f}</td></tr>"
        torques += "</tbody></table><p>以上为模型估计。仿真中六轴始终受控，未验证实机切断扭矩后的机械保持能力。</p></article></section>"
    with mj.Renderer(model.model, height=480, width=640) as renderer:
        for i in indices:
            model.data.qpos[:] = trajectory[i]
            mj.mj_forward(model.model, model.data)
            renderer.update_scene(model.data, camera=camera)
            buf = BytesIO()
            Image.fromarray(renderer.render()).save(buf, "WEBP", quality=85)
            frames.append(
                [
                    int(i),
                    np.degrees(trajectory[i]).round(2).tolist(),
                    base64.b64encode(buf.getvalue()).decode("ascii"),
                    (model.data.site("tcp").xpos * 1000).round(2).tolist(),
                ]
            )
    html = (ROOT / "home_preview.html").read_text()
    return (
        html.replace("/*FRAMES*/[]", json.dumps(frames, allow_nan=False))
        .replace("{{TITLE}}", title)
        .replace("{{GOAL}}", description)
        .replace("/*HOME*/0", str(home_ms))
        .replace("/*HOLD*/0", str(hold_ms))
        .replace("/*WRIST*/0", str(nominal.get("wrist_ready_ms", 0)))
        .replace("<!-- TORQUES -->", torques)
        .replace("{{START}}", escape(nominal["measured_at"][:19].replace("T", " ")))
        .replace("{{CLEARANCE}}", f"{nominal['clearance_mm']:.1f}")
        .replace(
            "{{ASSIST}}",
            "通过" if result["without_feedforward"]["completed"] else "未通过",
        )
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot", type=Path)
    p.add_argument("--output", type=Path, required=True)
    origins = p.add_mutually_exclusive_group()
    origins.add_argument("--from-manual", action="store_true")
    origins.add_argument(
        "--from-snapshot",
        action="store_true",
        help="使用带失能观测的实测快照作为离线起点",
    )
    targets = p.add_mutually_exclusive_group()
    targets.add_argument("--point-seed", type=int)
    targets.add_argument("--xyz", nargs=3, type=float, metavar=("X", "Y", "Z"))
    targets.add_argument(
        "--angles", nargs=6, type=float, metavar=("J1", "J2", "J3", "J4", "J5", "J6")
    )
    p.add_argument("--rpy", nargs=3, type=float)
    p.add_argument("--seconds", type=float, default=10, help="后续段秒数")
    p.add_argument("--no-render", action="store_true")
    p.add_argument(
        "--wrist-first",
        action="store_true",
        help="仿真先归位 J5，再保持 J5 并联动其余五轴",
    )
    p.add_argument(
        "--hold-ms", type=int, default=0, help="仿真到位后维持六轴控制的毫秒数"
    )
    p.add_argument(
        "--encoder-log", type=Path, help="对应静止快照的六轴 JSONL 采样，仅用于离线仿真"
    )
    p.add_argument("--virtual-rounds", type=int, choices=range(1, 31), metavar="N")
    p.add_argument("--interval-s", type=int, default=1800, help="模拟时钟的轮间秒数")
    args = p.parse_args()
    if args.virtual_rounds and all(
        v is None for v in (args.xyz, args.angles, args.point_seed)
    ):
        p.error("多轮检查需要指定后续目标")
    if not 0 <= args.interval_s <= 86400:
        p.error("模拟间隔须为 0–86400 秒")
    try:
        m, r, t = check(
            strict_loads(args.snapshot.read_text()),
            target_hold_ms=args.hold_ms,
            wrist_first=args.wrist_first,
            offset_rows=None
            if args.encoder_log is None
            else [
                strict_loads(line) for line in args.encoder_log.read_text().splitlines()
            ],
            origin=None
            if args.from_snapshot
            else MANUAL_ORIGIN
            if args.from_manual
            else ORIGIN,
            point_seed=args.point_seed,
            xyz=args.xyz,
            rpy=args.rpy,
            angles=args.angles,
            seconds=args.seconds,
        )
    except (RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
        p.error(str(exc))
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "comparison.json").write_text(
        json.dumps(r, ensure_ascii=False, allow_nan=False, indent=2)
    )
    for k, run in r.items():
        print(k, run["completed"], run["reason"], run["cycles"])
    if not r["with_gravity_model"]["completed"]:
        p.error("仿真中断，已保存诊断结果")
    if args.virtual_rounds:
        log = repeat_virtual(
            m, r["with_gravity_model"], args.virtual_rounds, args.interval_s
        )
        (args.output / "virtual-rounds.json").write_text(
            json.dumps(log, ensure_ascii=False, allow_nan=False, indent=2)
        )
        print(
            "虚拟协议回放完成",
            len(log["rounds"]),
            "轮，轮间模拟等待",
            args.interval_s,
            "秒",
        )
    if args.no_render:
        return
    page = preview(m, r, t, count=round(len(t) / 100) + 1)
    path = args.output / "index.html"
    path.write_text(page)
    print(path.resolve().as_uri())


if __name__ == "__main__":
    main()
