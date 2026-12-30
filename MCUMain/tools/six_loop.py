"""离线六轴闭环试验。关闭模型内置重力补偿，使用主机版控制库和模拟 MIT 回包。"""

import argparse
import ctypes as ct
import json
from pathlib import Path

import mujoco as mj
import numpy as np

import j6_cable
from commission import check_pose, require
from m6 import ROOT, F6, FP
from protocol_v1_planner import PlanError, forward, plan
from tools.trip_compare import Cell, goals, workcell
from twin_workspace import BARE, load_zones, strict_loads
from verify_arm import _check_state, _span
from wrist_trace import check_terminal_info, check_terminal_result
from zones import ZoneChecker

ARCHIVE = ROOT / "docs/arm-after-fixture-20261223.json"
CELL_REVISION = "e2defb5038e24c619d5cbf9188d8595a"
AT_TARGET = 4  # core/lift_control.h
SPEED = np.array([0.35] * 3 + [0.5] * 3)


class Inputs(ct.Structure):
    _fields_ = [(key, F6) for key in ("position", "kp", "kd", "bias", "reference")] + [
        ("axis", ct.c_uint),
        ("replies", ct.c_uint),
        ("phase", ct.c_uint),
        ("wrist_ready", ct.c_uint),
    ]


def library():
    lib = ct.CDLL(str(ROOT / "build/libm6_test_plant.so"))
    vector = np.ctypeslib.ndpointer(dtype=np.float64, shape=(6,), flags="C_CONTIGUOUS")
    lib.test_plant_new.argtypes = []
    lib.test_plant_new.restype = ct.c_void_p
    lib.test_plant_new_passive.argtypes = []
    lib.test_plant_new_passive.restype = ct.c_void_p
    lib.test_plant_free.argtypes = [ct.c_void_p]
    lib.test_plant_free.restype = None
    lib.test_plant_drop_reply.argtypes = [ct.c_void_p, ct.c_uint]
    lib.test_plant_drop_reply.restype = ct.c_bool
    lib.test_plant_preview.argtypes = [ct.c_void_p]
    lib.test_plant_preview.restype = ct.c_bool
    lib.test_plant_hold_profile.argtypes = [ct.c_void_p, vector, ct.c_uint, ct.c_bool]
    lib.test_plant_hold_profile.restype = ct.c_bool
    lib.test_plant_begin_move.argtypes = [
        ct.c_void_p,
        ct.POINTER(Cell),
        vector,
        vector,
        vector,
        FP,
        ct.c_uint,
        ct.c_uint,
        ct.c_int,
        FP,
        ct.c_uint32,
        FP,
    ]
    lib.test_plant_begin_move.restype = ct.c_bool
    lib.test_plant_duration_ms.argtypes = [ct.c_void_p]
    lib.test_plant_duration_ms.restype = ct.c_uint32
    lib.m6_move_budget_ms.argtypes = [ct.c_uint32]
    lib.m6_move_budget_ms.restype = ct.c_uint32
    lib.test_plant_step.argtypes = [
        ct.c_void_p,
        vector,
        vector,
        vector,
        ct.c_bool,
        ct.POINTER(Inputs),
    ]
    lib.test_plant_step.restype = ct.c_char_p
    return lib


def initial():
    record = strict_loads(ARCHIVE.read_text(encoding="utf-8"))["readback"]
    require(
        record["actuation"] is False
        and record["motion_permitted"] is False
        and record["terminal_unchanged"] is True,
        "需要停机记录",
    )
    check_terminal_info(record["info"])
    check_terminal_result(record["info"], record["result"])
    rows = record["states"]
    require(
        len(rows) >= 2 and all(a["at"] < b["at"] for a, b in zip(rows, rows[1:])),
        "缺少连续复读",
    )
    for row in rows:
        state = row["state"]
        _check_state(state)
        check_pose(forward(state["q_deg"], BARE), state["tcp"])
    _span([r["state"]["q_deg"] for r in rows])
    return rows[-1]


def run(
    *,
    gravity=True,
    drop_axis=0,
    drop_after_joint_ms=None,
    cable_limited=False,
    axis=None,
    direction=None,
    joints=None,
    duration_ms=None,
    return_home=False,
    snapshot=None,
    expected_revision=CELL_REVISION,
    trajectory=None,
    point_xyz_mm=None,
    point_rpy_deg=None,
    next_joints=None,
    point_duration_ms=10000,
    passive=False,
    target_hold_ms=0,
    encoder_offsets_deg=None,
    wrist_first=False,
):
    require(
        type(wrist_first) is bool
        and (
            not wrist_first
            or (joints is not None and not passive and snapshot is not None)
        ),
        "先复位 J5 需要带保持的六轴仿真",
    )
    require(
        type(target_hold_ms) is int
        and 0 <= target_hold_ms <= 30000
        and target_hold_ms % 5 == 0
        and (not target_hold_ms or joints is not None),
        "到位保持时间须为 0 到 30000 毫秒内的 5 毫秒整数倍",
    )
    offsets = (
        np.zeros(6)
        if encoder_offsets_deg is None
        else np.asarray(encoder_offsets_deg, dtype=float)
    )
    require(offsets.shape == (6,) and np.all(np.abs(offsets) <= 2), "六轴仿真偏置无效")
    require(
        type(passive) is bool
        and (not passive or (snapshot is not None and joints is not None)),
        "被动保持仿真需要六轴快照和关节目标",
    )
    require(
        type(gravity) is bool and type(drop_axis) is int and 0 <= drop_axis <= 6,
        "无效测试条件",
    )
    require(type(return_home) is bool, "返回模式无效")
    if axis is not None or direction is not None:
        require(
            type(axis) is int
            and 1 <= axis <= 6
            and type(direction) is int
            and direction in (-1, 1)
            and joints is None
            and duration_ms is None,
            "点动需指定 J1 到 J6 及方向，时长固定",
        )
        names = ["hold", "step"]
    elif joints is not None:
        duration_ms = 6000 if duration_ms is None else duration_ms
        require(
            type(duration_ms) is int
            and 100 <= duration_ms <= 120000
            and duration_ms % 5 == 0,
            "时长应为 100 到 120000 毫秒内的 5 毫秒整数倍",
        )
        require(
            isinstance(joints, (list, tuple))
            and len(joints) == 6
            and all(type(v) in (int, float) and -1e6 <= v <= 1e6 for v in joints),
            "目标需要 J1 到 J6 的六个有限角度值",
        )
        names = ["hold", "joints"]
    else:
        require(duration_ms is None and not return_home, "需先指定点动或六轴目标")
        names = ["hold", "up", "turned", "straight", "home"]
    require(
        drop_after_joint_ms is None
        or (
            type(drop_after_joint_ms) is int
            and drop_axis > 0
            and joints is not None
            and 0 <= drop_after_joint_ms < duration_ms
            and drop_after_joint_ms % 5 == 0
        ),
        "延迟丢包需要指定关节运动、故障轴和段内的 5 毫秒周期",
    )
    if point_rpy_deg is not None:
        require(
            point_xyz_mm is not None
            and isinstance(point_rpy_deg, (list, tuple))
            and len(point_rpy_deg) == 3
            and all(type(v) in (int, float) and abs(v) <= 180 for v in point_rpy_deg),
            "无效的后续姿态角",
        )
    if point_xyz_mm is not None or next_joints is not None:
        target_values = point_xyz_mm if next_joints is None else next_joints
        require(
            snapshot is not None
            and joints is not None
            and not return_home
            and (point_xyz_mm is None) != (next_joints is None)
            and isinstance(target_values, (list, tuple))
            and len(target_values) == (3 if next_joints is None else 6)
            and all(type(v) in (int, float) and abs(v) <= 1000 for v in target_values)
            and type(point_duration_ms) is int
            and 100 <= point_duration_ms <= 120000
            and point_duration_ms % 5 == 0,
            "无效的后续坐标点",
        )
        names.append("point" if next_joints is None else "angles")
    if return_home:
        names.append("return")
    if snapshot is None:
        require(expected_revision == CELL_REVISION, "原工位版本不符")
        row = initial()
    else:
        require(
            joints is not None and snapshot["revision"] == expected_revision,
            "需要匹配工位的关节仿真起点",
        )
        require(
            snapshot["drive_state"] == [0] * 6
            and len(snapshot["q_deg"]) == 6
            and all(
                type(v) in (int, float) and abs(v) <= 180 for v in snapshot["q_deg"]
            ),
            "起点反馈无效",
        )
        row = dict(at=snapshot["at"], state=snapshot)
    start = row["state"]["q_deg"]
    require(type(cable_limited) is bool, "J6 限位配置无效")
    bounds = j6_cable.snapshot_bounds(snapshot)

    def j6_allowed(q, pad=j6_cable.MARGIN):
        return j6_cable.allowed(q, pad, bounds)
    pose = forward(start, BARE)
    targets = goals(pose) if joints is None else {}
    zones = load_zones()
    require(zones["revision"] == expected_revision, "工作区版本不符")
    cell = workcell(zones["spec"])
    lib = library()
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    require(
        model.opt.timestep == 0.001 and model.nq == model.nv == model.nu == 6,
        "M6 模型或仿真步长不符",
    )
    checker = ZoneChecker(model)
    # Use MuJoCo's implicit integration of the servo damping, including MIT
    # gain quantization and signed, decoded velocity and torque offsets.
    model.body_gravcomp[:] = 0
    data = mj.MjData(model)
    data.qpos[:] = data.ctrl[:] = np.radians(start)
    mj.mj_forward(model, data)
    require(not data.ncon and not np.any(data.qfrc_gravcomp), "模型起点或重力设置异常")
    result = dict(
        source="offline_mujoco_mit",
        actuation=False,
        motion_permitted=False,
        completed=False,
        reason=None,
        measured_at=row["at"],
        start_deg=start,
        start_tcp=pose,
        zone_revision=zones["revision"],
        cycles=0,
        replies=0,
        moves=[],
        gravity_feedforward=gravity,
        drop_axis=drop_axis,
        drop_after_joint_ms=drop_after_joint_ms,
        cable_limited=cable_limited,
        j6_limits_deg=list(bounds),
        period_ms=5,
        physics_ms=1,
        ideal_gravity_compensation=False,
        retention_model="simulated_passive" if passive else "simulated_fixture",
        encoder_offsets_deg=offsets.tolist(),
        target_hold_ms=target_hold_ms,
        wrist_first=wrist_first,
        preview_still_rad_s=[0.01] * 3 + [0.04 if wrist_first else 0.01] * 3,
        note="仅离线，使用固定电机偏置。未模拟上电、机械交接、失能下落、回差及总线延迟。",
    )

    def fail(reason, axis=0):
        result.update(
            reason=reason,
            failed_axis=axis,
            failed_move=name,
            last_deg=np.degrees(data.qpos).tolist(),
            last_tcp=forward(np.degrees(data.qpos).tolist(), BARE),
        )
        return result

    positions = [data.qpos.copy()]
    for name in names:
        target = targets.get("up" if name == "straight" else name)
        start_deg = np.degrees(data.qpos).tolist()
        joint_target = (
            start if name == "return" else joints if name == "joints" else None
        )
        move_ms = duration_ms or 800
        if cable_limited and not j6_allowed(start_deg[5]):
            return fail("j6_cable", 6)
        if name in ("point", "angles"):
            # The previous leg reached AT_TARGET. Solve from the achieved pose,
            # preserving the requested orientation, velocities and model state.
            move_ms = point_duration_ms
            if name == "point":
                xyz = list(point_xyz_mm)
                orientation = (
                    list(point_rpy_deg)
                    if point_rpy_deg is not None
                    else forward(list(joints), BARE)[3:]
                )
                target = xyz + orientation
                request = dict(kind="MOVEP", xyz_mm=xyz, rpy_deg=orientation)
            else:
                request = dict(kind="MOVEJ", q_deg=list(next_joints))
            try:
                job = plan(
                    start_deg,
                    BARE,
                    zones["spec"],
                    dict(request, duration_s=move_ms / 1000),
                    checker,
                )
            except PlanError as exc:
                return fail(exc.code)
            joint_target = job["end_deg"]
            if cable_limited and not j6_allowed(joint_target[5]):
                return fail("j6_cable", 6)
            if max(abs(a - b) for a, b in zip(joint_target, start_deg)) > 20:
                return fail("branch_change")
        goal_rad = F6()
        handle = lib.test_plant_new_passive() if passive else lib.test_plant_new()
        require(handle, "虚拟控制器初始化失败")
        try:
            if wrist_first:
                require(lib.test_plant_preview(handle), "预览参数初始化失败")
            # Each controller accepts exactly one move. Keep the model state
            # continuous across segments, including its residual velocities.
            extra = target_hold_ms // 5 if name == "joints" else 0
            require(
                lib.test_plant_hold_profile(
                    handle,
                    np.ascontiguousarray(np.radians(offsets)),
                    extra,
                    wrist_first and name == "joints",
                ),
                "仿真保持参数无效",
            )
            planned = lib.test_plant_begin_move(
                handle,
                ct.byref(cell),
                data.qpos,
                data.qvel,
                data.qfrc_actuator,
                None if target is None or joint_target is not None else F6(*target),
                drop_axis if drop_after_joint_ms is None else 0,
                axis if name == "step" else 0,
                direction if name == "step" else 0,
                None if joint_target is None else F6(*joint_target),
                move_ms,
                goal_rad,
            )
            if not planned:
                return fail("plan")
            planned_ms = lib.test_plant_duration_ms(handle)
            timeout_ms = None if name == "hold" else lib.m6_move_budget_ms(planned_ms)
            goal_deg = np.degrees(np.asarray(goal_rad, dtype=float)).tolist()
            if cable_limited and not j6_allowed(goal_deg[5]):
                return fail("j6_cable", 6)
            if target is None:
                target = forward(goal_deg, BARE)
            cmd = Inputs()
            peak, effort, tracking = np.zeros((3, 6))
            reached = None
            wrist_ready = None
            lead_others = np.zeros(6)
            wrist_error = 0.0
            hold_error = np.zeros(6)
            hold_peak = np.zeros(6)
            # The controller starts its clock at the start edge. Bound the
            # host loop separately, allowing initial alignment and final hold.
            for tick in range(1, (timeout_ms or planned_ms) // 5 + 401 + extra):
                if name == "joints" and (tick - 1) * 5 == drop_after_joint_ms:
                    require(
                        lib.test_plant_drop_reply(handle, drop_axis),
                        "未能注入模拟通信中断",
                    )
                error = lib.test_plant_step(
                    handle,
                    data.qpos,
                    data.qvel,
                    data.qfrc_actuator,
                    gravity,
                    ct.byref(cmd),
                )
                result["replies"] += cmd.replies
                if error:
                    return fail(error.decode(), cmd.axis)
                require(cmd.replies == 6, "模拟回包不完整")
                if cable_limited and not (
                    j6_allowed(np.degrees(cmd.reference[5]), 0)
                    and j6_allowed(np.degrees(cmd.position[5]), 0)
                ):
                    return fail("j6_cable", 6)
                if wrist_first and name == "joints":
                    if cmd.wrist_ready:
                        wrist_ready = tick
                        result["wrist_ready_ms"] = (
                            result["cycles"] * result["period_ms"]
                        )
                        result["wrist_target_deg"] = goal_deg[4]
                    if wrist_ready is None:
                        if (
                            np.max(
                                abs(
                                    np.delete(
                                        np.degrees(np.asarray(cmd.reference))
                                        - start_deg,
                                        4,
                                    )
                                )
                            )
                            > 0.0001
                        ):
                            return fail("early_axis_motion")
                    elif abs(cmd.reference[4] - goal_rad[4]) > 1e-6:
                        return fail("wrist_reference", 5)
                result["cycles"] += 1
                model.actuator_gainprm[:, 0] = cmd.kp
                model.actuator_biasprm[:, 1] = -np.asarray(cmd.kp)
                model.actuator_biasprm[:, 2] = -np.asarray(cmd.kd)
                data.ctrl[:] = cmd.position
                model.actuator_biasprm[:, 0] = cmd.bias
                for _ in range(5):
                    mj.mj_step(model, data)
                    if cable_limited and not j6_allowed(
                        np.degrees(data.qpos[5]), 0
                    ):
                        return fail("j6_cable", 6)
                    peak = np.maximum(peak, np.abs(data.qvel))
                    effort = np.maximum(effort, np.abs(data.qfrc_actuator))
                    tracking = np.maximum(tracking, np.abs(data.qpos - cmd.reference))
                    if wrist_first and name == "joints":
                        if wrist_ready is None:
                            lead_others = np.maximum(
                                lead_others, abs(np.degrees(data.qpos) - start_deg)
                            )
                        else:
                            wrist_error = max(
                                wrist_error,
                                abs(float(np.degrees(data.qpos[4])) - goal_deg[4]),
                            )
                    if reached is not None:
                        hold_error = np.maximum(
                            hold_error, np.abs(data.qpos - goal_rad)
                        )
                        hold_peak = np.maximum(hold_peak, np.abs(data.qfrc_actuator))
                    if data.ncon:
                        return fail("contact")
                    if not np.all(peak <= SPEED):
                        return fail("speed", int(np.argmax(peak / SPEED)) + 1)
                    positions.append(data.qpos.copy())
                mj.mj_forward(model, data)
                if data.ncon or np.any(data.qfrc_gravcomp):
                    return fail("contact_or_gravcomp")
                if cmd.phase == AT_TARGET:
                    if reached is None:
                        reached = tick
                    if tick - reached == extra:
                        break
            else:
                return fail("timeout")
            tip = forward(np.degrees(data.qpos).tolist(), BARE)
            if wrist_first and name == "joints":
                require(wrist_ready is not None, "J5 未到位")
                result["lead_other_max_deg"] = float(max(np.delete(lead_others, 4)))
                result["wrist_hold_error_deg"] = wrist_error
            check_pose(tip, target, tolerance_mm=1, tolerance_rotation=0.015)
            result["moves"].append(
                dict(
                    kind=name,
                    duration_ms=planned_ms,
                    motion_timeout_ms=timeout_ms,
                    start_deg=start_deg,
                    goal_deg=goal_deg,
                    cycles=tick,
                    arrival_cycle=reached,
                    held_ms=5 * (tick - reached),
                    hold_max_error_deg=np.degrees(hold_error).tolist(),
                    hold_peak_nm=hold_peak.tolist(),
                    end_tcp=tip,
                    end_deg=np.degrees(data.qpos).tolist(),
                    peak_effort_nm=effort.tolist(),
                    peak_speed_deg_s=np.degrees(peak).tolist(),
                    max_tracking_deg=np.degrees(tracking).tolist(),
                    tcp_error_mm=float(
                        np.linalg.norm(np.subtract(tip[:3], target[:3]))
                    ),
                )
            )
        finally:
            lib.test_plant_free(handle)
    # Split at overlapping boundaries to keep the mesh checker memory bounded.
    clearance = []
    for i in range(0, len(positions) - 1, 1000):
        audit = checker.check(zones["spec"], np.degrees(positions[i : i + 1001]), BARE)
        if not audit["ok"]:
            return fail("workcell")
        clearance.append(audit["clearance_mm"])
    require(load_zones() == zones, "工作区已变化")
    if trajectory is not None:
        trajectory.extend(positions)
    result.update(completed=True, clearance_mm=min(clearance))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="新建本地 JSON 结果")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument(
        "--axis",
        choices=[f"J{i}" for i in range(1, 7)],
        help="从保持结束时的角度点动 0.15°",
    )
    selection.add_argument(
        "--joints",
        type=float,
        nargs=6,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6"),
        help="六轴绝对目标角，单位为度",
    )
    selection.add_argument(
        "--sweep", action="store_true", help="分别从同一起点仿真六轴正反向"
    )
    parser.add_argument("--direction", choices=("positive", "negative"))
    parser.add_argument("--duration-ms", type=int, help="六轴联动时长，默认 6000 ms")
    parser.add_argument("--return-home", action="store_true", help="回到存档起始角")
    args = parser.parse_args()
    if bool(args.axis) != bool(args.direction):
        parser.error("--axis 与 --direction 需要同时指定")
    if args.duration_ms is not None and args.joints is None:
        parser.error("--duration-ms 仅用于 --joints")
    custom = args.axis or args.joints or args.sweep
    if args.return_home and not custom:
        parser.error("--return-home 需配合 --axis、--joints 或 --sweep 使用")
    print("离线仿真 | 不连接 USB 或电机 | 关节角单位 °")
    try:
        if args.sweep or args.axis:
            axes = range(1, 7) if args.sweep else [int(args.axis[1])]
            dirs = (
                (-1, 1) if args.sweep else [1 if args.direction == "positive" else -1]
            )
            reports = {
                f"J{axis}{'+' if direction > 0 else '-'}": run(
                    axis=axis, direction=direction, return_home=args.return_home
                )
                for axis in axes
                for direction in dirs
            }
        elif args.joints:
            reports = dict(
                movej=run(
                    joints=args.joints,
                    duration_ms=args.duration_ms,
                    return_home=args.return_home,
                )
            )
        else:
            reports = dict(
                nominal=run(),
                gravity_off=run(gravity=False),
                lost_reply=run(drop_axis=6),
            )
    except ValueError as exc:
        parser.error(str(exc))
    if args.output:
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(reports, stream, allow_nan=False, indent=2, ensure_ascii=False)
    for name, r in reports.items():
        print(name, r["cycles"], r["replies"], r["reason"] or "completed")
        for move in r["moves"]:
            if custom:
                print(move["kind"], "J1…J6", np.round(move["end_deg"], 4))
            else:
                print(move["kind"], np.round(move["end_tcp"], 3))
    if custom:
        return int(any(not result["completed"] for result in reports.values()))
    return int(
        not reports["nominal"]["completed"]
        or reports["gravity_off"]["reason"] != "settle"
        or reports["lost_reply"]["reason"] != "exchange"
    )


if __name__ == "__main__":
    raise SystemExit(main())
