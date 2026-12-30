"""M6 静态几何复核。独占已登记的 v13，只读采样或离线回放。"""

import argparse
from contextlib import closing
from datetime import datetime
import gzip
import json
import math
from pathlib import Path
import time

import mujoco as mj
import numpy as np

from arm_review import ReadOnly, sample
from commission import WRIST_DEVICE, require, wrist_info
from j6_panel import Workcell
from m6 import ROOT, USB
from model.generate import OFFSETS
from standstill import review
from twin_workspace import atomic_json, strict_loads
from verify_arm import _span
from wrist_trace import check_terminal_info, check_terminal_result


COUNT = 41
PERIOD = 0.075


def check_identity(info, result):
    require(type(info) is dict, "主控身份不符")
    if info.get("wrist_phase") == "fault":
        check_terminal_info(info)
        check_terminal_result(info, result)
        require(
            result["reason"] == "response_unresolved",
            "保留其他故障，停止采样",
        )
    else:
        require(
            result is None and wrist_info(info) and info["estop"] is True,
            "需要 v13 空闲且锁定",
        )


def identity(usb):
    info = usb.command("info")
    result = None
    if info.get("wrist_phase") == "fault":
        check_terminal_info(info)
        result = usb.command("wrist-result")
    check_identity(info, result)
    return info, result


def capture(port, cell):
    """No command payload supplied by the caller. Never poll an active trial."""
    usb = ReadOnly(port)
    start = identity(usb)
    rows = []
    for i in range(COUNT):
        now = time.monotonic()
        snap = sample(usb, cell)
        rows.append(
            dict(
                snap["state"],
                checked_at=snap["at"],
                api=9,
                axes=snap["axes"],
                zone_config_ok=True,
                zone_revision=cell.config["revision"],
            )
        )
        _span(
            [
                q
                for row in rows
                for q in (row["q_deg"], [a["q_deg"] for a in row["axes"]])
            ]
        )
        if i < COUNT - 1:
            time.sleep(max(0, PERIOD - (time.monotonic() - now)))
    cell.check()
    require(identity(usb) == start and not usb.port.in_waiting, "主控状态已改变")
    return dict(info=start[0], wrist_result=start[1], rows=rows)


def geometry(q):
    """Read the actual CAD anchors, keeping model values separate from measurements."""
    model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    d = mj.MjData(model)
    d.qpos[:] = np.radians(q)
    mj.mj_forward(model, d)
    a, b = (float(d.body(link).xpos[2] * 1000) for link in ("link2", "link3"))
    axis = d.body("link4").xmat.reshape(3, 3)[:, 2]
    alpha = math.degrees(math.atan2(axis[2], math.hypot(*axis[:2])))
    tip = d.body("flange").xpos * 1000
    # Mean of outer latch vertices, used only to show which side faces the base.
    latch = next(
        i
        for i in range(model.ngeom)
        if model.geom_dataid[i] == model.mesh("latch").id
        and model.geom_type[i] == mj.mjtGeom.mjGEOM_MESH
    )
    mesh = model.mesh("latch")
    verts = model.mesh_vert[mesh.vertadr[0] : mesh.vertadr[0] + mesh.vertnum[0]]
    xyz = (verts @ d.geom_xmat[latch].reshape(3, 3).T + d.geom_xpos[latch]) * 1000
    local = (xyz - tip) @ d.body("flange").xmat.reshape(3, 3)
    outer = xyz[np.hypot(local[:, 0], local[:, 1]) > 32]
    require(len(outer) > 0, "快换拨片网格与装配不符")
    tab = outer.mean(axis=0)
    return dict(
        shoulder_mm=a,
        elbow_mm=b,
        rise_mm=b - a,
        link_mm=OFFSETS[2][2],
        forearm_elevation_deg=alpha,
        flange_xyz_mm=tip.tolist(),
        tab_xyz_mm=tab.tolist(),
        tab_radial_change_mm=float(math.hypot(*tab[:2]) - math.hypot(*tip[:2])),
    )


def analyse(raw):
    info, result, rows = raw["info"], raw["wrist_result"], raw["rows"]
    require(len(rows) == COUNT, "静止采样数量不符")

    check_identity(info, result)
    pose = review(rows, snapshot=True)
    _span(
        [q for row in rows for q in (row["q_deg"], [a["q_deg"] for a in row["axes"]])]
    )
    require(pose["timeout_ticks"] == [[2000]] * 6, "超时读数变化")
    pm = np.degrees([[a["pm_rad"] for a in s["axes"]] for s in rows])
    xout = np.degrees([[a["xout_rad"] for a in s["axes"]] for s in rows])
    _span(pm.tolist())
    require(
        all(max(a["mos_c"], a["motor_c"]) < 55 for s in rows for a in s["axes"]),
        "温度异常",
    )
    values = geometry(pose["q_deg"])
    require(math.dist(values["flange_xyz_mm"], pose["tcp"][:3]) < 0.01, "模型不一致")
    return dict(
        pose,
        firmware=info["firmware"],
        phase=info["wrist_phase"],
        wrist_result=result,
        zone_revision=rows[0]["zone_revision"],
        geometry=values,
        raw_pm_range_deg=np.ptp(pm, axis=0).tolist(),
        raw_pm_minus_xout_deg=np.mean((pm - xout + 180) % 360 - 180, axis=0).tolist(),
        motion_permitted=False,
        note="v13 静止样本。几何量是模型预测。原始 PM 与 XOUT 之差不能当作零偏。",
    )


def run():
    out = ROOT / "build/readings"
    out.mkdir(parents=True, exist_ok=True)
    cell = Workcell()
    usb = USB(str(WRIST_DEVICE))
    with closing(usb.port):
        raw = capture(usb, cell)
    path = out / datetime.now().strftime("calibration-%Y%m%d-%H%M%S-%f.json.gz")
    with gzip.open(path, "xt", encoding="utf-8") as f:
        json.dump(raw, f, ensure_ascii=False, allow_nan=False)
    return path


def load(path):
    with gzip.open(path, "rb") as f:
        data = f.read(512001)
    require(len(data) <= 512000, "复核文件过长")
    return analyse(strict_loads(data))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_mutually_exclusive_group(required=True)
    actions.add_argument(
        "--capture", action="store_true", help="采集 41 组静止六轴反馈"
    )
    actions.add_argument("--replay", type=Path, help="只读本机 .json.gz 存档")
    args = parser.parse_args(argv)
    try:
        path = run() if args.capture else args.replay
        result = load(path)
        if args.capture:
            atomic_json(path.with_suffix(""), result)
            print(path)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2))
    except (OSError, ValueError, KeyError, TypeError, EOFError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
