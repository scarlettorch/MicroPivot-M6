"""Compare the user's approximate observations with the archived bare-arm pose offline."""

import json
import math
from pathlib import Path

import mujoco as mj

from model.generate_envelopes import mount_boxes
from trace_path import sample_path
from twin_workspace import BARE, FILE, load_zones
from zones import ZoneChecker

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
STEM = "calibration-20261223-1156"
OUTPUT = "field-geometry-20261223"


def shoulder(snapshot, a_mm, b_mm):
    """Use the outward bend branch and the same hole centres as the worksheet."""
    q2, q3 = snapshot["q_deg"][1:3]
    if not (-75 < q2 < 0):
        raise ValueError("肩部构型与测量图不符")
    b_offset = -0.02055 * math.cos(math.radians(q3 - q2))
    length = snapshot["geometry"]["link_mm"]
    if not all(type(x) in (int, float) and math.isfinite(x) for x in [a_mm, b_mm]):
        raise ValueError("测量值异常")
    diff = b_mm - a_mm
    expected = length * math.cos(math.radians(q2)) + b_offset

    def inverse(d):
        ratio = (d - b_offset) / length
        if not math.cos(math.radians(75)) <= ratio <= 1:
            raise ValueError("超出本次肩部角度范围")
        return -math.degrees(math.acos(ratio))

    estimate = inverse(diff)
    return dict(
        observed_ba_mm=diff,
        model_ba_mm=expected,
        difference_mm=diff - expected,
        estimated_j2_deg=estimate,
        encoder_j2_deg=q2,
        difference_deg=estimate - q2,
        example_only_per_height_error_mm=1,
        example_only_j2_range_deg=[inverse(diff - 2), inverse(diff + 2)],
    )


def lifts(snapshot, calc, spec):
    """Check the original plans also with hypothetical constant J2 deviations."""
    m = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
    checker = ZoneChecker(m)
    seed = snapshot["q_deg"]
    bore = {name: round(float(half[0]), 3) for name, _, half in mount_boxes(m)}
    cases = []
    for dz in (1, 5):
        target = snapshot["tcp"][:3]
        target[2] += dz
        plan = sample_path(seed, BARE, "line", target)
        for name, j2 in zip(
            ("as_read", "ruler_estimate", "example_lower", "example_upper"),
            [seed[1], calc["estimated_j2_deg"], *calc["example_only_j2_range_deg"]],
        ):
            # Same joint sequence in each case. Do not replan from a changed seed.
            path = [q.copy() for q in plan["q_deg"]]
            for q in path:
                q[1] += j2 - seed[1]
            a, b = (checker.positions(q, BARE)[-1] for q in (path[0], path[-1]))
            cases.append(
                dict(
                    target_dz_mm=dz,
                    scenario=name,
                    j2_deg=j2,
                    start_z_mm=a[2],
                    model_delta_xyz_mm=[v - u for u, v in zip(a, b)],
                    workcell=checker.check(spec, path, BARE),
                )
            )
    return dict(half_extent_xy_mm=bore, paths=cases)


def build():
    snapshot = json.loads((DOCS / (STEM + ".json")).read_text())
    measured = json.loads((DOCS / "field-observation-20261223.json").read_text())
    if (
        snapshot["from_time"] != measured["reference_from_time"]
        or snapshot["tool_mm"] != 0
        or snapshot["tool"]["id"] != 0
    ):
        raise ValueError("数据与测量单不符")
    cfg = load_zones(FILE)
    if cfg["revision"] != snapshot["zone_revision"]:
        raise ValueError("工作区已变化，不能和旧姿态配对")
    calc = shoulder(snapshot, measured["a_mm"], measured["b_mm"])
    return dict(
        observation=measured,
        analysis=calc,
        j3_estimate_deg=None,
        j6_estimate_deg=None,
        mount_angle_deg=None,
        tab_note="侧视描述不提供沿 J6 轴的角度。未据此修改 J6 或工具坐标。",
        workcell_revision=cfg["revision"],
        **lifts(snapshot, calc, cfg["spec"]),
        geometry_only=True,
        calibrated=False,
        applied_offsets_deg=None,
        actuation=False,
        motion_permitted=False,
    )


if __name__ == "__main__":
    report = build()
    content = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    (DOCS / (OUTPUT + ".json")).write_text(content + "\n")
    print(content)
