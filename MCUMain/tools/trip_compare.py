"""Offline comparison between the portable H723 trajectory and MuJoCo."""

import ctypes as ct
import math

import numpy as np

from audit_slow import BareFK, decoded_positions, mixed_metrics, _alignment
from commission import require
from lift_check import _CodeAudit
from m6 import F6, FP, ROOT
from zones import validate_zones


def goals(pose):
    radius = math.hypot(*pose[:2])
    require(radius > 16, "起点半径不足")
    raised = list(pose)
    raised[2] += 40
    up = raised.copy()
    up[:2] = [x * (1 - 16 / radius) for x in pose[:2]]
    turned = up.copy()
    turned[5] = (turned[5] + 40 + 180) % 360 - 180
    return dict(vertical=raised, up=up, turned=turned, home=list(pose))


class Box(ct.Structure):
    _fields_ = [("low", ct.c_float * 3), ("high", ct.c_float * 3)]


class Cell(ct.Structure):
    _fields_ = [("bounds", Box), ("keepouts", Box * 16), ("count", ct.c_uint),
                ("margin", ct.c_float), ("radius", ct.c_float)]


class Report(ct.Structure):
    _fields_ = [("end_deg", F6 * 4), ("peak_deg_s", F6), ("lift", _CodeAudit),
                ("samples", ct.c_uint), ("lift_height_ok", ct.c_bool)]


def workcell(spec):
    def box(b):
        return Box(tuple(b["min"]), tuple(b["max"]))

    spec = validate_zones(spec)
    n = len(spec["keepouts"])
    require(n <= 16, "H723 最多支持 16 个禁入区")
    cell = Cell(bounds=box(spec["bounds"]), count=n, margin=spec["margin_mm"],
                radius=spec["tool_radius_mm"])
    for i, b in enumerate(spec["keepouts"]):
        cell.keepouts[i] = box(b)
    return cell


def compare(state, spec, host, moves, wide):
    cell = workcell(spec)
    c = ct.CDLL(str(ROOT / "build/libm6.so")).m6_trip_audit
    c.argtypes = [ct.c_int, FP, FP, ct.POINTER(Cell), FP, ct.POINTER(Report), ct.POINTER(F6), ct.c_uint]
    c.restype = ct.c_char_p
    pm, sign = _alignment(state)
    out = Report()
    count = 4801 if wide else 1601
    points = (F6 * count)()
    allowance = 0.12  # Geometry sensitivity only. No installed tracking bound.
    err = c(int(wide), F6(*state["q_deg"]), F6(*pm), ct.byref(cell),
            F6(*([math.radians(allowance)] * 6)), ct.byref(out), points, count)
    if err:
        raise ValueError("C 轨迹计算中止，" + err.decode())
    require(out.samples == count, "C 轨迹不完整")
    ref = np.ctypeslib.as_array(points)
    require(out.lift.samples == (1201 if wide else 601), "上抬周期不符")
    rate = np.degrees(np.abs(np.diff(ref, axis=0)).max(axis=0) * 200)
    require(np.allclose(rate, list(out.peak_deg_s), rtol=1e-6, atol=1e-5),
            "控制库关节速度复算不符")
    # Omit explicit simulation settle periods only. Keep every reference tick.
    rows = [host.refs[0]]
    for move in moves:
        i, ticks = move["start_frame"], round(move["duration_s"] * 200)
        rows.extend(host.refs[i + 1:i + 1 + ticks])
    require(len(rows) == count, "两套轨迹周期不符")
    error = np.abs(np.degrees(ref - np.asarray(rows))).max(axis=0)
    require(float(error.max()) < 0.05, f"C 轨迹与 MuJoCo 参考不符 {error}")
    decoded = decoded_positions(ref[:out.lift.samples], pm, sign, "nearest")
    fk = BareFK()
    origin = fk(ref[:1])[0]
    mixed = mixed_metrics(ref[0], decoded, origin, fk)
    require(abs(mixed["mixed_min_dz_mm"] - out.lift.min_mixed_dz_mm) <= 0.0001,
            "混合端点复算不符")
    single = fk(ref[0] + np.diag(decoded[0] - ref[0])) - origin
    return dict(
        source="host_build_of_h723_c", motion_permitted=False, actuation=False,
        samples=count, envelope_assumption_deg=allowance,
        end_deg=[list(q) for q in out.end_deg[:len(moves)]],
        peak_deg_s=list(out.peak_deg_s), max_reference_difference_deg=error.tolist(),
        first_hold_dz_per_axis_mm=single[:, 2].tolist(),
        first_hold_joint_error_deg=np.degrees(decoded[0] - ref[0]).tolist(),
        lift_height_ok=bool(out.lift_height_ok),
        lift={k: getattr(out.lift, k) for k, _ in out.lift._fields_}, mixed=mixed,
    )
