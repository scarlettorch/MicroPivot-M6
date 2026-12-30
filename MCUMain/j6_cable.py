"""Signed J6 angles. Online bounds come from the board, offline from the model."""

import numpy as np

from model.generate import LIMIT_DEG

# Only the historical shell diagnostic uses this staged target and margin.
STAGE_DEG = -91.0
MARGIN = 2.0
LOW, HIGH = -float(LIMIT_DEG[5]), float(LIMIT_DEG[5])
MODEL = (LOW, HIGH)


def check_board(row):
    bounds = row.get("j6_limits_deg")
    if (not isinstance(bounds, (tuple, list)) or len(bounds) != 2
            or any(type(x) not in (int, float) for x in bounds)
            or not LOW <= bounds[0] < bounds[1] <= HIGH
            or row.get("j6_margin_deg", MARGIN) != MARGIN):
        raise RuntimeError("主控 J6 限位配置无效")
    return tuple(bounds)


def snapshot_bounds(snapshot):
    if snapshot:
        for source in (snapshot, snapshot.get("plan"), snapshot.get("observation")):
            if source and "j6_limits_deg" in source:
                return check_board(source)
    return MODEL


def allowed(deg, pad=MARGIN, bounds=MODEL):
    low, high = bounds
    return bool(0 <= pad and LOW <= low < high <= HIGH and low + pad <= deg <= high - pad)


def check(deg, pad=MARGIN, bounds=MODEL):
    if not allowed(deg, pad, bounds):
        raise RuntimeError(
            f"J6 限位，{deg:.4f}° 超出 {bounds[0] + pad:.4f}° 至 {bounds[1] - pad:.4f}°"
        )


def check_trace(deg, bounds=MODEL):
    trace = np.asarray(deg, dtype=float)
    if not trace.size or not np.isfinite(trace).all():
        raise RuntimeError("J6 轨迹缺失")
    check(float(trace.min()), 0, bounds)
    check(float(trace.max()), 0, bounds)
