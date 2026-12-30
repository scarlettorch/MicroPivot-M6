"""Offline sampling of M6 joint and Cartesian paths in the host motion library."""

import ctypes as ct
import sys
import math

from m6 import F6, FP, ROOT
from model.generate import LIMIT_DEG
from planning import tool_command, vector

MAX_SAMPLES = 1500
_JOINT, _XYZ, _POSE = range(3)


class DurationError(ValueError):
    def __init__(self, seconds):
        super().__init__("duration")
        self.min_s = seconds if math.isfinite(seconds) and seconds > 0 else None


class _Info(ct.Structure):
    _fields_ = [
        ("samples", ct.c_uint),
        ("segments", ct.c_uint),
        ("duration_s", ct.c_float),
        ("end_tcp", F6),
    ]


def _joints(values):
    # Reject out-of-range doubles before rounding them to the C float format.
    vector(values, 6, 180)
    if any(abs(v) > limit for v, limit in zip(values, LIMIT_DEG)):
        raise ValueError("joint_limit")
    return F6(*values)


def sample_path(start_deg, tool, mode, target, *, max_step_deg=0.3):
    """Trace a joint target in degrees or a line to XYZ [mm] with optional RPY [deg].

    Omit RPY to hold the starting tool orientation. Rows are spaced by total
    absolute joint travel and include every spline knot. They are not uniform
    time samples. Invalid, infeasible or oversized requests raise ValueError.
    """
    start = _joints(start_deg)
    tool_command(tool)
    tcp = tool["tcp"] if "tcp" in tool else [0, 0, tool["length_mm"], 0, 0, 0]
    if (
        type(max_step_deg) not in (float, int)
        or not 0 < max_step_deg <= sys.float_info.max
    ):
        raise ValueError("max_step_deg")
    if mode == "joint":
        kind, goal = _JOINT, _joints(target)
    elif mode == "line":
        xyz = isinstance(target, list) and len(target) == 3
        vector(target, 3 if xyz else 6, 10000)
        if not xyz:
            vector(target[3:], 3, 360)
        kind, goal = (_XYZ if xyz else _POSE), F6(*target)
    else:
        raise ValueError("mode")

    trace = ct.CDLL(str(ROOT / "build/libm6.so")).m6_trace_path
    trace.argtypes = [
        FP,
        FP,
        ct.c_int,
        FP,
        ct.c_double,
        ct.POINTER(F6),
        ct.c_size_t,
        ct.POINTER(_Info),
    ]
    trace.restype = ct.c_char_p
    rows, info = (F6 * MAX_SAMPLES)(), _Info()
    error = trace(
        start, F6(*tcp), kind, goal, max_step_deg, rows, len(rows), ct.byref(info)
    )
    if error == b"duration":
        raise DurationError(info.duration_s)
    if error:
        raise ValueError(error.decode())
    return {
        "q_deg": [list(row) for row in rows[: info.samples]],
        "duration_s": info.duration_s,
        "segments": info.segments,
        "end_tcp": list(info.end_tcp),
    }


def samples_rad(leg, tool):
    """Compile one checked leg into fixed 5 ms control references for MuJoCo."""
    import numpy as np

    tool_command(tool)
    ticks = leg["ticks"]
    if type(ticks) is not int or not 1 <= ticks <= 24000:
        raise ValueError("duration")
    goal = leg["target"]
    if leg["mode"] == "joint":
        mode, target = _JOINT, _joints(goal)
    elif leg["mode"] == "line":
        mode = _XYZ if len(goal) == 3 else _POSE
        target = F6(*vector(goal, 3 if mode == _XYZ else 6, 10000))
    else:
        raise ValueError("mode")
    sample = ct.CDLL(str(ROOT / "build/libm6.so")).m6_trace_timed
    sample.argtypes = [FP, FP, ct.c_int, FP, ct.c_uint, ct.POINTER(F6), ct.c_size_t]
    sample.restype = ct.c_char_p
    rows = (F6 * ticks)()
    error = sample(
        _joints(leg["start_deg"]), F6(*tool["tcp"]), mode, target, ticks, rows, ticks
    )
    if error:
        raise ValueError(error.decode())
    refs = np.ctypeslib.as_array(rows)
    if not np.isfinite(refs).all() or not np.allclose(
        np.rad2deg(refs[-1]), leg["end_deg"], rtol=0, atol=0.00005
    ):
        raise ValueError("line_failed")
    return refs
