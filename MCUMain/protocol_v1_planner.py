"""Offline v1 motion plans. All poses refer to the configured tool tip.

The caller validates the request schema and checks the configuration revisions.
Each leg retains the input to the shared C planner so the simulator can sample
its time law independently of the space samples used for swept-volume checks.
"""

import math

import numpy as np

from model.generate import LIMIT_DEG
from planning import local_plan, rotation, tool_command, vector
from trace_path import MAX_SAMPLES, DurationError, sample_path

TICKS_PER_S = 200


class PlanError(ValueError):
    def __init__(self, code, detail=None):
        super().__init__(code)
        self.code = code
        self.detail = detail or {}


def _joints(q):
    try:
        vector(q, 6, 180)
    except ValueError as exc:
        raise PlanError("joint_limit") from exc
    if any(abs(v) > limit for v, limit in zip(q, LIMIT_DEG)):
        raise PlanError("joint_limit")


def _tool(tool):
    try:
        tool_command(tool)
    except ValueError as exc:
        raise PlanError("tool_invalid") from exc


def _min_ticks(seconds):
    # The C lower bound 0.1f is 20 ticks when converted back to float, not 21.
    ticks = int(seconds * TICKS_PER_S)
    return ticks + int(float(np.float32(ticks / TICKS_PER_S)) < seconds)


def _trace(start, tool, mode, target, prior_ticks=0):
    step = 0.3
    if mode == "joint":
        _joints(target)
        # Long monotone joint moves may exceed the row budget at 0.3 degrees.
        # The largest possible step is still below ZoneChecker's 2 degree cap.
        travel = math.fsum(abs(a - b) for a, b in zip(start, target))
        step = max(step, travel / (MAX_SAMPLES - 2))
    try:
        return sample_path(start, tool, mode, target, max_step_deg=step)
    except ValueError as exc:
        code = str(exc)
        if code == "sample_limit":
            # Never sign off on a truncated path.
            raise PlanError("line_failed" if mode == "line" else "too_large") from exc
        if isinstance(exc, DurationError) and exc.min_s is not None:
            ticks = prior_ticks + _min_ticks(exc.min_s)
            raise PlanError("duration", {"min_s": ticks / TICKS_PER_S}) from exc
        raise PlanError(code) from exc


def forward(q_deg, tool):
    """Return [X,Y,Z,roll,pitch,yaw] using the same C FK as a plan endpoint."""
    _joints(q_deg)
    _tool(tool)
    return _trace(q_deg, tool, "joint", q_deg)["end_tcp"]


def inverse(q_deg, tool, pose):
    """Return in-limit IK solutions ordered by joint distance, then J1..J6."""
    _joints(q_deg)
    _tool(tool)
    try:
        vector(pose, 6, 1000)
        vector(pose[3:], 3, 180)
    except ValueError as exc:
        raise PlanError("arguments") from exc
    result = local_plan({"tool": tool}, q_deg, "solutions", pose)
    if not result["ok"]:
        raise PlanError(result["error"])
    solutions = result["solutions_deg"]
    for q in solutions:
        # The C solver checks exact radian limits before converting back to
        # five decimal places. At +120 degrees J3 prints as 120.00001. Only
        # normalize solver output that maps back to the identical C float.
        for j, limit in enumerate(LIMIT_DEG):
            if abs(q[j]) > limit:
                rad = np.float32(math.pi / 180)
                if np.float32(abs(q[j])) * rad == np.float32(limit) * rad:
                    q[j] = math.copysign(limit, q[j])
        _joints(q)
    return sorted(solutions, key=lambda q: (math.dist(q_deg, q), q))


def _targets(q, tool, args):
    kind = args["kind"]
    if kind == "MOVEJ":
        return "joint", [args["q_deg"].copy()]
    if kind == "MOVEP":
        closest = inverse(q, tool, args["xyz_mm"] + args["rpy_deg"])[0]
        return "joint", [closest]
    if kind != "MOVEL":
        raise PlanError("unsupported")

    xyz, angles = args["xyz_mm"], args.get("rpy_deg", [])
    goals = [xyz + angles]
    approach = args.get("approach_mm", 0)
    if approach:
        z_axis = rotation(angles or forward(q, tool)[3:])[:, 2]
        entry = (np.asarray(xyz) - approach * z_axis).tolist()
        goals.insert(0, entry + angles)
    # Omitting RPY selects motion_line(), which holds the starting rotation
    # directly, including at an Euler singularity.
    return "line", goals


def _retime(legs, duration_s):
    minimum = sum(leg["ticks"] for leg in legs)
    min_s = minimum / TICKS_PER_S
    if duration_s is None:
        duration_s = min_s
    if not min_s <= duration_s <= 120:
        raise PlanError("duration", {"min_s": min_s})
    # Compare in seconds to avoid ceil(0.14 * 200) == 29.
    total = int(duration_s * TICKS_PER_S)
    total += int(total / TICKS_PER_S < duration_s)
    if len(legs) == 2:
        # Split extra whole ticks proportionally and preserve both minima.
        first = (total * legs[0]["ticks"] + minimum // 2) // minimum
        legs[0]["ticks"], legs[1]["ticks"] = first, total - first
    else:
        legs[0]["ticks"] = total
    return total / TICKS_PER_S


def plan(q_deg, tool, spec, args, checker):
    """Build all legs, including the approach if requested, or raise PlanError."""
    _joints(q_deg)
    _tool(tool)
    mode, targets = _targets(q_deg, tool, args)
    start = q_deg.copy()
    legs = []
    segments = 0
    for target in targets:
        trace = _trace(start, tool, mode, target, sum(leg["ticks"] for leg in legs))
        rows = trace["q_deg"]
        try:
            clearance = checker.check(spec, rows, tool)
        except ValueError as exc:
            raise PlanError("zone_invalid") from exc
        if not clearance["ok"]:
            detail = {k: clearance[k] for k in ("link", "zone", "clearance_mm")}
            raise PlanError("collision", detail)
        legs.append(
            dict(
                mode=mode,
                target=target,
                start_deg=start,
                end_deg=rows[-1],
                ticks=_min_ticks(trace["duration_s"]),
            )
        )
        start = rows[-1]
        segments += trace["segments"]
    return {
        "end_deg": start,
        "end_tcp": trace["end_tcp"],
        "duration_s": _retime(legs, args.get("duration_s")),
        "segments": segments,
        "legs": legs,
    }
