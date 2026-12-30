"""Tool exchange and pose previews. No access to actuator commands."""

import ctypes as ct
import json
import math

import numpy as np

from m6 import F6, FP, ROOT


def vector(values, n, limit):
    if (
        not isinstance(values, list)
        or len(values) != n
        or not all(type(v) in (int, float) and abs(v) <= limit for v in values)
    ):
        raise ValueError("invalid_vector")
    return values


def numbers(values):
    return " ".join(format(float(v), ".9g") for v in values)


def tool_command(profile):
    if not isinstance(profile, dict):
        raise ValueError("tool_invalid")
    if set(profile) == {"length_mm"}:
        length = vector([profile["length_mm"]], 1, 80)[0]
        if length < 0:
            raise ValueError("tool_length")
        return "tool " + numbers([length])
    if {"type", "height_mm", "center_mm", "radius_mm"} & set(profile):
        from tool_profiles import normalize_tool

        try:
            profile = normalize_tool(profile)
        except ValueError as exc:
            raise ValueError("tool_invalid") from exc
        mass = profile.get("mass_g")
        return f"tool {profile['id']} " + numbers(
            profile["tcp"] + ([] if mass is None else [mass])
        )
    if set(profile) not in ({"id", "tcp"}, {"id", "tcp", "mass_g"}):
        raise ValueError("tool_invalid")
    code = profile["id"]
    tcp = vector(profile["tcp"], 6, 180)
    mass = profile.get("mass_g")
    if (
        type(code) is not int
        or not 0 <= code <= 65535
        or math.hypot(*tcp[:3]) > 80
        or tcp[2] < 0
    ):
        raise ValueError("tool_invalid")
    if mass is not None and (type(mass) not in (int, float) or not 0 <= mass <= 3e38):
        raise ValueError("tool_mass")
    return f"tool {code} " + numbers(tcp + ([] if mass is None else [mass]))


def rotation(rpy_deg):
    x, y, z = np.deg2rad(rpy_deg)
    a, b, c = np.cos([x, y, z])
    u, v, w = np.sin([x, y, z])
    return np.array(
        [
            [c * b, c * v * u - w * a, c * v * a + w * u],
            [w * b, w * v * u + c * a, w * v * a - c * u],
            [-v, b * u, b * a],
        ]
    )


def rpy(r):
    c = math.hypot(r[0, 0], r[1, 0])
    return np.degrees(
        [
            math.atan2(r[2, 1], r[2, 2]) if c > 1e-9 else 0,
            math.atan2(-r[2, 0], c),
            math.atan2(r[1, 0], r[0, 0]) if c > 1e-9 else math.atan2(-r[0, 1], r[1, 1]),
        ]
    ).tolist()


def target(request, state):
    if not isinstance(request, dict) or "xyz_mm" not in request:
        raise ValueError("xyz_mm")
    xyz = vector(request["xyz_mm"], 3, 1000)
    mode = set(request) - {"xyz_mm", "approach_mm"}
    if not mode:
        angles = state["tcp"][3:]
    elif mode == {"rpy_deg"}:
        angles = vector(request["rpy_deg"], 3, 180)
    elif mode == {"tilt_deg"}:
        tilt, az, spin = vector(request["tilt_deg"], 3, 360)
        if not 0 <= tilt <= 180:
            raise ValueError("tilt_deg")
        angles = rpy(rotation([180, -tilt, az]) @ rotation([0, 0, spin]))
    else:
        raise ValueError("orientation")
    dist = vector([request.get("approach_mm", 0)], 1, 80)[0]
    if dist < 0:
        raise ValueError("approach_mm")
    return xyz + angles, dist


def local_plan(state, seed, verb, goal):
    # This call must never reset the running simulation controller.
    query = ct.CDLL(str(ROOT / "build/libm6.so")).m6_query_from
    query.argtypes = [FP, FP, ct.c_char_p, FP, ct.c_char_p, ct.c_size_t]
    query.restype = ct.c_int
    offset = (
        state["tool"]["tcp"] if "tool" in state else [0, 0, state["tool_mm"], 0, 0, 0]
    )
    buf = ct.create_string_buffer(960)
    query(F6(*offset), F6(*seed), verb.encode(), F6(*goal), buf, len(buf))
    return json.loads(buf.value)


def preview(request, state, remote=None):
    if not state.get("ok") or state.get("mode") not in ("idle", "readonly"):
        return {"ok": False, "error": "no_idle_feedback"}
    if state["mode"] == "readonly" and (
        state.get("drive_state") != [0] * 6
        or not all(abs(v) <= 0.05 for v in vector(state["velocity_rad_s"], 6, 30))
    ):
        return {"ok": False, "error": "not_stationary_disabled"}
    pose, approach = target(request, state)
    seed = vector(state["q_deg"], 6, 180.001)

    def query(verb, goal):
        if remote is None:
            return local_plan(state, seed, verb, goal)
        result = remote(verb + " " + numbers(goal))
        if result.get("ok") and (
            result.get("source") != "can_readonly"
            or result.get("actuation") is not False
            or max(
                abs(v - s)
                for v, s in zip(vector(result["start_deg"], 6, 180.001), seed)
            )
            > 0.2
        ):
            raise ValueError("feedback_changed")
        return result

    solutions = query("solutions", pose)
    if not solutions.get("ok"):
        return solutions
    entry = pose.copy()
    if approach:
        entry[:3] = (np.array(pose[:3]) - approach * rotation(pose[3:])[:, 2]).tolist()
    line = query("plan-line", entry)
    segments = []
    if line.get("ok"):
        segments.append(line)
        if approach:
            line = local_plan(state, line["end_deg"], "plan-line", pose)
            if line["ok"]:
                segments.append(line)
    return {
        "ok": True,
        "actuation": False,
        "input": state["source"],
        "planner": solutions["source"],
        "pose": pose,
        "start_deg": seed,
        "solutions_deg": solutions["solutions_deg"],
        "approach_mm": approach,
        "line": {"ok": True, "segments": segments} if line["ok"] else line,
    }
