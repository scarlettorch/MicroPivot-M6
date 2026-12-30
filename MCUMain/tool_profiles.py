"""Versioned end-effector descriptors shared with MCU control-v1.

All positions are millimetres in the firmware ``flange`` frame. Fixed-axis
RX/RY/RZ angles are degrees. ``height_mm`` is the working point's axial Z
coordinate, so it must agree with ``center_mm[2]`` and ``tcp[2]``.

The geometry in ``TOOL_CATALOG`` was measured from the STEP files in the
project ``step`` directory.  See ``protocol/tool-catalog.json`` for provenance.
"""

from __future__ import annotations

import copy
import math
import re


TYPE_MAX = 32
RETENTION_MM = 80.0
TYPE_RE = re.compile(r"[A-Za-z0-9_-]{1,32}\Z")
TOOL_KEYS = {
    "id",
    "type",
    "height_mm",
    "center_mm",
    "tcp",
    "radius_mm",
    "mass_g",
}


def _number(value, name, *, minimum=None, maximum=None):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("tool_invalid")
    value = float(value)
    if minimum is not None and value < minimum:
        raise ValueError("tool_invalid")
    if maximum is not None and value > maximum:
        raise ValueError("tool_invalid")
    return value


def _vector(values, count, kinds, name):
    if not isinstance(values, list) or len(values) != count:
        raise ValueError("tool_invalid")
    out = []
    for index, value in enumerate(values):
        low, high = kinds[index] if isinstance(kinds[0], tuple) else kinds
        out.append(_number(value, name, minimum=low, maximum=high))
    return out


def normalize_tool(tool):
    """Validate and return a detached canonical descriptor.

    Raises ``ValueError('tool_invalid')`` for the stable protocol error code
    used by both the virtual endpoint and the native client.
    """
    if not isinstance(tool, dict) or set(tool) != TOOL_KEYS:
        raise ValueError("tool_invalid")
    tool_id = tool["id"]
    if type(tool_id) is not int or not 0 <= tool_id <= 65535:
        raise ValueError("tool_invalid")
    kind = tool["type"]
    if not isinstance(kind, str) or not TYPE_RE.fullmatch(kind):
        raise ValueError("tool_invalid")
    height = _number(tool["height_mm"], "height_mm", minimum=0, maximum=80)
    center = _vector(
        tool["center_mm"],
        3,
        [(-80, 80), (-80, 80), (0, 80)],
        "center_mm",
    )
    tcp = _vector(
        tool["tcp"],
        6,
        [(-80, 80), (-80, 80), (0, 80), (-180, 180), (-180, 180), (-180, 180)],
        "tcp",
    )
    radius = _number(tool["radius_mm"], "radius_mm", minimum=0, maximum=2000)
    mass = tool["mass_g"]
    if mass is not None:
        mass = _number(mass, "mass_g", minimum=0, maximum=3e38)
    if abs(center[2] - height) > 0.001 or any(
        abs(a - b) > 0.001 for a, b in zip(center, tcp[:3], strict=True)
    ):
        raise ValueError("tool_invalid")
    length = math.sqrt(math.fsum(v * v for v in center))
    if length > RETENTION_MM + 1e-6 or (length > 0 and radius <= 0):
        raise ValueError("tool_invalid")
    if kind == "bare" and (
        length != 0 or height != 0 or radius != 0 or any(tcp[3:])
    ):
        raise ValueError("tool_invalid")
    return {
        "id": tool_id,
        "type": kind,
        "height_mm": height,
        "center_mm": center,
        "tcp": tcp,
        "radius_mm": radius,
        "mass_g": mass,
    }


TOOL_CATALOG = {
    "bare": {
        "id": 0,
        "type": "bare",
        "height_mm": 0.0,
        "center_mm": [0.0, 0.0, 0.0],
        "orientation_deg": [0.0, 0.0, 0.0],
        "radius_mm": 0.0,
        "mass_g": None,
    },
    "suction": {
        "id": 2,
        "type": "suction",
        "height_mm": 79.2,
        "center_mm": [-4.5, -7.79423, 79.2],
        "orientation_deg": [0.0, 0.0, 60.0],
        "radius_mm": 28.5,
        "mass_g": None,
    },
    "probe": {
        "id": 1,
        "type": "probe",
        "height_mm": 59.8,
        "center_mm": [0.0, 0.0, 59.8],
        "orientation_deg": [0.0, 0.0, 60.0],
        "radius_mm": 28.5,
        "mass_g": None,
    },
}


def catalog_tool(kind):
    """Return the validated catalog descriptor for ``kind``."""
    entry = TOOL_CATALOG.get(kind)
    if entry is None:
        raise ValueError("tool_invalid")
    return normalize_tool(
        {
            "id": entry["id"],
            "type": entry["type"],
            "height_mm": entry["height_mm"],
            "center_mm": list(entry["center_mm"]),
            "tcp": list(entry["center_mm"]) + list(entry["orientation_deg"]),
            "radius_mm": entry["radius_mm"],
            "mass_g": entry["mass_g"],
        }
    )


def make_tool(
    kind,
    *,
    height_mm=None,
    center_mm=None,
    orientation_deg=None,
    radius_mm=None,
    mass_g=None,
    tool_id=None,
):
    """Build a descriptor from docking/readout values.

    ``center_mm`` may be an ``[x, y, z]`` working point or an ``[x, y]``
    centre paired with ``height_mm``.  Known kinds inherit omitted catalog
    defaults, which makes a height-only update convenient.  Unknown kinds
    must provide their centre and conservative collision radius.
    """
    if not isinstance(kind, str) or not TYPE_RE.fullmatch(kind):
        raise ValueError("tool_invalid")
    default = TOOL_CATALOG.get(kind)
    if center_mm is None:
        if default is None and height_mm is None:
            raise ValueError("tool_invalid")
        center = list(default["center_mm"]) if default else [0.0, 0.0, 0.0]
        if height_mm is not None:
            center[2] = height_mm
    elif isinstance(center_mm, (list, tuple)):
        if len(center_mm) == 2:
            if height_mm is None:
                if default is None:
                    raise ValueError("tool_invalid")
                height_mm = default["height_mm"]
            center = [*center_mm, height_mm]
        elif len(center_mm) == 3:
            center = list(center_mm)
        else:
            raise ValueError("tool_invalid")
    else:
        raise ValueError("tool_invalid")

    if height_mm is None:
        height_mm = center[2]

    if orientation_deg is None:
        orientation = list(default["orientation_deg"]) if default else [0.0, 0.0, 0.0]
    else:
        orientation = list(orientation_deg)
    if radius_mm is None:
        if default is None:
            raise ValueError("tool_invalid")
        radius_mm = default["radius_mm"]
    if tool_id is None:
        tool_id = default["id"] if default else 0
    return normalize_tool(
        {
            "id": tool_id,
            "type": kind,
            "height_mm": height_mm,
            "center_mm": center,
            "tcp": center + orientation,
            "radius_mm": radius_mm,
            "mass_g": mass_g,
        }
    )


def describe(tool):
    """Return a compact detached mapping suitable for logs and comparisons."""
    return copy.deepcopy(normalize_tool(tool))


def same_tool(left, right, *, position_tol_mm=0.01, angle_tol_deg=0.01):
    """Compare two descriptors with tolerances suitable for serialized floats."""
    left = normalize_tool(left)
    right = normalize_tool(right)
    if left["id"] != right["id"] or left["type"] != right["type"]:
        return False
    for key, tolerance in (
        ("height_mm", position_tol_mm),
        ("radius_mm", position_tol_mm),
    ):
        if abs(left[key] - right[key]) > tolerance:
            return False
    for key, values in (("center_mm", 3), ("tcp", 6)):
        for index in range(values):
            tolerance = position_tol_mm if index < 3 else angle_tol_deg
            if abs(left[key][index] - right[key][index]) > tolerance:
                return False
    if (left["mass_g"] is None) != (right["mass_g"] is None):
        return False
    return left["mass_g"] is None or abs(left["mass_g"] - right["mass_g"]) <= 0.01


def effective_radius(spec, tool):
    """Combine the zone-wide tool allowance with the installed tool radius."""
    zone = float(spec.get("tool_radius_mm", 0.0))
    radius = tool.get("radius_mm", 0.0) if isinstance(tool, dict) else 0.0
    return max(zone, float(radius))

