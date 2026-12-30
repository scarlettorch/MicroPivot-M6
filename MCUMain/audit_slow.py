"""Offline position quantization audit of the two recorded M6 verification runs.

Each recorded q_deg defines a fresh starting pose. The per-axis PM readings
come from a separate scan in that record, so this is a sensitivity study,
without time synchronization, clearance, tracking or load estimates.

All displacements use the unquantized start as origin. Tick zero represents
the initial hold. Mixed endpoints allow any subset of joints to have updated
between consecutive groups, starting with the measured pose and the hold.
"""

import argparse
import ctypes as ct
import gzip
import json
import math

import numpy as np

from m6 import ROOT
from model.generate import LIMIT_DEG
from protocol_v1_planner import forward
from trace_path import sample_path, samples_rad


CAPTURES = tuple(
    ROOT / "docs" / f"verify-arm-20261223-{stamp}.json.gz" for stamp in ("0046", "0049")
)
PERIOD_MS = 5
TICKS = 6000 // PERIOD_MS
RAD = np.float32(math.pi / 180)
METHODS = ("truncate", "nearest")


def read_capture(path):
    with gzip.open(path, "rt", encoding="utf-8") as stream:
        report = json.load(stream)
    summary = report["summary"]
    rows = report["evidence"]["samples"]
    if (
        summary["ok"] is not True
        or summary["actuation"] is not False
        or len(rows) != summary["samples"]
        or not rows
    ):
        raise ValueError("incomplete capture")
    return rows


def _alignment(row):
    tool, axes = row["tool"], row["axes"]
    if (
        row["ok"] is not True
        or row["source"] != "can_readonly"
        or row["drive_state"] != [0] * 6
        or tool != {"id": 0, "tcp": [0] * 6, "mass_g": None}
        or len(axes) != 6
    ):
        raise ValueError("expected disabled bare arm")
    for i, a in enumerate(axes):
        if (
            a["ok"] is not True
            or a["drive_state"] != 0
            or a["id"] != i + 1
            or a["master"] != 0
            or a["mode_id"] != 1
            or a["sign"] != (-1 if i == 4 else 1)
            or a["pvt_max"][0] != 12.5
            or type(a["pm_rad"]) not in (float, int)
            or not abs(a["pm_rad"]) < 12.5
        ):
            raise ValueError(f"bad J{i + 1} alignment")
    return tuple(
        np.array([a[key] for a in axes], np.float32) for key in ("pm_rad", "sign")
    )


def references(row):
    q, tool = row["q_deg"], row["tool"]
    tcp = forward(q, tool)
    xyz = [tcp[0], tcp[1], tcp[2] + 1.0]  # Omit RPY to hold starting rotation.
    end = sample_path(q, tool, "line", xyz)["q_deg"][-1]
    leg = dict(mode="line", start_deg=q, end_deg=end, target=xyz, ticks=TICKS)
    refs = np.empty((TICKS + 1, 6), np.float32)
    refs[0] = np.asarray(q, np.float32) * RAD
    refs[1:] = samples_rad(leg, tool)
    return refs


def decoded_positions(refs, pm0, sign, method):
    """Mirror VectorSpin quantize() and core/lift_codes.c with float32 operations."""
    if method not in METHODS:
        raise ValueError("unknown rounding")
    refs, pm0, sign = (np.asarray(x, np.float32) for x in (refs, pm0, sign))
    pm = pm0 + sign * (refs - refs[0])
    if not np.all(np.abs(pm) < 12.5):
        raise ValueError("position range")
    scaled = (pm + np.float32(12.5)) / np.float32(25) * np.float32(65535)
    # The C nearest rule rounds half counts upward, unlike np.rint.
    if method == "nearest":
        scaled += np.float32(0.5)
    levels = np.floor(scaled)
    if np.any((levels == 0) | (levels >= 65535)):
        raise ValueError("saturated position")
    pos = levels / np.float32(65535) * np.float32(25) - np.float32(12.5)
    decoded = refs[0] + sign * (pos - pm0)
    if not np.all(np.abs(decoded) <= np.asarray(LIMIT_DEG, np.float32) * RAD):
        raise ValueError("joint limit")
    return decoded


class BareFK:
    """Use the host library directly on radian inputs, avoiding a degree round trip."""

    def __init__(self):
        lib = ct.CDLL(str(ROOT / "build/libm6.so"))
        self.fk = lib.m6_trace_bare_fk
        rows = np.ctypeslib.ndpointer(
            dtype=np.float32, ndim=2, flags=("C_CONTIGUOUS", "ALIGNED")
        )
        self.fk.argtypes = [rows, ct.c_size_t, rows, ct.c_size_t]
        self.fk.restype = ct.c_char_p

    def __call__(self, rows):
        q = np.require(rows, dtype=np.float32, requirements=["C", "A"])
        if q.ndim != 2 or q.shape[1] != 6 or not np.isfinite(q).all():
            raise ValueError("invalid radian positions")
        out = np.empty_like(q)
        error = self.fk(q, len(q), out, len(out))
        if error:
            raise ValueError(error.decode())
        if not np.isfinite(out).all():
            raise ValueError("nonfinite FK")
        return out[:, :3]


def _xy(delta):
    return np.hypot(delta[..., 0], delta[..., 1])


def _backstep(z):
    return float(max(0, -np.diff(z, prepend=np.float32(0)).min()))


def mixed_metrics(q0, decoded, origin, fk):
    """Include all old/new subsets, without evaluating identical endpoints twice.

    The old complete group may lose height on the way to any mixed endpoint.
    Two arbitrary subsets need not be reachable in that order. For the worst
    in-step drop, only compare a subset with supersets of that subset.
    """
    old = np.vstack((q0, decoded[:-1]))
    changes = old != decoded
    count = changes.sum(axis=1)
    low = hold_low = hold_xy = back = from_old = xy = 0.0
    after_hold = math.inf
    for width in np.unique(count):
        if width == 0:
            continue  # No motion. The previous complete point is already covered.
        ticks = np.flatnonzero(count == width)
        axes = np.nonzero(changes[ticks])[1].reshape(len(ticks), width)
        masks = np.arange(1 << width)
        bits = (masks[:, None] >> np.arange(width)) & 1
        selected = np.zeros((len(ticks), len(masks), 6), bool)
        selected[np.arange(len(ticks))[:, None], :, axes] = bits.T
        q = np.where(selected, decoded[ticks, None, :], old[ticks, None, :])
        delta = fk(q.reshape(-1, 6)).reshape(len(ticks), len(masks), 3) - origin
        z = delta[..., 2]
        low = min(low, float(z.min()))
        horizontal = _xy(delta)
        if ticks[0] == 0:
            hold_low = min(hold_low, float(z[0].min()))
            hold_xy = float(horizontal[0].max())
            after_hold = min(after_hold, float(z[0, -1]))
        if ticks[-1] > 0:
            after_hold = min(after_hold, float(z[ticks > 0].min()))
        xy = max(xy, float(horizontal.max()))
        from_old = max(from_old, float((z[:, 0] - z.min(axis=1)).max()))
        before, after = np.nonzero((masks[:, None] & masks) == masks[:, None])
        back = max(back, float((z[:, before] - z[:, after]).max()))
    return {
        "mixed_hold_min_dz_mm": hold_low,
        "mixed_hold_max_xy_mm": hold_xy,
        "mixed_after_hold_min_dz_mm": after_hold if count[0] else low,
        "mixed_min_dz_mm": low,
        "mixed_max_xy_mm": xy,
        "mixed_max_from_old_mm": from_old,
        "mixed_max_backstep_mm": back,
    }


def audit_sample(row, fk):
    pm0, sign = _alignment(row)
    refs = references(row)
    baseline = fk(refs)
    origin = baseline[0]
    ideal = baseline - origin
    result = {
        "received_at": row["received_at"],
        "ideal": {
            "min_dz_mm": float(ideal[:, 2].min()),
            "end_dz_mm": float(ideal[-1, 2]),
            "max_xy_mm": float(_xy(ideal).max()),
            "max_backstep_mm": _backstep(ideal[:, 2]),
        },
    }
    for method in METHODS:
        q = decoded_positions(refs, pm0, sign, method)
        # Group adjacent repeats for FK, then restore every 5 ms sample.
        changes = np.r_[True, np.any(q[1:] != q[:-1], axis=1)]
        delta = fk(q[changes])[np.cumsum(changes) - 1] - origin
        z = delta[:, 2]
        result[method] = {
            "hold_dz_mm": float(z[0]),
            "hold_xy_mm": float(_xy(delta[0])),
            "hold_error_mm": float(np.linalg.norm(delta[0])),
            "min_dz_mm": float(z.min()),
            "end_dz_mm": float(z[-1]),
            "max_xy_mm": float(_xy(delta).max()),
            "max_backstep_mm": _backstep(z),
            "max_abs_z_error_mm": float(np.abs(z - ideal[:, 2]).max()),
            **mixed_metrics(refs[0], q, origin, fk),
        }
    return result


def audit_capture(path, *, per_sample=False):
    fk = BareFK()
    samples = [audit_sample(row, fk) for row in read_capture(path)]
    report = {"capture": path.name, "samples": len(samples)}
    for method in ("ideal", *METHODS):
        by_key = {key: [s[method][key] for s in samples] for key in samples[0][method]}
        report[method] = {
            "range": {k: [min(v), max(v)] for k, v in by_key.items()},
            "negative_count": {
                k: sum(x < 0 for x in v)
                for k, v in by_key.items()
                if k.endswith("dz_mm") and k != "end_dz_mm"
            },
        }
    if per_sample:
        report["results"] = samples
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--per-sample", action="store_true", help="include each capture timestamp"
    )
    args = parser.parse_args()
    print(
        json.dumps(
            {
                "source": "offline_recordings",
                "actuation": False,
                "motion_permitted": False,
                "plan": "bare coupler MOVEL +1 mm Z, fixed orientation",
                "duration_s": TICKS * PERIOD_MS / 1000,
                "period_ms": PERIOD_MS,
                "ticks_including_hold": TICKS + 1,
                "captures": [
                    audit_capture(p, per_sample=args.per_sample) for p in CAPTURES
                ],
            },
            indent=2,
            allow_nan=False,
        )
    )


if __name__ == "__main__":
    main()
