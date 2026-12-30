"""Local encoder telemetry. No device access, control decisions or fault clearing."""

import csv
from datetime import datetime
import json
import math
from pathlib import Path
from statistics import median
from tempfile import mkdtemp

from m6 import ROOT

ARCHIVE = ROOT / "docs/local/encoders"
TRACE_CAPACITY = 17160 // 8  # 10° J5 sweep, one sample per control cycle


def trace_capacity(info):
    """Parked J5 and staged home profiles can produce an extended trace."""
    if (
        (
            info.get("axis") == 5
            or (info.get("home_leg") is True and info.get("axis") in (2, 3, 4))
        )
        and info.get("glide") is True
        and info.get("advance") is True
        and info.get("entry_active") is True
        and info.get("drive_trace") is True
    ):
        return TRACE_CAPACITY
    return 900


def new_capture():
    ARCHIVE.mkdir(mode=0o700, parents=True, exist_ok=True)
    return Path(mkdtemp(prefix=datetime.now().strftime("%Y%m%d-%H%M%S-"), dir=ARCHIVE))


def write_json(path, data):
    with path.open("x", encoding="utf-8") as f:
        print(json.dumps(data, ensure_ascii=False, allow_nan=False), file=f)


def drive_replies(info, sample):
    """Active-axis TRACK, STATUS and PM deltas. Older firmware has none."""
    if not info.get("drive_trace"):
        return []
    values = sample.get("drive")
    if not (
        isinstance(values, list)
        and len(values) <= 3
        and all(type(v) in (int, float) and math.isfinite(v) for v in values)
        and (len(values) == 3 or sample["n"] >= info["cycles"])
    ):
        raise ValueError("missing or invalid motor replies")
    j = info["axis"] - 1
    if sample["mask"] & (1 << j):
        if not values or values[min(len(values), 2) - 1] != sample["motor"][j]:
            raise ValueError("motor reply and paired sample disagree")
    elif len(values) > 1:
        raise ValueError("status reply without paired output")
    return values


def write_trace_csv(path, trace):
    """One row per tick and axis. Retain validity even for partial fault frames."""
    info, samples = trace["info"], trace["samples"]
    if not (
        info["phase"] in ("done", "fault")
        and info["disabled"] is True
        and type(info["axis"]) is int
        and 1 <= info["axis"] <= 6
        and type(info["cycles"]) is int
        and 0 <= info["cycles"] <= len(samples)
        and len(samples)
        == info["trace_count"]
        <= min(trace_capacity(info), info["cycles"] + 1)
    ):
        raise ValueError("invalid trace header")
    with path.open("x", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "tick",
                "ms",
                "axis",
                "active_axis",
                "mask",
                "valid",
                "ref_delta_deg",
                "motor_delta_deg",
                "out_delta_deg",
                "motor_minus_out_deg",
                "velocity_rad_s",
                "effort_nm",
                "track_delta_deg",
                "status_delta_deg",
                "pm_delta_deg",
            ]
        )
        for n, s in enumerate(samples):
            if not (
                s["n"] == n
                and s["ms"] == n * 8
                and math.isfinite(s["ref"])
                and type(s["mask"]) is int
                and 0 <= s["mask"] <= 63
                and (
                    s["mask"] == 63
                    or (n == info["cycles"] and info["phase"] == "fault")
                )
                and all(len(s[k]) == 6 for k in ("motor", "out", "v", "effort"))
            ):
                raise ValueError("invalid trace tick")
            received = drive_replies(info, s)
            for i in range(6):
                valid = bool(s["mask"] & (1 << i))
                values = [None] * 5
                if valid:
                    motor, out, v, effort = (
                        s[k][i] for k in ("motor", "out", "v", "effort")
                    )
                    if not all(map(math.isfinite, (motor, out, v, effort))):
                        raise ValueError("invalid feedback")
                    values = [motor, out, round(motor - out, 5), v, effort]
                w.writerow(
                    [
                        n,
                        s["ms"],
                        i + 1,
                        info["axis"],
                        s["mask"],
                        int(valid),
                        s["ref"] if i + 1 == info["axis"] else None,
                        *values,
                        *(
                            received + [None] * (3 - len(received))
                            if i + 1 == info["axis"]
                            else [None] * 3
                        ),
                    ]
                )


def write_scan_csv(path, rows):
    """Absolute readings. Preserve PM and MIT radians before applying the mounting sign."""
    with path.open("x", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "scan",
                "elapsed_s",
                "axis",
                "drive_state",
                "q_deg",
                "pm_rad",
                "mit_rad",
                "signed_pm_deg",
                "out_minus_signed_pm_deg",
                "speed_rad_s",
                "effort_nm",
                "motor_c",
                "mos_c",
                "mapping_ok",
                "timeout_ticks",
            ]
        )
        for n, row in enumerate(rows):
            if [a["id"] for a in row["axes"]] != list(range(1, 7)):
                raise ValueError("invalid axis order")
            for a in row["axes"]:
                pm = math.degrees(a["pm_rad"]) * (-1 if a["id"] == 5 else 1)
                w.writerow(
                    [
                        n,
                        row["t"],
                        a["id"],
                        a["drive_state"],
                        a["q_deg"],
                        a["pm_rad"],
                        a["mit_rad"],
                        round(pm, 8),
                        round(a["q_deg"] - pm, 8),
                        a["speed_rad_s"],
                        a["effort_nm"],
                        a["motor_c"],
                        a["mos_c"],
                        a["mapping_ok"],
                        a["timeout_ticks"],
                    ]
                )


def window_summary(rows):
    """Describe just this recording, never pass baselines into a motion plan."""
    if not rows or not all(
        row["info"] == rows[0]["info"]
        and [a["id"] for a in row["axes"]] == list(range(1, 7))
        and all(a["drive_state"] == 0 for a in row["axes"])
        and math.isfinite(row["t"])
        and (i == 0 or row["t"] > rows[i - 1]["t"])
        for i, row in enumerate(rows)
    ):
        raise ValueError("inconsistent disabled scans")
    n = max(1, min(len(rows) // 2, 8))
    axes = []
    for i in range(6):
        q = [row["axes"][i]["q_deg"] for row in rows]
        pm = [
            math.degrees(row["axes"][i]["pm_rad"]) * (-1 if i == 4 else 1)
            for row in rows
        ]
        if not all(map(math.isfinite, q + pm)):
            raise ValueError("non-finite angle")
        # Use paired offsets so the two medians cannot mix time windows.
        offsets = [a - b for a, b in zip(q, pm, strict=True)]
        origin = median(offsets[:n])
        axes.append(
            dict(
                axis=i + 1,
                out_median_deg=median(q),
                out_change_deg=median(q[-n:]) - median(q[:n]),
                motor_change_deg=median(pm[-n:]) - median(pm[:n]),
                max_offset_change_deg=max(abs(v - origin) for v in offsets),
                offset_span_deg=max(offsets) - min(offsets),
            )
        )
    return dict(
        source="recording_only",
        actuation=False,
        motion_permitted=False,
        controller_phase=rows[0]["info"]["phase"],
        samples=len(rows),
        baseline_samples=n,
        axes=axes,
    )


def archive_trace(trace, *, serial, report):
    if trace["info"] != report["result"]:
        raise ValueError("trace does not match trial")
    directory = new_capture()
    write_json(directory / "trace.json", trace)
    write_json(directory / "trial.json", report)
    write_json(
        directory / "context.json",
        dict(
            schema=1,
            archived_at=datetime.now().astimezone().isoformat(),
            serial=serial,
            target_deg=report["target_deg"],
            revision=trace["info"]["zone_revision"],
            tick_ms=8,
        ),
    )
    write_trace_csv(directory / "trace.csv", trace)
    return directory
