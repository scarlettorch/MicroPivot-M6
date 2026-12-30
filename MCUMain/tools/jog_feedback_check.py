"""Offline comparison of disabled feedback with velocity trips and virtual hold entry."""

import argparse
import ctypes as ct
import json
from pathlib import Path

import numpy as np

from approach import STATION
from jog import SERIAL, require
from jog_plot import velocity_plot
from m6 import F6
from tools.six_loop import library, workcell
from twin_workspace import load_zones, strict_loads


def compare_feedback(record, trips):
    """Replay individual velocity codes at the same starting pose.

    The only varying input to the plant's hold preflight is measured velocity.
    Host scans are asynchronous and do not reproduce a board control period.
    """
    start, end, scans = record["start"], record["end"], record["axes"]
    zones = load_zones()
    for s in (start, end):
        require(
            s["actuation"] is False
            and s["drive_state"] == [0] * 6
            and s["serial"] == SERIAL
            and s["source"] == "signed_xout"
            and s["revision"] == STATION == zones["revision"],
            "snapshot mismatch",
        )
    q = np.ascontiguousarray(np.radians(start["q_deg"]), dtype=np.float64)
    require(q.shape == (6,) and np.isfinite(q).all(), "invalid pose")
    seconds = record["seconds"]
    require(
        len(scans) == len(seconds)
        and 1 < len(scans) <= 10000
        and np.isfinite(seconds).all()
        and min(np.diff(seconds)) > 0,
        "invalid time series",
    )
    for row in scans:
        require(
            len(row) == 6
            and all(
                a["id"] == i + 1
                and a["drive_state"] == 0
                and a["mapping_ok"] is True
                and a["mode_id"] == 1
                and a["timeout_ticks"] == 2000
                for i, a in enumerate(row)
            ),
            "incomplete scan",
        )
    positions = np.array([[a["q_deg"] for a in row] for row in scans])
    speed = np.array(
        [[a["speed_rad_s"] for a in row] for row in scans], dtype=np.float64
    )
    require(
        np.isfinite(speed).all()
        and np.max(np.abs(positions - start["q_deg"])) < 0.1
        and np.max(np.abs(positions - end["q_deg"])) < 0.1,
        "changed or invalid baseline",
    )
    velocity_range = np.array([10.0, 10.0, 10.0, 30.0, 30.0, 30.0])
    codes = np.rint((speed / velocity_range + 1) * 2047.5)
    require(
        np.all((codes >= 0) & (codes <= 4095))
        and np.max(np.abs((codes / 2047.5 - 1) * velocity_range - speed)) < 0.00001,
        "not a DM velocity code",
    )
    cell = workcell(zones["spec"])
    lib = library()
    zero = np.zeros(6)

    def hold(v, *, preview=False):
        handle = lib.test_plant_new()
        require(handle, "virtual plant")
        try:
            if preview:
                require(lib.test_plant_preview(handle), "virtual preview")
            return lib.test_plant_begin_move(
                handle, ct.byref(cell), q, v, zero, None, 0, 0, 0, None, 800, F6()
            )
        finally:
            lib.test_plant_free(handle)

    require(hold(zero), "baseline rejected by virtual hold preflight")
    # axis.speed_rad_s is raw drive velocity without the mount sign. The
    # host plant expects the model coordinates and encodes the motor sign.
    signed = speed * np.array([1, 1, 1, 1, -1, 1])
    accepted = np.array([hold(v) for v in signed], dtype=bool)
    preview = np.array([hold(v, preview=True) for v in signed], dtype=bool)
    summary = dict(
        source="offline_velocity_replay",
        actuation=False,
        note="仅将失能状态下的速度读数逐组代入虚拟保持准入检查。每组均从同一静止角度独立开始。主机扫描不同步，不代表实机 5 ms 控制周期。",
        hold_zero=True,
        scans=len(scans),
        accepted=int(accepted.sum()),
        rejected=int((~accepted).sum()),
        preview_accepted=int(preview.sum()),
        preview_rejected=int((~preview).sum()),
        elapsed_s=seconds[-1],
        output_span_deg=np.ptp(positions, axis=0).tolist(),
        max_abs_speed_rad_s=np.max(np.abs(speed), axis=0).tolist(),
        count_over_0_01=np.sum(abs(speed) > 0.01, axis=0).tolist(),
        count_over_0_05=np.sum(abs(speed) > 0.05, axis=0).tolist(),
        faults=[],
    )
    for trip in trips:
        velocity_plot(trip)
        info = trip["info"]
        require(
            info["zone_revision"] == STATION
            and info["axis"] == 3
            and info["failed_axis"] == 5,
            "wrong fault or station",
        )
        rows = trip["samples"]
        last, prior = rows[-1], rows[-2]
        code = round((1 - last["v"][4] / 30) * 2047.5)
        require(
            0 <= code <= 4095
            and abs(last["v"][4] + (code / 2047.5 - 1) * 30) < 0.00001,
            "invalid velocity code",
        )
        summary["faults"].append(
            dict(
                firmware=info["firmware"],
                ms=last["ms"],
                j3_previous_rad_s=prior["v"][2],
                j5_speed_rad_s=last["v"][4],
                j5_reconstructed_code=code,
                j5_delta_deg=last["out"][4] - prior["out"][4],
                j5_relative_deg=last["out"][4],
                j5_velocity_step_rad_s=60 / 4095,
                disabled=info["disabled"],
            )
        )
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("scans", type=Path)
    p.add_argument("faults", type=Path, nargs="*")
    args = p.parse_args()
    report = compare_feedback(
        strict_loads(args.scans.read_text()),
        [strict_loads(f.read_text()) for f in args.faults],
    )
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
