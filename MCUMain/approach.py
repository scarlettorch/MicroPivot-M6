"""Move toward the approved staging pose in short, verified single-joint steps."""

import argparse
import json
import math
import sys
import time

import mujoco as mj
import numpy as np
import j6_cable

from jog import (
    DEGREES,
    DEVICE,
    HOME,
    ROOT,
    SERIAL,
    USB,
    home_status,
    inspect,
    require,
    state,
    trial,
)
from twin_workspace import BARE, load_zones
from zones import ZoneChecker

ORIGIN = np.array([-92.7, 1.59, 1.05, -2.13, 4.89, -92.39])
MANUAL_ORIGIN = np.array([-92.58461, 40.66199, 48.16803, -2.38903, 6.84694, -92.39612])
REFERENCE = np.array([-92.67337, 56.43652, 120.0, 5.32833, 65.51208, -92.44454])
STAGE = REFERENCE.copy()
STAGE[2] = 117.0
SYNC_STAGE = STAGE.copy()
SYNC_STAGE[5] = j6_cable.STAGE_DEG
STATION = "3eca5275db8349f69c56a0863d9ad514"


def on_path(q, origin=ORIGIN):
    f = (q[2] - origin[2]) / (STAGE[2] - origin[2])
    error = q - origin - f * (STAGE - origin)
    return abs(error[1]) < 4 and abs(error[4]) < 4 and abs(error[3]) < 2


def choose(q, max_level, wrist_level=1, *, origin=ORIGIN):
    """Select the most lagging joint and keep the full segment near the path."""
    require(max_level in range(1, 6) and wrist_level in (1, 2, 3), "unknown step size")
    q = np.asarray(q, dtype=float)
    require(q.shape == (6,) and np.isfinite(q).all(), "invalid joint angles")
    remain = STAGE - q
    require(
        any(np.array_equal(origin, v) for v in (ORIGIN, MANUAL_ORIGIN)), "unknown start"
    )
    frac = (q - origin) / (STAGE - origin)
    require(abs(remain[0]) < 0.65 and abs(remain[5]) < 0.65, "base or tool rolled")
    require(
        np.all(remain[1:5] > -0.65) and np.all(q[1:5] >= origin[1:5] - 0.7),
        "outside approach",
    )
    require(on_path(q, origin), "off path")
    # Wrist motors can move through significant play before the output follows.
    candidates = []
    for j in (2, 1, 4, 3):
        limit = min(max_level, (0, 3, 5, 1, wrist_level, 0)[j])
        for level in range(limit, 0, -1):
            end = q.copy()
            end[j] += DEGREES[level]
            if remain[j] >= DEGREES[level] + 0.06 and on_path(end, origin):
                candidates.append((frac[j], j + 1, level))
                break
    if not candidates:
        require(np.max(np.abs(remain)) <= 0.65, "out of tolerance")
        return None
    _, axis, level = min(candidates)
    return axis, level


class Check:
    def __init__(self):
        self.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        self.data = mj.MjData(self.model)
        self.zones = ZoneChecker(self.model)
        self.cfg = load_zones()
        require(self.cfg["revision"] == STATION, "unexpected station")
        self.home = HOME.read_bytes()
        try:
            saved = json.loads(self.home)
            q = (
                np.asarray(saved["q_deg"], dtype=float)
                if isinstance(saved, dict)
                else np.array([])
            )
            limits = np.degrees(self.model.jnt_range[:, 1])
            valid_home = (
                isinstance(saved, dict)
                and
                saved.get("schema") == 1
                and saved.get("serial") == SERIAL
                and saved.get("zone_revision") == STATION
                and q.shape == (6,)
                and np.isfinite(q).all()
                and np.all(np.abs(q) < limits)
                and j6_cable.allowed(float(q[5]), 0)
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            valid_home = False
        require(valid_home, "home changed")

    def path(self, q, target, tool=BARE):
        require(
            self.cfg == load_zones() and self.home == HOME.read_bytes(),
            "config changed",
        )
        steps = math.ceil(np.max(np.abs(target - q)) / 0.15)
        poses = np.linspace(q, target, max(2, steps + 1))
        check = self.zones.check(self.cfg["spec"], poses.tolist(), tool)
        require(check["ok"], check)
        require(
            (np.degrees(self.model.jnt_range[:, 1]) - np.abs(poses)).min() > 2.65,
            "limit",
        )
        for point in np.radians(poses):
            self.data.qpos[:] = point
            mj.mj_forward(self.model, self.data)
            require(self.data.ncon == 0, "model contact")
        return check["clearance_mm"]


def read_pair(usb):
    axes = inspect(usb)["axes"]
    require(
        all(
            a["mapping_ok"]
            and a["timeout_ticks"] == 2000
            and abs(a["speed_rad_s"]) <= 0.05
            for a in axes
        ),
        "mapping, watchdog or speed",
    )
    q = np.array([a["q_deg"] for a in axes])
    pm = np.degrees([a["pm_rad"] for a in axes]) * [1, 1, 1, 1, -1, 1]
    require(np.isfinite(pm).all(), "invalid motor angles")
    return q, pm


def run(usb, log, steps, level, wrist_level=1, glide=True, *, origin=ORIGIN):
    require(1 <= steps <= 20, "invalid batch length")
    require(glide or (level <= 2 and wrist_level == 1), "invalid step mode")
    geometry = Check()
    current = inspect(usb)
    h = home_status(current)
    require(
        current["info"]["phase"] in ("idle", "done")
        and h["board_matches_local"]
        and h["home_deg"] == REFERENCE.tolist(),
        "not ready",
    )
    q = np.array(state(usb)["q_deg"])
    time.sleep(0.25)
    fresh = np.array(state(usb)["q_deg"])
    require(max(abs(fresh - q)) < 0.09, "not stationary at start")
    q = fresh
    print("start", q, "clearance", geometry.path(q, STAGE), flush=True)
    baseline = None
    for i in range(steps):
        selection = choose(q, level, wrist_level, origin=origin)
        if not selection:
            print("staging pose within tolerance", q, flush=True)
            return
        axis, k = selection
        end = q.copy()
        end[axis - 1] += DEGREES[k]
        geometry.path(q, end)
        out0, pm0 = read_pair(usb)
        require(max(abs(q - out0)) < 0.09, "changed before start")
        if baseline is None:
            baseline = out0 - pm0
        require(
            max(abs(out0 - pm0 - baseline)) <= 0.45, "accumulated encoder disagreement"
        )
        row = trial(usb, axis, 1, k, previous=q, advance=True, glide=glide)
        r = row["result"]
        time.sleep(0.4)
        a = np.array(state(usb)["q_deg"])
        time.sleep(0.12)
        b = np.array(state(usb)["q_deg"])
        out1, pm1 = read_pair(usb)
        gap = out1 - pm1 - (out0 - pm0)
        cumulative = out1 - pm1 - baseline
        row.update(
            out0=out0.tolist(),
            pm0=pm0.tolist(),
            out1=out1.tolist(),
            pm1=pm1.tolist(),
            gap_signed_deg=gap.tolist(),
            cumulative_gap_deg=cumulative.tolist(),
        )
        row["settled"] = b.tolist()
        print(json.dumps(row, allow_nan=False), file=log, flush=True)
        print(
            f"{i + 1} J{axis} +{DEGREES[k]} -> {b[1:5].round(2)} {r['reason']} v={r['speed_rad_s']:.3f} gap={r['gap_deg']:.3f} other={r['other_deg']:.3f} cruise={r['active_ticks']}/{r['cruise_ticks']}",
            flush=True,
        )
        require(row["complete"] and row["moved"], r)
        require(
            max(abs(b - out1)) < 0.09
            and max(abs(gap)) <= 0.45
            and max(abs(cumulative)) <= 0.45,
            f"settled encoder disagreement {gap.round(3)} total {cumulative.round(3)}",
        )
        require(
            max(abs(b - a)) < 0.09 and max(abs(b - row["after"]["q_deg"])) < 0.12,
            "not settled",
        )
        delta = b - row["before"]["q_deg"]
        require(
            delta[axis - 1] > 0.06
            and abs(delta[axis - 1] - DEGREES[k]) <= 0.65
            and max(abs(np.delete(delta, axis - 1))) < 0.18,
            "unexpected response",
        )
        require(on_path(b, origin), "off path after motion")
        geometry.path(b, b)
        q = b
    print("batch stopped", q, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--steps", type=int, default=1, choices=range(1, 21))
    p.add_argument("--level", type=int, default=1, choices=range(1, 6))
    p.add_argument("--wrist-level", type=int, default=1, choices=range(1, 4))
    p.add_argument(
        "--from-manual",
        action="store_true",
        help="Follow the path from the second measured pose",
    )
    p.add_argument(
        "--small-steps", action="store_true", help="Use the short diagnostic steps"
    )
    args = p.parse_args()
    path = ROOT / "build/home-run" / f"batch-{time.time_ns()}.jsonl"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as log:
        print(path, flush=True)
        usb = USB(DEVICE)
        try:
            run(
                usb,
                log,
                args.steps,
                args.level,
                args.wrist_level,
                not args.small_steps,
                origin=MANUAL_ORIGIN if args.from_manual else ORIGIN,
            )
        finally:
            usb.port.close()


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, OSError) as exc:
        print("Approach stopped:", exc, file=sys.stderr)
        sys.exit(1)
