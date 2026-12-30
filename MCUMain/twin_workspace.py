"""Local twin editor. This module has no serial port or motor output."""

import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time
from uuid import uuid4

import numpy as np

from m6 import ROOT
from planning import rotation, tool_command, vector
from trace_path import sample_path
from zones import ZoneChecker, validate_zones

FILE = ROOT / "config" / "workcell.json"
BARE = {"id": 0, "tcp": [0] * 6, "mass_g": None}


def strict_loads(text):
    def unique(pairs):
        result = dict(pairs)
        if len(result) != len(pairs):
            raise ValueError("duplicate_field")
        return result

    def bad_number(_):
        raise ValueError("invalid_number")

    return json.loads(text, object_pairs_hook=unique, parse_constant=bad_number)


def load_zones(path=FILE):
    row = strict_loads(Path(path).read_text(encoding="utf-8"))
    if (
        not isinstance(row, dict)
        or set(row) != {"schema", "revision", "spec"}
        or type(row["schema"]) is not int
        or row["schema"] != 1
    ):
        raise ValueError("zone_file_invalid")
    if (
        type(row["revision"]) is not str
        or len(row["revision"]) != 32
        or not all(c in "0123456789abcdef" for c in row["revision"])
    ):
        raise ValueError("zone_revision_invalid")
    return {"revision": row["revision"], "spec": validate_zones(row["spec"])}


def save_zones(path, spec):
    row = dict(revision=uuid4().hex, spec=validate_zones(spec))
    atomic_json(path, dict(schema=1, **row))
    return row


def atomic_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    ) as f:
        try:
            json.dump(data, f, allow_nan=False, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def live_tool(s):
    if (
        s.get("ok") is not True
        or s.get("mode") != "readonly"
        or s.get("source") != "can_readonly"
        or s.get("api") != 9
    ):
        raise ValueError("live_required")
    if (
        s.get("drive_state") != [0] * 6
        or any(type(x) is not int for x in s["drive_state"])
        or max(map(abs, vector(s["velocity_rad_s"], 6, 30))) > 0.05
    ):
        raise ValueError("not_stationary_disabled")
    vector(s["q_deg"], 6, 180)
    tool = s["tool"]
    tool_command(tool)
    if (
        type(s["tool_mm"]) not in (int, float)
        or not abs(math.hypot(*tool["tcp"][:3]) - s["tool_mm"]) <= 0.0002
    ):
        raise ValueError("tool_invalid")
    return tool


def wrist_geometry(checker, q, tcp, spec):
    """CAD only. Shared by the read-only display and independent panel recheck."""
    vector(q, 6, 180)
    vector(tcp, 6, 2000)
    vector(tcp[3:], 3, 180)
    tip = checker.positions(q, BARE)[-1]
    frame = checker.data.xmat[checker.flange].reshape(3, 3)
    if not (math.dist(tip, tcp[:3]) <= 0.01
            and np.allclose(frame, rotation(tcp[3:]), atol=2e-5, rtol=0)):
        raise ValueError("主控位姿与本机裸快换座模型不符")
    # Include the full return even for hold. Cover J1–5 ±0.12°, J6 re-anchor
    # ±0.10°, deviation ±0.30°, and USB rounding. No bounds after a fault.
    peak = q.copy()
    peak[5] += 0.15
    path = [q, peak, q]
    error = np.deg2rad(np.array([0.12] * 5 + [0.10 + 0.30]) + 0.00001)
    low, high = checker.model.jnt_range.T
    angles = np.deg2rad(path)
    if not (np.all(angles - error > low) and np.all(angles + error < high)):
        raise ValueError("考虑偏差后关节过于接近限位")
    result = checker.check(spec, path, BARE)
    pad = float(np.max(checker.reach @ error))
    remaining = result["clearance_mm"] - pad
    return dict(ok=result["ok"] is True and remaining > 0, link=result["link"],
                zone=result["zone"], clearance_mm=remaining, deviation_mm=pad)


def same_input(s, q, tool):
    return (
        live_tool(s) == tool
        and max(abs(a - b) for a, b in zip(vector(s["q_deg"], 6, 180), q)) <= 0.20
    )


class Workspace:
    def __init__(self, model, path=FILE):
        self.file = Path(path)
        self.guard = threading.Lock()
        self.checker = ZoneChecker(model)
        self.positions = ZoneChecker(model)
        self.wrist = ZoneChecker(model)
        self.wrist_lock = threading.Lock()
        self.view = None
        self.generation = 0
        self.view_lock = threading.Lock()

    def config(self):
        try:
            return dict(ok=True, actuation=False, **load_zones(self.file))
        except FileNotFoundError:
            return dict(ok=True, actuation=False, revision=None, spec=None)
        except (
            OSError,
            ValueError,
            TypeError,
            KeyError,
            RecursionError,
            OverflowError,
        ):
            return dict(ok=False, actuation=False, error="zone_file_invalid")

    def wrist_preview(self, state, cfg):
        """No writes or device requests. Never substitutes for the panel check."""
        result = dict(actuation=False, motion_permitted=False, revision=cfg.get("revision"))
        if not cfg.get("ok"):
            return dict(result, status="invalid_workcell")
        if not cfg.get("revision"):
            return dict(result, status="no_workcell")
        try:
            if (state.get("firmware") != "wrist-v13" or state.get("estop") is not True
                    or state.get("wrist_phase") not in ("locked", "held")
                    or live_tool(state) != BARE or state["tool_mm"] != 0
                    or state["tcp"][2] <= 20):
                return dict(result, status="pose_unavailable")
            with self.wrist_lock:
                geometry = wrist_geometry(self.wrist, state["q_deg"], state["tcp"], cfg["spec"])
            if self.config() != cfg:
                return dict(result, status="workcell_changed")
            return dict(result, status="model_clear" if geometry["ok"] else "restricted",
                        geometry=geometry)
        except (ValueError, KeyError, IndexError, TypeError, OverflowError, np.linalg.LinAlgError):
            return dict(result, status="pose_unavailable")

    def save(self, data):
        if not isinstance(data, dict) or set(data) != {"revision", "spec"}:
            raise ValueError("arguments")
        with self.guard:
            old = self.config()
            if not old["ok"] or old["revision"] != data["revision"]:
                raise ValueError("zones_changed")
            row = save_zones(self.file, data["spec"])
            self.clear()
            return dict(ok=True, actuation=False, **row)

    def clear(self):
        with self.view_lock:
            self.view = None
            self.generation += 1
            return self.generation

    def scrub(self, data):
        """Select a display frame. The reviewed endpoint never changes."""
        if (
            not isinstance(data, dict)
            or set(data) != {"view_id", "frame"}
            or type(data["frame"]) is not int
        ):
            raise ValueError("arguments")
        with self.view_lock:
            v = self.view
            if not v or v["view_id"] != data["view_id"]:
                raise ValueError("preview_changed")
            i = data["frame"]
            if not 0 <= i < len(v["frames"]):
                raise ValueError("arguments")
            self.view = dict(v, frame=i)
        return dict(ok=True, actuation=False)

    def verify(self, data, read, plan):
        """Ask the connected read-only board to solve the reviewed pose independently."""
        if not isinstance(data, dict) or set(data) != {"view_id"}:
            raise ValueError("arguments")
        with self.guard:
            with self.view_lock:
                v = self.view
                if not v or v["view_id"] != data["view_id"] or v["mode"] == "fixture":
                    raise ValueError("preview_changed")
            if not same_input(read(), v["start"], v["tool"]):
                raise ValueError("feedback_changed")
            pose = v["pose"]
            result = plan(dict(xyz_mm=pose[:3], rpy_deg=pose[3:]))
            if not isinstance(result, dict) or result.get("ok") is not True:
                raise ValueError("ik_failed")
            if (
                result.get("input") != "can_readonly"
                or result.get("planner") != "can_readonly"
                or result.get("actuation") is not False
                or not same_input(read(), v["start"], v["tool"])
            ):
                raise ValueError("feedback_changed")

            def delta(q):
                return max(abs(a - b) for a, b in zip(vector(q, 6, 180.001), v["end"]))

            solutions = result["solutions_deg"]
            if not isinstance(solutions, list) or not 1 <= len(solutions) <= 8:
                raise ValueError("ik_failed")
            deviations = [delta(q) for q in solutions]
            line = result["line"]
            line_delta = None
            if not isinstance(line, dict):
                raise ValueError("ik_failed")
            if line.get("ok") is True:
                (segment,) = line["segments"]
                if (
                    not isinstance(segment, dict)
                    or segment.get("source") != "can_readonly"
                    or segment.get("actuation") is not False
                ):
                    raise ValueError("feedback_changed")
                line_delta = delta(segment["end_deg"])
            with self.view_lock:
                if not self.view or self.view["view_id"] != v["view_id"]:
                    raise ValueError("preview_changed")
            return dict(
                ok=True,
                actuation=False,
                source="can_readonly",
                solutions=len(solutions),
                closest_deg=min(deviations),
                line_delta_deg=line_delta,
                view_id=v["view_id"],
            )

    def handoff(self, data, read):
        from fixture_twin import close_to, fixture_issues, stage

        if (
            not isinstance(data, dict)
            or set(data) != {"handoff", "confirmed"}
            or data["confirmed"] is not True
            or type(data["handoff"]) is not str
        ):
            raise ValueError("arguments")
        with self.guard:
            fresh = read()
            with self.view_lock:
                v = self.view
                if (
                    not v
                    or not v.get("handoff")
                    or v["handoff"] != data["handoff"]
                    or time.monotonic() - v["created"] > 30
                    or not same_input(fresh, v["start"], v["tool"])
                    or fixture_issues(fresh, self.checker.model)
                    or not close_to(fresh["q_deg"], v["start"])
                    or load_zones(self.file) != v["config"]
                ):
                    raise ValueError("fixture_changed")
                v["handoff"] = None
                stage(self.file, v["config"], v["start"])
                return dict(ok=True, actuation=False)

    def observe(self, s):
        # Called under the controller lock on fresh telemetry only.
        try:
            tool = live_tool(s)
            s["points_mm"] = self.positions.positions(s["q_deg"], tool)
            with self.view_lock:
                if self.view and not same_input(
                    s, self.view["start"], self.view["tool"]
                ):
                    self.view = None
                s["view_id"] = self.view["view_id"] if self.view else None
        except (KeyError, TypeError, ValueError):
            self.clear()

    def preview(self, data, read):
        if not isinstance(data, dict) or set(data) != {
            "spec",
            "revision",
            "target",
            "mode",
            "request_id",
        }:
            raise ValueError("arguments")
        rid = data["request_id"]
        if type(rid) is not int or not 0 <= rid < 2**53:
            raise ValueError("request_id")
        # Limit the number of concurrent long geometry computations, while
        # leaving the USB lock available for independent telemetry and stop.
        if not self.guard.acquire(blocking=False):
            raise ValueError("busy")
        try:
            generation = self.clear()
            spec = validate_zones(data["spec"])
            config = self.config()
            saved = (
                config["ok"]
                and config["spec"] == spec
                and config["revision"] == data["revision"]
                and config["revision"] is not None
            )
            state = read()
            tool = live_tool(state)
            q0 = state["q_deg"]
            fixture = data["mode"] == "fixture"
            if fixture:
                from fixture_twin import (
                    excursion,
                    check_excursion,
                    fixture_issues,
                    close_to,
                )

                if data["target"] != []:
                    raise ValueError("arguments")
                trace = excursion(q0, tool)
                result = check_excursion(self.checker, spec, trace)
            else:
                trace = sample_path(q0, tool, data["mode"], data["target"])
                result = self.checker.check(spec, trace["q_deg"], tool)
            qs = trace["q_deg"]
            fresh = read()
            if not same_input(fresh, q0, tool):
                raise ValueError("feedback_changed")
            handoff = None
            if fixture:
                issues = fixture_issues(state, self.checker.model)
                issues.extend(fixture_issues(fresh, self.checker.model))
                if not saved:
                    issues.append("现场区域尚未保存或与预演不符")
                if not result["ok"]:
                    issues.append("模型路径受限")
                if not close_to(fresh["q_deg"], q0):
                    issues.append("关节起点变化过大")
                if not issues:
                    handoff = uuid4().hex
            end = qs[trace.get("peak_index", -1)]
            if self.config() != config:
                raise ValueError("zones_changed")
            # Decimation here is for drawing only. Test every interval above.
            indices = np.unique(
                np.linspace(0, len(qs) - 1, min(121, len(qs)), dtype=int)
            )
            peak_index = trace.get("peak_index", len(qs) - 1)
            indices = np.unique(
                np.append(indices, [peak_index, result["index"]])
            ).tolist()
            frames = [qs[i] for i in indices]
            frame = indices.index(peak_index)
            draw = [self.checker.positions(q, tool) for q in frames]
            blocked = (
                None
                if result["ok"]
                else self.checker.positions(qs[result["index"]], tool)
            )
            reply = dict(
                ok=True,
                actuation=False,
                request_id=rid,
                view_id=uuid4().hex,
                saved=saved,
                source="can_readonly",
                start_deg=q0,
                tool=tool,
                actual=draw[0],
                end_deg=end,
                target=self.checker.positions(end, tool),
                handoff=handoff,
                end_tcp=trace["end_tcp"],
                duration_s=trace["duration_s"],
                samples=len(qs),
                path=[p[-1] for p in draw],
                frames=draw,
                frame=frame,
                critical=indices.index(result["index"]),
                check=result,
                collision=blocked,
            )
            if fixture:
                reply["fixture_issues"] = list(dict.fromkeys(issues))
            json.dumps(reply, allow_nan=False)
            with self.view_lock:
                if self.generation != generation:
                    raise ValueError("feedback_changed")
                self.view = dict(
                    spec=spec,
                    start=q0,
                    tool=tool,
                    end=end,
                    pose=trace["end_tcp"],
                    view_id=reply["view_id"],
                    mode=data["mode"],
                    path=reply["path"],
                    frames=frames,
                    frame=frame,
                    created=time.monotonic(),
                    handoff=handoff,
                    config=dict(spec=spec, revision=data["revision"]),
                    blocked=not result["ok"],
                )
            return reply
        finally:
            self.guard.release()


class Overlay:
    """Display a target as a translucent copy of the measured CAD assembly."""

    def __init__(self, model):
        import mujoco as mj

        self.mj = mj
        self.model = model
        self.ghost = mj.MjData(model)
        self.scene = mj.MjvScene(model, maxgeom=256)
        self.option = mj.MjvOption()
        self.perturb = mj.MjvPerturb()
        self.stamp = None
        self.g = mj.mjtGeom

    def draw(self, scene, workspace):
        with workspace.view_lock:
            view = workspace.view
        if not view:
            self.stamp = None
            return
        mj = self.mj
        if view is not self.stamp:
            self.ghost.qpos[:] = np.radians(view["frames"][view["frame"]])
            mj.mj_forward(self.model, self.ghost)
            self.scene.ngeom = 0
            mj.mjv_addGeoms(
                self.model,
                self.ghost,
                self.option,
                self.perturb,
                mj.mjtCatBit.mjCAT_DYNAMIC,
                self.scene,
            )
            self.stamp = view
        color = [0.95, 0.24, 0.23, 0.40] if view["blocked"] else [0.13, 0.47, 1.0, 0.44]
        for i in range(self.scene.ngeom):
            src = self.scene.geoms[i]
            if scene.ngeom >= scene.maxgeom or src.rgba[3] < 0.05:
                continue
            if src.type != self.g.mjGEOM_MESH and src.objtype != mj.mjtObj.mjOBJ_SITE:
                continue
            g = scene.geoms[scene.ngeom]
            mj.mjv_initGeom(
                g,
                src.type,
                src.size.astype(float),
                src.pos.astype(float),
                src.mat.astype(float).ravel(),
                np.array(color, np.float32),
            )
            g.dataid = src.dataid
            g.category = mj.mjtCatBit.mjCAT_DECOR
            scene.ngeom += 1

        def line(a, b, color, width=1.5):
            if scene.ngeom >= scene.maxgeom or np.array_equal(a, b):
                return
            g = scene.geoms[scene.ngeom]
            mj.mjv_initGeom(
                g,
                self.g.mjGEOM_LINE,
                np.ones(3),
                np.zeros(3),
                np.eye(3).ravel(),
                np.array(color, np.float32),
            )
            mj.mjv_connector(g, self.g.mjGEOM_LINE, width, a, b)
            scene.ngeom += 1

        spec = view["spec"]
        for i, box in enumerate([spec["bounds"], *spec["keepouts"]]):
            low, high = np.array(box["min"]) / 1000, np.array(box["max"]) / 1000
            corners = [
                np.where([(k >> j) & 1 for j in range(3)], high, low) for k in range(8)
            ]
            for k in range(8):
                for edge in [1, 2, 4]:
                    if not (k & edge):
                        line(
                            corners[k],
                            corners[k | edge],
                            [1, 0.58, 0.09, 0.9] if i else [0.13, 0.69, 0.63, 0.38],
                        )
        path = np.array(view["path"]) / 1000
        for a, b in zip(path, path[1:]):
            line(a, b, color[:3] + [1], 3)
