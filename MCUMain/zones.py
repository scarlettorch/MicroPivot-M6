"""Offline M6 workcell checks in the model's base frame, in millimetres.

The moving CAD envelopes and a straight, round tool can overestimate occupied
space. The check excludes the fixed base, self-contact, cables, tracking error
and any tool geometry outside the specified radius. It cannot establish safety.
"""

from copy import copy

import mujoco as mj
import numpy as np

from model.generate_envelopes import mount_boxes
from planning import tool_command, vector
from tool_profiles import effective_radius


def validate_zones(spec):
    """Return a detached JSON value. Every keepout has an unambiguous name."""
    keys = {"bounds", "keepouts", "margin_mm", "tool_radius_mm"}
    if not isinstance(spec, dict) or set(spec) != keys:
        raise ValueError("zone_fields")
    if not isinstance(spec["keepouts"], list):
        raise ValueError("keepouts")
    result = {"keepouts": []}
    for key in ("margin_mm", "tool_radius_mm"):
        value = spec[key]
        if type(value) not in (int, float) or not 0 <= value <= 2000:
            raise ValueError(key)
        result[key] = float(value)

    names = {"bounds"}
    for i, box in enumerate([spec["bounds"], *spec["keepouts"]]):
        keys = {"min", "max", "name"} if i else {"min", "max"}
        if not isinstance(box, dict) or set(box) != keys:
            raise ValueError("zone_box")
        low = vector(box["min"], 3, 2000)
        high = vector(box["max"], 3, 2000)
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError("zone_extent")
        clean = {"min": low.copy(), "max": high.copy()}
        if i == 0:
            result["bounds"] = clean
            continue
        name = box["name"]
        if not isinstance(name, str) or not name.isprintable() or not name.strip():
            raise ValueError("zone_name")
        name = name.strip()
        if name in names:
            raise ValueError("zone_name")
        names.add(name)
        result["keepouts"].append(dict(clean, name=name))
    return result


def _tool_offset(tool):
    tool_command(tool)
    return np.array(tool["tcp"][:3] if "tcp" in tool else [0, 0, tool["length_mm"]])


def _keepout_gap(delta, edges, half, world_gap):
    """Signed separating-axis gaps for an oriented box against a fixed box.

    Each row of edges is a half-edge vector. Two rows are zero for a tool
    segment. The world axes are already tested. Also test the moving axes and
    all edge cross products. A projected gap is a lower bound on separation,
    including when a rounded tool passes close to a corner.
    """
    cross = np.cross(edges[:, :, None, :], np.eye(3))
    axes = np.concatenate((edges, cross.reshape(-1, 9, 3)), axis=1)
    length = np.linalg.norm(axes, axis=2)
    distance = np.abs(np.einsum("bij,bj->bi", axes, delta))
    fixed = np.abs(axes) @ half
    moving = np.abs(axes @ edges.swapaxes(1, 2)).sum(axis=2)
    gap = distance - fixed - moving
    valid = length > 1e-12
    gap[~valid] = -np.inf
    np.divide(gap, length, out=gap, where=valid)
    return np.maximum(world_gap, gap.max(axis=1))


class ZoneChecker:
    """One private kinematics buffer per caller. The supplied model is read only."""

    def __init__(self, model):
        # The live mirror can rewrite tool sites while a preview runs. MuJoCo
        # reads those sites during kinematics even though we use body poses.
        self.model = model = copy(model)
        self.data = mj.MjData(model)
        self.flange = model.body("flange").id
        links = model.jnt_bodyid
        self.mesh = np.flatnonzero(
            (model.geom_type == mj.mjtGeom.mjGEOM_MESH)
            & np.isin(model.geom_bodyid, links)
        )
        bodies = model.geom_bodyid[self.mesh]
        # The M6 is a serial chain with one hinge at each body origin.
        if (
            model.nq != 6
            or np.any(model.jnt_type != mj.mjtJoint.mjJNT_HINGE)
            or np.any(model.jnt_pos)
            or not np.array_equal(model.body_parentid[links[1:]], links[:-1])
            or model.body_parentid[self.flange] != links[-1]
            or not np.isin(links, bodies).all()
        ):
            raise ValueError("zone_model")
        # Keep the exact CAD checks. Two additional envelopes cover the
        # coupler and tab regardless of their unknown mounting angle.
        extra = list(mount_boxes(model))
        self.wrist_center = np.array([c for _, c, _ in extra], dtype=float)
        self.wrist_half = np.array([h for _, _, h in extra], dtype=float)
        self.wrist_body = links[-1]
        self.wrist_slice = slice(len(self.mesh), len(self.mesh) + len(extra))
        self.names = [model.body(b).name for b in bodies] + ["link6"] * len(extra) + ["tool"]
        local = model.geom_aabb[self.mesh] * 1000
        self.center = local[:, :3]
        # Allow for the compiled mesh vertices' float32 rounding.
        self.half = local[:, 3:] + 1e-5

        # For each mesh, bound the distance of any point to every upstream
        # pivot by adding link lengths along the chain. Downstream pivots
        # affect none of its points. The last row ends at the flange.
        length = np.linalg.norm(model.body_pos[links], axis=1).cumsum() * 1000
        owner = np.r_[model.body_jntadr[bodies], np.full(len(extra) + 1, 5)]
        radial = np.linalg.norm(model.geom_pos[self.mesh], axis=1) * 1000
        radial += np.linalg.norm(np.abs(self.center) + self.half, axis=1)
        wrist_radius = np.linalg.norm(np.abs(self.wrist_center) + self.wrist_half, axis=1)
        radial = np.r_[radial, wrist_radius, np.linalg.norm(model.body_pos[self.flange]) * 1000]
        self.reach = np.where(
            np.arange(6) <= owner[:, None],
            (length[owner] + radial)[:, None] - length,
            0,
        )

    def _angles(self, qs_deg, *, measured_start=None, recovery_home=None):
        # Inspect the original types before NumPy can coerce mixed booleans.
        raw = np.asarray(qs_deg, dtype=object)
        if (
            raw.ndim != 2
            or raw.shape[1] != 6
            or not len(raw)
            or not all(
                isinstance(v, (int, float, np.integer, np.floating))
                and not isinstance(v, bool)
                and -180.001 <= v <= 180.001
                for v in raw.flat
            )
        ):
            raise ValueError("q_deg")
        q = np.deg2rad(raw.astype(float))
        lower, upper = self.model.jnt_range.T
        if recovery_home is not None:
            home = np.radians(recovery_home)
            if (measured_start is None or home.shape != (6,)
                    or not np.allclose(q[-1], home, rtol=0, atol=1e-6)):
                raise ValueError("home_mismatch")
        if measured_start is not None:
            # The measured geometry must not be clipped to the joint limit.
            # An overshoot may only decrease until the joint returns in range.
            start = np.radians(measured_start)
            if (start.shape != (6,) or not np.allclose(q[0], start, rtol=0, atol=1e-6)
                    or np.any(np.abs(start) > np.pi)
                    or (recovery_home is None and np.any(np.abs(start) > upper + np.deg2rad(1.0)))):
                raise ValueError("joint_limit")
            over = np.maximum(q - upper, 0) + np.minimum(q - lower, 0)
            if (np.any(np.diff(np.abs(over), axis=0) > 1e-9)
                    or np.any(over * over[0] < 0)
                    or np.any(np.abs(over[-1]) > 1e-6)):
                raise ValueError("joint_limit")
        elif np.any(np.abs(q) > upper + 1e-6):
            raise ValueError("joint_limit")
        return q

    def _pose(self, q, offset):
        d = self.data
        d.qpos[:] = q
        mj.mj_kinematics(self.model, d)
        flange = d.xpos[self.flange] * 1000
        tcp = flange + d.xmat[self.flange].reshape(3, 3) @ offset
        return flange, tcp

    def positions(self, q_deg, tool):
        """Return J1 through J6, flange and TCP origins in base-frame mm."""
        flange, tcp = self._pose(self._angles([q_deg])[0], _tool_offset(tool))
        return np.vstack((self.data.xanchor * 1000, flange, tcp)).tolist()

    def first_joint_orbit(self):
        """Return one moving mesh vertex's full orbit for the workcell editor.

        The first link only sees J1. If a box contains this entire circle,
        no joint pose avoids it. The converse does not hold.
        """
        m = self.model
        d = mj.MjData(m)
        d.qpos[:] = 0
        mj.mj_kinematics(m, d)
        axis = d.xaxis[0]
        origin = d.xanchor[0] * 1000
        candidates = []
        for i in self.mesh[m.geom_bodyid[self.mesh] == m.jnt_bodyid[0]]:
            mesh = m.geom_dataid[i]
            start = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[start : start + m.mesh_vertnum[mesh]]
            xyz = (vertices @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]) * 1000
            centers = origin + ((xyz - origin) @ axis)[:, None] * axis
            radii = np.linalg.norm(xyz - centers, axis=1)
            j = radii.argmin()
            candidates.append((float(radii[j]), centers[j]))
        if not candidates:
            return None
        radius, center = min(candidates, key=lambda x: x[0])
        extent = radius * np.sqrt(np.maximum(0, 1 - axis**2)) + 1e-5
        return {"min": (center - extent).tolist(), "max": (center + extent).tolist()}

    def _boxes(self, qs, offset):
        centers = np.empty((len(qs), len(self.names), 3))
        edges = np.zeros((*centers.shape, 3))
        regular = slice(0, len(self.mesh))
        for i, q in enumerate(qs):
            flange, tcp = self._pose(q, offset)
            centers[i, -1] = (flange + tcp) / 2
            edges[i, -1, 0] = (tcp - flange) / 2
            centers[i, regular] = self.data.geom_xpos[self.mesh] * 1000
            edges[i, regular] = (
                self.data.geom_xmat[self.mesh].reshape(-1, 3, 3).swapaxes(1, 2)
            )
            # Express these boxes in the link frame, not the mesh principal axes.
            rot = self.data.xmat[self.wrist_body].reshape(3, 3).T
            origin = self.data.xpos[self.wrist_body] * 1000
            centers[i, self.wrist_slice] = origin + self.wrist_center @ rot
            edges[i, self.wrist_slice] = self.wrist_half[:, :, None] * rot
        centers[:, regular] += np.einsum("ngij,gi->ngj", edges[:, regular], self.center)
        edges[:, regular] *= self.half[:, :, None]
        return centers, edges

    def check(self, spec, qs_deg, tool, *, measured_start=None, recovery_home=None):
        """Test a path split at every joint reversal, including all spline knots.

        The index identifies the limiting sample with its adjacent sweep
        allowance. Clearance subtracts that allowance and the specified margin.
        """
        spec = validate_zones(spec)
        offset = _tool_offset(tool)
        qs = self._angles(qs_deg, measured_start=measured_start, recovery_home=recovery_home)
        travel = np.abs(np.diff(qs, axis=0))
        large = np.argwhere(travel > np.deg2rad(2) + 1e-12)
        if len(large):
            i, j = large[0]
            return dict(
                ok=False,
                reason="step_too_large",
                link=f"link{j + 1}",
                zone="",
                index=int(i + 1),
                clearance_mm=0.0,
            )

        # Each moving point's travel is bounded by sum(radius * |dq|) on
        # each monotone interval. It is within half that travel of at least
        # one endpoint. Cover both adjacent intervals at each sample.
        reach = self.reach.copy()
        reach[-1] += np.linalg.norm(offset)
        interval = travel @ reach.T / 2
        sweep = np.zeros((len(qs), len(self.names)))
        sweep[:-1] = interval
        sweep[1:] = np.maximum(sweep[1:], interval)
        pad = sweep + spec["margin_mm"]
        pad[:, -1] += effective_radius(spec, tool)

        centers, edges = self._boxes(qs, offset)
        extent = np.abs(edges).sum(axis=2)
        bounds = spec["bounds"]
        room = np.minimum(centers - bounds["min"], bounds["max"] - centers)
        gaps = (room - extent).min(axis=2) - pad
        sample, part = np.unravel_index(gaps.argmin(), gaps.shape)
        best = gaps[sample, part]
        zone = "bounds"

        for box in spec["keepouts"]:
            low, high = np.asarray(box["min"]), np.asarray(box["max"])
            delta = centers - (low + high) / 2
            half = (high - low) / 2
            world_gap = (np.abs(delta) - half - extent).max(axis=2)
            # Refine only pairs that could lower the current minimum.
            at = np.nonzero(world_gap - pad < best)
            if not len(at[0]):
                continue
            gap = _keepout_gap(delta[at], edges[at], half, world_gap[at]) - pad[at]
            k = gap.argmin()
            if gap[k] < best:
                best, zone = gap[k], box["name"]
                sample, part = at[0][k], at[1][k]

        if not np.isfinite(best):
            raise ValueError("zone_geometry")
        if abs(best) < 1e-9:
            best = 0.0
        return dict(
            ok=bool(best > 0),
            reason="clear" if best > 0 else "bounds" if zone == "bounds" else "keepout",
            link=self.names[part],
            zone=zone,
            index=int(sample),
            clearance_mm=float(best),
            sweep_mm=float(sweep[sample, part]),
        )
