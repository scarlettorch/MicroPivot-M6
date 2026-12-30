"""Offline CAD, tool and interval checks against base-frame workcell boxes."""

import json
import math
import unittest

import mujoco as mj
import numpy as np

from m6 import ROOT, set_tool
from zones import ZoneChecker, validate_zones


ZERO = [0] * 6
BARE = {"id": 0, "tcp": ZERO, "mass_g": None}
BOUNDS = {"min": [-700] * 3, "max": [700] * 3}


def spec(*keepouts, radius=0, margin=0, bounds=BOUNDS):
    return dict(
        bounds=bounds, keepouts=list(keepouts), tool_radius_mm=radius, margin_mm=margin
    )


def fixture(center, name="fixture"):
    xyz = np.array(center)
    return dict(name=name, min=(xyz - 0.05).tolist(), max=(xyz + 0.05).tolist())


class ValidationTests(unittest.TestCase):
    def test_normalized_copy(self):
        box = fixture([1, 2, 3], " 工装 1 ")
        clean = validate_zones(spec(box))
        box["min"][0] = 0
        self.assertEqual(clean["keepouts"], [fixture([1, 2, 3], "工装 1")])
        self.assertEqual(validate_zones(clean), clean)

    def test_malformed_input(self):
        box = fixture([1, 2, 3])
        bad = [
            None,
            {},
            dict(spec(), extra=1),
            dict(spec(), keepouts={}),
            spec(bounds=box),
            spec(bounds=dict(BOUNDS, min=[0] * 2)),
            spec(bounds=dict(BOUNDS, min=[0, 700, 0])),
            spec(bounds=dict(BOUNDS, max=[0, -701, 0])),
            spec(BOUNDS),
            spec(dict(box, extra=[])),
            spec(box, box),
            spec(radius=-0.1),
            spec(margin=-1),
        ]
        for name in (None, 1, False, " ", "bounds", "a\nb"):
            bad.append(spec(dict(box, name=name)))
        for value in (math.nan, math.inf, -math.inf, 2001, False, "1", None):
            bad.append(spec(radius=value))
            bad.append(spec(margin=value))
            bad.append(spec(dict(box, min=[value, 0, 0])))
            bad.append(spec(bounds=dict(BOUNDS, max=[value, 1, 2])))
        for value in bad:
            with self.subTest(spec=value), self.assertRaises(ValueError):
                validate_zones(value)


class GeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        cls.checker = ZoneChecker(cls.model)

    def test_home_recovery_keeps_actual_geometry_and_cannot_go_farther_out(self):
        def pose(elbow):
            return [0, 0, elbow, 0, 0, 0]

        path = [pose(121.15), pose(120.2), pose(120), pose(119)]
        opts = dict(measured_start=path[0], recovery_home=path[-1])
        angles = self.checker._angles(path, **opts)
        self.assertAlmostEqual(np.rad2deg(angles[0, 2]), 121.15)
        with self.assertRaisesRegex(ValueError, "joint_limit"):
            self.checker._angles(path, measured_start=path[0])
        for bad in ([path[0], pose(121.5), path[-1]],
                    [path[0], pose(119), pose(120.2), path[-1]],
                    [path[0], pose(-121), path[-1]],
                    [path[0], pose(118)]):
            with self.assertRaises(ValueError):
                self.checker._angles(bad, **opts)

    def test_first_joint_orbit_contains_the_same_vertex_at_every_angle(self):
        m = self.model
        d = mj.MjData(m)
        box = self.checker.first_joint_orbit()
        self.assertLess(max(box["max"][:2]), 9)
        self.assertGreater(box["min"][2], 0)
        self.assertLess(box["max"][2], 500)
        inside = None
        for angle in np.linspace(-math.pi, math.pi, 25):
            d.qpos[:] = [angle, 0.3, -0.7, 0.8, 0.2, -0.4]
            mj.mj_kinematics(m, d)
            points = []
            for i in self.checker.mesh:
                if m.geom_bodyid[i] != m.jnt_bodyid[0]:
                    continue
                mid = m.geom_dataid[i]
                start = m.mesh_vertadr[mid]
                v = m.mesh_vert[start : start + m.mesh_vertnum[mid]]
                points.append(1000 * (v @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]))
            pos = np.vstack(points)
            covered = np.all((pos >= box["min"]) & (pos <= box["max"]), axis=1)
            inside = covered if inside is None else (inside & covered)
        self.assertTrue(inside.any())

    def test_positions_independent_of_display_tool(self):
        q = [30, -20, 10, 40, -15, 50]
        tool = {"id": 3, "tcp": [8, -9, 25, 10, -20, 30], "mass_g": 20}
        m = self.model
        self.assertFalse(np.shares_memory(m.site_pos, self.checker.model.site_pos))
        set_tool(m, 0, tool)
        d = mj.MjData(m)
        d.qpos[:] = np.deg2rad(q)
        mj.mj_forward(m, d)
        expected = np.vstack((d.xanchor, d.site("flange").xpos, d.site("tcp").xpos))
        set_tool(m, 70)
        sites = (m.site_pos, m.site_quat, m.site_size, m.site_sameframe)
        before = [array.copy() for array in sites]
        actual = self.checker.positions(q, tool)
        np.testing.assert_allclose(actual, expected * 1000, atol=1e-9)
        self.assertTrue(self.checker.check(spec(), [q], tool)["ok"])
        for array, original in zip(sites, before):
            np.testing.assert_array_equal(array, original)

    def test_all_moving_links_and_fixed_base(self):
        check = self.checker.check
        base = fixture([0, 0, 5], "base")
        self.assertTrue(check(spec(base), [ZERO], BARE)["ok"])
        points = [
            [0, 0, 100],
            [0, -31, 150],
            [0, 0, 257],
            [0, 0, 310],
            [0, 0, 390],
            [0, 0, 425],
        ]
        for j, point in enumerate(points, 1):
            with self.subTest(link=j):
                hit = check(spec(base, fixture(point)), [ZERO], BARE)
                self.assertFalse(hit["ok"])
                self.assertEqual(hit["reason"], "keepout")
                self.assertEqual(hit["link"], f"link{j}")
                self.assertEqual(hit["zone"], "fixture")
                self.assertLess(hit["clearance_mm"], 0)

    def test_rotated_cad_covers_mesh_vertices(self):
        m = self.model
        q = [-15, 30, 44, -90, -14, 65]
        d = mj.MjData(m)
        d.qpos[:] = np.deg2rad(q)
        mj.mj_forward(m, d)
        for i in np.flatnonzero(m.geom_type == mj.mjtGeom.mjGEOM_MESH):
            if m.geom_bodyid[i] == m.body("base").id:
                continue
            with self.subTest(geom=i):
                vertex = m.mesh_vert[m.mesh_vertadr[m.geom_dataid[i]]]
                xyz = d.geom_xpos[i] + d.geom_xmat[i].reshape(3, 3) @ vertex
                hit = self.checker.check(spec(fixture(xyz * 1000)), [q], BARE)
                self.assertFalse(hit["ok"])

    def test_oriented_box_refines_world_box(self):
        # This point lies in a corner of link1's world-axis envelope, outside
        # its oriented mesh box. Enabling the margin closes the remaining gap.
        box = fixture([0, 53, 82])
        clear = self.checker.check(spec(box), [ZERO], BARE)
        self.assertTrue(clear["ok"])
        self.assertGreater(clear["clearance_mm"], 4)
        self.assertFalse(self.checker.check(spec(box, margin=5), [ZERO], BARE)["ok"])

    def test_bounds_and_touching(self):
        tool = {"length_mm": 80}
        box = dict(BOUNDS, max=[700, 700, 517.67945])
        for margin in (0, 4, 5, 6):
            result = self.checker.check(
                spec(radius=5, margin=margin, bounds=box), [ZERO], tool
            )
            self.assertEqual(result["ok"], margin < 5)
            self.assertEqual(result["reason"], "clear" if margin < 5 else "bounds")
            self.assertAlmostEqual(result["clearance_mm"], 5 - margin)
        floor = dict(BOUNDS, min=[-700, -700, 60])
        result = self.checker.check(spec(bounds=floor), [ZERO], tool)
        self.assertFalse(result["ok"])
        self.assertEqual(result["link"], "link1")

    def test_oblique_tool_shaft_and_radius(self):
        tool = {"id": 1, "tcp": [48, 0, 64, 0, 0, 0]}
        midpoint = [24, 0, 459.67945]
        for point, blocked in [
            (midpoint, True),
            ([2, 0, 480], False),
            ([24, 2.05, 459.67945], True),
        ]:
            result = self.checker.check(spec(fixture(point), radius=2), [ZERO], tool)
            self.assertEqual(result["ok"], not blocked)
            self.assertEqual(result["link"], "tool")
        # A bare flange with radius still has a non-empty tool envelope.
        hit = self.checker.check(spec(fixture([0, 0, 432]), radius=5), [ZERO], BARE)
        self.assertFalse(hit["ok"])
        self.assertEqual(hit["link"], "tool")

    def test_between_samples(self):
        tool = {"length_mm": 80}
        zones = spec(fixture([0, 0, 507]), radius=0.1)
        qs = np.zeros((2, 6))
        qs[:, 1] = [-0.1, 0.1]
        for q in qs:
            self.assertTrue(self.checker.check(zones, [q], tool)["ok"])
        hit = self.checker.check(zones, qs, tool)
        self.assertFalse(hit["ok"])
        self.assertGreater(hit["sweep_mm"], 0.7)
        self.assertEqual(hit["link"], "tool")
        json.dumps(hit, allow_nan=False)
        path = np.linspace(5 * qs[0], 5 * qs[1], 201)
        self.assertEqual(self.checker.check(zones, path, tool)["index"], 100)

    def test_invalid_samples_fail_closed(self):
        for path in (
            [],
            ZERO,
            [[0] * 5],
            [[math.nan] * 6],
            [[True, *ZERO[1:]]],
            [[91] * 6],
        ):
            with self.subTest(path=path), self.assertRaises(ValueError):
                self.checker.check(spec(), path, BARE)
        result = self.checker.check(spec(), [ZERO, [3, *ZERO[1:]]], BARE)
        self.assertFalse(result["ok"])
        self.assertEqual(result["index"], 1)
        self.assertEqual(result["reason"], "step_too_large")
