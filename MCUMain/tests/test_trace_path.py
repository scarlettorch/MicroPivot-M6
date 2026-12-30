"""Host path geometry and sampling bounds, independent of controller state."""

import math
import unittest
from copy import deepcopy

import numpy as np

from model.generate import LIMIT_DEG
from planning import local_plan, rotation
from trace_path import MAX_SAMPLES, sample_path


class TestTracePath(unittest.TestCase):
    def setUp(self):
        self.q = [20, -25, 35, 10, -30, 15]
        self.tool = {"id": 5, "tcp": [6, -3, 25, 20, -14, 5], "mass_g": 61.4}

    def pose(self, q):
        return sample_path(q, self.tool, "joint", q)["end_tcp"]

    def check_bounds(self, rows, step):
        self.assertLessEqual(len(rows), MAX_SAMPLES)
        self.assertTrue(np.all(np.abs(rows) <= LIMIT_DEG))
        self.assertTrue(np.all(np.abs(np.diff(rows, axis=0)).sum(axis=1) <= step))

    def test_joint(self):
        args = ([0] * 6, self.tool, "joint", self.q)
        original = deepcopy(args)
        trace = sample_path(*args)
        rows = trace["q_deg"]
        self.check_bounds(rows, 0.3)
        self.assertEqual(rows[0], args[0])
        self.assertEqual(rows[-1], self.q)
        self.assertEqual(trace["segments"], 1)
        self.assertGreater(trace["duration_s"], 0)
        np.testing.assert_allclose(
            np.abs(np.diff(rows, axis=0)).sum(axis=0), np.abs(self.q)
        )
        # Repeated calls with different tools leave the original query intact.
        bare = sample_path(self.q, {"length_mm": 0}, "joint", self.q)
        self.assertEqual(bare["q_deg"], [self.q, self.q])
        self.assertNotEqual(bare["end_tcp"], trace["end_tcp"])
        self.assertEqual(sample_path(*args), trace)
        self.assertEqual(args, original)

    def test_line_knots_and_reversals(self):
        # Rotating J6 alone would make the offset TCP follow a circular arc.
        # Following the chord requires other axes to reverse inside this path.
        goal = self.pose(self.q[:-1] + [145])
        args = (self.q, self.tool, "line", goal)
        trace = sample_path(*args)
        plan = local_plan({"tool": self.tool}, self.q, "plan-line", goal)
        self.assertEqual(trace["segments"], plan["segments"])
        self.assertAlmostEqual(
            math.ceil(1000 * trace["duration_s"]) / 1000, plan["duration_s"]
        )
        np.testing.assert_allclose(trace["end_tcp"], plan["end_tcp"], atol=1e-5)
        rows = trace["q_deg"]
        self.check_bounds(rows, 0.3)
        self.assertEqual(rows[0], self.q)
        np.testing.assert_allclose(rows[-1], plan["end_deg"], atol=1e-5)

        knots = sample_path(*args, max_step_deg=100)["q_deg"]
        self.assertEqual(len(knots), plan["segments"] + 1)
        self.assertGreater(np.ptp(np.array(knots)[:, 0]), 1)
        index = 0
        for start, end in zip(knots, knots[1:]):
            last = rows.index(end, index + 1)
            travel = np.abs(np.diff(rows[index : last + 1], axis=0)).sum(axis=0)
            np.testing.assert_allclose(travel, np.abs(np.subtract(end, start)))
            index = last
        self.assertEqual(index, len(rows) - 1)

    def test_xyz_keeps_orientation(self):
        pose = self.pose(self.q)
        xyz = [pose[0], pose[1], pose[2] - 10]
        trace = sample_path(self.q, self.tool, "line", xyz, max_step_deg=0.1)
        self.check_bounds(trace["q_deg"], 0.1)
        np.testing.assert_allclose(trace["end_tcp"][:3], xyz, atol=0.011)
        np.testing.assert_allclose(
            rotation(trace["end_tcp"][3:]), rotation(pose[3:]), atol=6e-5
        )

    def test_sample_capacity_includes_endpoints(self):
        start = [-100, 0, 0, 0, 0, 0]
        end = [87.3125, 0, 0, 0, 0, 0]
        rows = sample_path(start, self.tool, "joint", end, max_step_deg=0.125)["q_deg"]
        self.assertEqual(len(rows), MAX_SAMPLES)
        self.assertEqual(rows[-1], end)
        self.check_bounds(rows, 0.125)
        with self.assertRaisesRegex(ValueError, "sample_limit"):
            sample_path([0] * 6, self.tool, "joint", LIMIT_DEG)

    def test_rejection(self):
        for args in [
            (self.q[:5], self.tool, "joint", self.q),
            ([True] * 6, self.tool, "joint", self.q),
            ([math.nan] * 6, self.tool, "joint", self.q),
            ([0, 75.0000001, 0, 0, 0, 0], self.tool, "joint", self.q),
            (self.q, self.tool, "joint", [0, 0, 121, 0, 0, 0]),
            (self.q, self.tool, "line", [math.inf] * 3),
            (self.q, self.tool, "line", [0] * 4),
            (self.q, self.tool, "line", [0, 0, 0, 0, 0, 361]),
            (self.q, self.tool, "line", [0, 0, 1000]),
            (self.q, self.tool, "other", self.q),
            (self.q, dict(self.tool, id=True), "joint", self.q),
            (self.q, dict(self.tool, mass_g=-1), "joint", self.q),
            (self.q, dict(self.tool, tcp=[1, 0, 80, 0, 0, 0]), "joint", self.q),
        ]:
            with self.subTest(args=args), self.assertRaises(ValueError):
                sample_path(*args)
        for step in [0, -1, math.inf, math.nan, True, None]:
            with self.subTest(step=step), self.assertRaises(ValueError):
                sample_path(self.q, self.tool, "joint", self.q, max_step_deg=step)
