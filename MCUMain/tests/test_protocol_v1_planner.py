"""Offline v1 preflight against the C trajectory library and CAD workcell."""

import math
import unittest
from copy import deepcopy
from unittest.mock import patch

import mujoco as mj
import numpy as np

from m6 import ROOT
from model.generate import LIMIT_DEG
from planning import rotation
from protocol_v1_planner import PlanError, forward, inverse, plan
from trace_path import DurationError, sample_path, samples_rad
from zones import ZoneChecker


def obstacle(point):
    return {
        "name": "fixture",
        "min": [x - 0.5 for x in point],
        "max": [x + 0.5 for x in point],
    }


class PlannerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        cls.checker = ZoneChecker(model)

    def setUp(self):
        self.q = [20, -25, 35, 10, -30, 15]
        self.tool = {"id": 9, "tcp": [6, -3, 25, 20, -14, 5], "mass_g": 25}
        self.pose = forward(self.q, self.tool)
        self.spec = {
            "bounds": {"min": [-700] * 3, "max": [700] * 3},
            "keepouts": [],
            "tool_radius_mm": 3,
            "margin_mm": 1,
        }

    def make(self, **args):
        return plan(self.q, self.tool, self.spec, args, self.checker)

    def test_movej_full_range_and_independent_inputs(self):
        self.q = [-limit for limit in LIMIT_DEG]
        goal = LIMIT_DEG.copy()
        before = deepcopy((self.q, self.tool, self.spec, goal))
        result = self.make(kind="MOVEJ", q_deg=goal)
        self.assertEqual(before, (self.q, self.tool, self.spec, goal))
        self.assertEqual(result["segments"], 1)
        self.assertEqual(result["end_deg"], goal)
        self.assertEqual(result["end_tcp"], forward(goal, self.tool))
        (leg,) = result["legs"]
        self.assertEqual(leg["mode"], "joint")
        self.assertEqual(leg["ticks"] / 200, result["duration_s"])
        samples_rad(leg, self.tool)
        with self.assertRaisesRegex(ValueError, "duration"):
            samples_rad(dict(leg, ticks=leg["ticks"] - 1), self.tool)
        goal[0] = 0
        self.q[0] = 0
        self.assertEqual(leg["target"], before[-1])
        self.assertEqual(leg["start_deg"], before[0])

    def test_duration_rounding_and_minimum(self):
        args = dict(kind="MOVEJ", q_deg=self.q)
        self.assertEqual(self.make(**args)["duration_s"], 0.1)
        for requested, expected in [(0.1, 20), (0.14, 28), (0.141, 29), (120, 24000)]:
            result = self.make(**args, duration_s=requested)
            (leg,) = result["legs"]
            self.assertEqual(leg["ticks"], expected)
            self.assertEqual(result["duration_s"], expected / 200)
            self.assertEqual(len(samples_rad(leg, self.tool)), expected)
        with self.assertRaises(PlanError) as error:
            self.make(**args, duration_s=0.099)
        self.assertEqual(error.exception.code, "duration")
        self.assertEqual(error.exception.detail, {"min_s": 0.1})
        with patch(
            "protocol_v1_planner.sample_path", side_effect=DurationError(123.451)
        ):
            with self.assertRaises(PlanError) as error:
                self.make(**args)
            self.assertEqual(error.exception.detail, {"min_s": 123.455})

    def test_move_to_pose_nearest_solution(self):
        pose = forward(self.q[:-1] + [32], self.tool)
        solutions = inverse(self.q, self.tool, pose)
        self.assertGreater(len(solutions), 1)
        distances = [math.dist(q, self.q) for q in solutions]
        self.assertEqual(distances, sorted(distances))
        result = self.make(kind="MOVEP", xyz_mm=pose[:3], rpy_deg=pose[3:])
        (leg,) = result["legs"]
        self.assertEqual(leg["mode"], "joint")
        self.assertEqual(leg["target"], solutions[0])
        np.testing.assert_allclose(result["end_tcp"][:3], pose[:3], atol=0.011)
        np.testing.assert_allclose(
            rotation(result["end_tcp"][3:]), rotation(pose[3:]), atol=6e-5
        )
        with self.assertRaisesRegex(PlanError, "ik_failed"):
            self.make(kind="MOVEP", xyz_mm=[900] * 3, rpy_deg=[0] * 3)

    def test_ik_tie_and_boundaries(self):
        pose = forward(LIMIT_DEG, self.tool)
        self.assertEqual(inverse(LIMIT_DEG, self.tool, pose)[0], LIMIT_DEG)
        with self.assertRaisesRegex(PlanError, "joint_limit"):
            self.make(kind="MOVEJ", q_deg=[0, 0, 120.00001, 0, 0, 0])
        with self.assertRaisesRegex(PlanError, "tool_invalid"):
            inverse(self.q, dict(self.tool, tcp=[1, 0, 80, 0, 0, 0]), pose)
        low = [-1, 0, 0, 0, 0, 0]
        high = [0, 0, 0, 0, 0, 1]
        fake = dict(ok=True, solutions_deg=[high, low])
        with patch("protocol_v1_planner.local_plan", return_value=fake):
            self.assertEqual(inverse([0] * 6, self.tool, pose), [low, high])

    def test_approach_and_timing(self):
        angles = self.pose[3:5] + [self.pose[5] + 5]
        args = dict(kind="MOVEL", xyz_mm=self.pose[:3], rpy_deg=angles, approach_mm=10)
        minimum = self.make(**args)
        min_s = minimum["duration_s"]
        with self.assertRaises(PlanError) as error:
            self.make(**args, duration_s=min_s - 0.001)
        self.assertEqual(error.exception.detail, {"min_s": min_s})
        result = self.make(**args, duration_s=8.001)
        a, b = result["legs"]
        self.assertEqual(a["end_deg"], b["start_deg"])
        self.assertEqual(a["ticks"] + b["ticks"], 1601)
        self.assertEqual(result["duration_s"], 8.005)
        self.assertEqual(result["end_deg"], b["end_deg"])
        segments = 0
        for timed, fast in zip(result["legs"], minimum["legs"]):
            self.assertEqual(timed["mode"], "line")
            self.assertGreater(timed["ticks"], fast["ticks"])
            samples_rad(fast, self.tool)
            path = sample_path(timed["start_deg"], self.tool, "line", timed["target"])
            segments += path["segments"]
            np.testing.assert_allclose(
                rotation(path["end_tcp"][3:]), rotation(angles), atol=6e-5
            )
        self.assertEqual(result["segments"], segments)
        expected = self.pose[:3] - 10 * rotation(angles)[:, 2]
        np.testing.assert_allclose(a["target"][:3], expected, atol=1e-7)
        np.testing.assert_allclose(result["end_tcp"][:3], self.pose[:3], atol=0.011)

    def test_movel_follows_start_orientation_if_omitted(self):
        result = self.make(kind="MOVEL", xyz_mm=self.pose[:3], approach_mm=10)
        a, b = result["legs"]
        expected = self.pose[:3] - 10 * rotation(self.pose[3:])[:, 2]
        np.testing.assert_allclose(a["target"], expected, atol=1e-7)
        self.assertEqual(b["target"], self.pose[:3])
        np.testing.assert_allclose(
            rotation(result["end_tcp"][3:]), rotation(self.pose[3:]), atol=0.00011
        )

    def test_line_failure_does_not_switch_to_movep(self):
        self.q = [-5.899, -29.97605, -39.46315, 6.60849, 3.98275, -55.65422]
        self.tool = dict(id=0, tcp=[0] * 6, mass_g=None)
        goal = forward(self.q, self.tool)
        goal[2] += 5
        args = dict(xyz_mm=goal[:3], rpy_deg=goal[3:])
        self.assertTrue(self.make(kind="MOVEP", **args))
        with self.assertRaisesRegex(PlanError, "line_failed"):
            self.make(kind="MOVEL", **args)

    def test_endpoint_clear_swept_tool_collision(self):
        goal = [75, *self.q[1:]]
        mid = [47.5, *self.q[1:]]
        self.spec["keepouts"] = [obstacle(forward(mid, self.tool)[:3])]
        for point in (self.q, goal):
            self.assertTrue(self.checker.check(self.spec, [point], self.tool)["ok"])
        with self.assertRaises(PlanError) as error:
            self.make(kind="MOVEJ", q_deg=goal)
        self.assertEqual(error.exception.code, "collision")
        self.assertEqual(error.exception.detail["zone"], "fixture")
        self.assertEqual(error.exception.detail["link"], "tool")
        self.assertLess(error.exception.detail["clearance_mm"], 0)

    def test_second_leg_collision_fails_whole_plan(self):
        goal = self.pose[:2] + [self.pose[2] - 20]
        args = dict(kind="MOVEL", xyz_mm=goal, rpy_deg=self.pose[3:], approach_mm=20)
        entry = self.make(**args)["legs"][0]["target"]
        self.spec["keepouts"] = [obstacle(goal)]
        self.assertTrue(self.make(kind="MOVEL", xyz_mm=entry[:3], rpy_deg=entry[3:]))
        with self.assertRaisesRegex(PlanError, "collision"):
            self.make(**args)
