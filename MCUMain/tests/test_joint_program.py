"""Offline service steps and absolute joint moves from the archived pose."""

import json
import unittest
from unittest.mock import patch

import numpy as np

from m6 import ROOT
from tests.test_arm_roundtrip import workcell
from tools import six_loop


GOAL = [-16, -57, 33, -3, 72, -53]


class JointProgramTests(unittest.TestCase):
    def setUp(self):
        usb = self.enterContext(
            patch("m6.USB.__init__", side_effect=AssertionError("USB"))
        )
        self.addCleanup(usb.assert_not_called)
        self.enterContext(patch.object(six_loop, "load_zones", return_value=workcell()))
        archive = json.loads(
            (ROOT / "docs/arm-after-fixture-20261223.json").read_text()
        )
        self.start = archive["readback"]["states"][-1]["state"]["q_deg"]

    def simulate(self, **kwargs):
        result = six_loop.run(**kwargs)
        self.assertEqual(result["source"], "offline_mujoco_mit")
        self.assertIs(result["actuation"], False)
        self.assertIs(result["motion_permitted"], False)
        self.assertEqual(result["replies"], 6 * result["cycles"])
        np.testing.assert_allclose(result["start_deg"], self.start, atol=1e-5)
        return result

    def completed_moves(self, **kwargs):
        result = self.simulate(**kwargs)
        self.assertIs(result["completed"], True, result["reason"])
        self.assertIsNone(result["reason"])
        moves = result["moves"]
        self.assertEqual(len(moves), 3 if kwargs.get("return_home") else 2)
        self.assertEqual(moves[0]["kind"], "hold")
        self.assertGreaterEqual(moves[0]["cycles"], 60)
        self.assertEqual(result["cycles"], sum(m["cycles"] for m in moves))
        for previous, move in zip(moves, moves[1:]):
            self.assertGreater(move["cycles"], 0)
            np.testing.assert_allclose(
                move["start_deg"], previous["end_deg"], atol=1e-5, rtol=0
            )
        return moves

    def check_target(self, move, expected):
        np.testing.assert_allclose(move["goal_deg"], expected, atol=1e-5, rtol=0)
        self.assertLess(np.max(np.abs(np.subtract(move["end_deg"], expected))), 0.06)

    def test_each_axis_both_directions(self):
        for axis in range(1, 7):
            for direction in (-1, 1):
                with self.subTest(axis=axis, direction=direction):
                    _, step = self.completed_moves(axis=axis, direction=direction)
                    self.assertEqual(step["kind"], "step")
                    expected = np.array(step["start_deg"])
                    expected[axis - 1] += direction * 0.15
                    self.check_target(step, expected)
                    delta = step["end_deg"][axis - 1] - step["start_deg"][axis - 1]
                    self.assertGreater(direction * delta, 0)

    def test_absolute_joints_and_optional_return(self):
        for home in (False, True):
            with self.subTest(return_home=home):
                moves = self.completed_moves(
                    joints=GOAL.copy(), duration_ms=2000, return_home=home
                )
                self.check_target(moves[1], GOAL)
                if home:
                    self.check_target(moves[2], self.start)

    def test_step_return_uses_archived_pose(self):
        _, step, home = self.completed_moves(axis=6, direction=1, return_home=True)
        self.assertEqual(step["kind"], "step")
        self.check_target(home, self.start)

    def test_delayed_loss_interrupts_joint_move_after_good_replies(self):
        r = six_loop.run(
            joints=GOAL, duration_ms=2000, drop_axis=5, drop_after_joint_ms=1000
        )
        self.assertFalse(r["completed"] or r["actuation"] or r["motion_permitted"])
        self.assertEqual(
            (r["reason"], r["failed_move"], r["failed_axis"]),
            ("exchange", "joints", 5),
        )
        self.assertEqual([m["kind"] for m in r["moves"]], ["hold"])
        self.assertEqual(r["cycles"], r["moves"][0]["cycles"] + 200)
        self.assertEqual(r["replies"], 6 * r["cycles"] + 4)
        self.assertGreater(max(abs(np.subtract(r["last_deg"], self.start))), 0.1)
        self.assertGreater(max(abs(np.subtract(r["last_deg"], GOAL))), 0.1)

    def test_invalid_arguments(self):
        for args in (
            dict(axis=0),
            dict(axis=0, direction=1),
            dict(axis=7, direction=-1),
            dict(direction=0),
            dict(axis=1, direction=0),
            dict(axis=1, direction=1, joints=GOAL),
            dict(joints=GOAL[:-1]),
            dict(joints=GOAL + [0]),
            dict(joints=GOAL[:-1] + [float("nan")]),
            dict(joints=GOAL, duration_ms=0),
            dict(joints=GOAL, duration_ms=2001),
            dict(joints=GOAL, drop_after_joint_ms=500),
            dict(drop_axis=5, drop_after_joint_ms=500),
            dict(joints=GOAL, drop_axis=5, drop_after_joint_ms=-5),
            dict(joints=GOAL, drop_axis=5, drop_after_joint_ms=3),
            dict(joints=GOAL, drop_axis=5, drop_after_joint_ms=6000),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                six_loop.run(**args)

    def test_out_of_range_or_too_fast_rejected_by_planner(self):
        for index, limit in enumerate((180, 75, 120, 180, 90, 180)):
            with self.subTest(axis=index + 1):
                goal = GOAL.copy()
                goal[index] = limit + 1
                result = self.simulate(joints=goal, duration_ms=2000)
                self.assertIs(result["completed"], False)
                self.assertEqual(result["reason"], "plan")
        result = self.simulate(joints=GOAL.copy(), duration_ms=100)
        self.assertIs(result["completed"], False)
        self.assertEqual(result["reason"], "plan")
