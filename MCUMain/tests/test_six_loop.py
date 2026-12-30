"""Six-axis MIT simulation from the recorded bare-arm pose. No devices."""

import json
import unittest
from unittest.mock import patch

import numpy as np

from m6 import ROOT
from tests.test_arm_roundtrip import workcell
from tools import six_loop


class SixLoopTests(unittest.TestCase):
    def setUp(self):
        usb = self.enterContext(
            patch("m6.USB.__init__", side_effect=AssertionError("USB"))
        )
        self.addCleanup(usb.assert_not_called)
        self.enterContext(patch.object(six_loop, "load_zones", return_value=workcell()))

    def offline(self, result):
        self.assertEqual(result["source"], "offline_mujoco_mit")
        self.assertIs(result["actuation"], False)
        self.assertIs(result["motion_permitted"], False)

    def test_hold_lift_turn_and_return(self):
        result = six_loop.run()
        self.offline(result)
        self.assertIs(result["completed"], True)
        self.assertIsNone(result["reason"])
        archive = json.loads(
            (ROOT / "docs/arm-after-fixture-20261223.json").read_text()
        )
        measured = archive["readback"]["states"][-1]["state"]
        np.testing.assert_allclose(result["start_deg"], measured["q_deg"], atol=1e-5)
        start = np.array(result["start_tcp"])
        np.testing.assert_allclose(start, measured["tcp"], atol=0.01)
        moves = result["moves"]
        self.assertEqual(
            [m["kind"] for m in moves], ["hold", "up", "turned", "straight", "home"]
        )
        self.assertGreaterEqual(moves[0]["cycles"], 60)
        self.assertTrue(all(m["cycles"] > 0 for m in moves))
        self.assertEqual(result["cycles"], sum(m["cycles"] for m in moves))
        self.assertEqual(result["replies"], 6 * result["cycles"])

        up = start.copy()
        up[:2] *= 1 - 16 / np.linalg.norm(start[:2])
        up[2] += 40
        turned = up.copy()
        turned[5] += 40
        for move, target in zip(moves, [start, up, turned, up, start], strict=True):
            with self.subTest(kind=move["kind"]):
                end = np.asarray(move["end_tcp"])
                self.assertLessEqual(np.linalg.norm(end[:3] - target[:3]), 1)
                np.testing.assert_allclose(end[3:], target[3:], atol=0.6, rtol=0)
        for key in ("peak_effort_nm", "peak_speed_deg_s", "max_tracking_deg"):
            values = np.array([m[key] for m in moves])
            self.assertEqual(values.shape, (5, 6))
            self.assertTrue(np.isfinite(values).all())
        self.assertTrue(
            np.all(np.max(np.abs([m["peak_effort_nm"][:3] for m in moves]), axis=0) > 0)
        )
        self.assertTrue(
            np.all(np.max([m["peak_speed_deg_s"] for m in moves[1:]], axis=0) > 0)
        )

    def test_missing_reply_aborts_first_cycle(self):
        for axis in range(1, 7):
            with self.subTest(axis=axis):
                result = six_loop.run(drop_axis=axis)
                self.offline(result)
                self.assertIs(result["completed"], False)
                self.assertEqual(result["reason"], "exchange")
                self.assertEqual(result["failed_axis"], axis)
                self.assertEqual(
                    (result["replies"], result["cycles"], result["moves"]),
                    (axis - 1, 0, []),
                )

    def test_no_gravity_compensation_cannot_complete(self):
        result = six_loop.run(gravity=False)
        self.offline(result)
        self.assertIs(result["completed"], False)
        self.assertEqual((result["failed_move"], result["reason"]), ("hold", "settle"))
        self.assertEqual(result["cycles"], 59)
        self.assertLess(result["last_deg"][1] - result["start_deg"][1], -0.25)

    def test_obstruction_rejects_planning(self):
        cell = workcell()
        cell["spec"]["keepouts"].append(
            dict(name="夹具", min=[210, -86, 55], max=[230, -65, 70])
        )
        with patch.object(six_loop, "load_zones", return_value=cell):
            r = six_loop.run()
        self.assertEqual((r["reason"], r["replies"], r["cycles"]), ("plan", 0, 0))
        self.offline(r)
