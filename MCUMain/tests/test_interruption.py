"""Never open a serial device. Exercise loss and interruption from a measured pose."""

import json
import unittest

import numpy as np

from m6 import ROOT, Twin


class Interruption(unittest.TestCase):
    def setUp(self):
        self.snapshot = json.loads((ROOT / "docs/commissioning.json").read_text())[
            "last"
        ]
        self.arm = Twin(initial=self.snapshot)
        x, y, z = self.snapshot["tcp"][:3]
        self.command = f"movel {x} {y} {z + 5} 3"
        self.assertTrue(self.arm.command(self.command)["ok"])
        self.advance(300)

    def advance(self, ticks):
        for _ in range(ticks):
            self.arm.tick()
        return self.arm.command("state")

    def test_interrupted_motion_never_restarts(self):
        arm = self.arm
        before = arm.command("state")
        self.assertEqual(before["mode"], "moving")
        arm.lib.m6_sim_step(0.005, None, None, arm.target)
        arm.data.ctrl[:] = arm.target
        self.assertEqual(arm.command("state")["fault"], "feedback")
        self.assertEqual(arm.command("clear")["error"], "feedback")
        self.assertEqual(arm.command(self.command)["error"], "fault")
        stable = self.advance(500)
        self.assertEqual(stable["mode"], "fault")
        np.testing.assert_allclose(stable["q_deg"], before["q_deg"], atol=0.001)
        self.assertTrue(arm.command("clear")["ok"])
        self.assertEqual(self.advance(500)["mode"], "idle")
        np.testing.assert_allclose(
            arm.data.qpos, np.radians(before["q_deg"]), atol=0.0001
        )

    def test_stop_holds_intermediate_pose(self):
        before = self.arm.command("stop")
        after = self.advance(500)
        self.assertEqual(after["mode"], "idle")
        self.assertAlmostEqual(after["tcp"][2], before["tcp"][2], places=2)
        self.assertTrue(2 < after["tcp"][2] - self.snapshot["tcp"][2] < 3)
