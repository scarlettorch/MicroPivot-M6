"""Exercise the software stop latch offline with MuJoCo and synthetic feedback."""

import unittest

import numpy as np

from m6 import Controller, F6, Twin


class TestEstop(unittest.TestCase):
    def send(self, command, error=None):
        reply = self.arm.command(command)
        self.assertEqual(reply["ok"], error is None, (command, reply))
        self.assertEqual(reply.get("error"), error, (command, reply))
        return reply

    def advance(self, ticks):
        for _ in range(ticks):
            self.arm.tick()
        return self.send("state")

    def test_stop_during_motion_and_reset_without_resuming(self):
        self.arm = Twin()
        self.assertFalse(self.send("state")["estop"])
        self.send("reset-estop", "not_latched")
        self.send("movej 30 0 0 0 0 0 4")
        before = self.advance(400)
        self.assertEqual(before["mode"], "moving")
        self.assertTrue(0 < before["q_deg"][0] < 30)
        stopped = self.send("estop")
        self.assertTrue(stopped["estop"])
        self.assertEqual(stopped["mode"], "settling")
        self.assertEqual(stopped["target_deg"], before["q_deg"])
        self.send("reset-estop", "not_ready")
        self.send("clear", "no_fault")

        held = self.advance(200)
        self.assertEqual(held["mode"], "idle")
        self.assertTrue(held["estop"])
        self.assertEqual(self.send("estop"), held)
        for command in (
            "movej 0 0 0 0 0 0",
            "movep 100 50 320 0 0 0",
            "movel 100 50 320",
            "tool 40",
            "monitor 0 0 0 0 0 0",
        ):
            with self.subTest(command=command):
                self.send(command, "estop")
        self.assertEqual(self.send("state"), held)
        self.assertFalse(self.send("reset-estop")["estop"])
        after = self.advance(900)
        self.assertEqual(after["mode"], "idle")
        self.assertEqual(after["target_deg"], stopped["target_deg"])
        np.testing.assert_allclose(after["q_deg"], before["q_deg"], atol=0.001)
        self.send("movej 0 0 0 0 0 0")
        self.assertEqual(self.advance(1)["mode"], "moving")

    def test_fault_before_estop_and_clear_without_unlocking(self):
        self.arm = Controller()

        def sample(current):
            self.arm.lib.m6_step(0.005, F6(), F6(), F6(current), None)

        sample(0)
        self.send("monitor 1 0 0 0 0 0")
        sample(-1)
        stopped = self.send("estop")
        self.assertTrue(stopped["estop"])
        self.assertEqual((stopped["fault"], stopped["axis"]), ("overcurrent", 1))
        self.send("reset-estop", "not_ready")
        self.send("clear", "overcurrent")
        sample(0)
        self.send("reset-estop", "not_ready")
        cleared = self.send("clear")
        self.assertEqual(cleared["fault"], "")
        self.assertTrue(cleared["estop"])
        self.send("reset-estop", "not_ready")
        for _ in range(20):
            sample(0)
        self.assertTrue(self.send("state")["estop"])
        self.send("movej 5 0 0 0 0 0", "estop")
        self.assertFalse(self.send("reset-estop")["estop"])

    def test_feedback_loss_while_latched(self):
        self.arm = Controller()
        self.arm.lib.m6_step(0.005, F6(0.2), None, None, None)
        self.send("estop")
        # Once an external pose was received, a missing pose is a fault.
        lost = self.advance(1)
        self.assertEqual(lost["fault"], "feedback")
        self.assertTrue(lost["estop"])
        self.send("clear", "feedback")
        self.send("reset-estop", "not_ready")
        self.assertTrue(self.send("state")["estop"])
