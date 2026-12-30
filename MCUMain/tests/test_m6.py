"""Run with .venv/bin/python -m unittest discover -s tests -v"""

import math
import unittest

import numpy as np

from m6 import Controller, F6, Twin
from model import generate


def values(items):
    return " ".join(f"{v:.7f}" for v in items)


def rotation(pose):
    r, p, y = np.radians(pose[3:])
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return (
        np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    )


class ArmCase(unittest.TestCase):
    def send(self, command, error=None):
        r = self.arm.command(command)
        self.assertEqual(r.get("error"), error, (command, r))
        self.assertEqual(r["ok"], error is None)
        return r

    def finish(self, move):
        seconds = self.send(move)["duration_s"]
        refs = []
        for _ in range(math.ceil((seconds + 2.2) * 200)):
            self.arm.tick()
            state = self.send("state")
            refs.append(state["target_deg"])
            if state["mode"] == "idle":
                return np.radians(refs)
            self.assertNotEqual(state["mode"], "fault", state)
        self.fail("never settled")


class TestController(ArmCase):
    def setUp(self):
        self.arm = Controller()

    def test_model_files(self):
        self.assertEqual(generate.header(), (generate.HERE / "m6_geometry.h").read_text())
        self.assertEqual(generate.model(), (generate.HERE / "m6.xml").read_text())

    def test_rejection_is_atomic(self):
        original = self.send("state")
        for cmd, error in [
            ("movej 0 76 0 0 0 0", "joint_limit"),
            ("movej 0 0 0 0 0", "arguments"),
            ("movej 45 0 0 0 0 0 0.1", "duration"),
            ("movej 0 0 0 0 0 0 130", "duration"),
            ("movep 0 0 550 0 0 0", "ik_failed"),
            ("movel 0 0 450", "line_failed"),
            ("tool -1", "tool_length"),
            ("tool 80.1", "tool_length"),
            ("tool nan", "number"),
            ("tool 5x", "number"),
            ("tool 1e500", "number"),
            ("monitor 1 0 0 0 0 0", "current_missing"),
        ]:
            self.send(cmd, error)
            self.arm.tick()
            self.assertEqual(original, self.send("state"))

    def test_stop(self):
        self.send("movej 30 0 0 0 0 0")
        for _ in range(180):
            self.arm.tick()
        self.send("tool 80", "busy")
        self.send("movej 0 0 0 0 0 0", "busy")
        held = self.send("stop")["q_deg"][0]
        self.assertTrue(0 < held < 30)
        for _ in range(600):
            self.arm.tick()
        self.assertEqual(self.send("state")["q_deg"][0], held)

    def test_feedback_loss(self):
        q = F6(0.4, 0, 0, 0, 0, 0)
        target = F6()
        step = self.arm.lib.m6_step
        step(0.005, q, F6(), F6(), target)
        self.assertEqual(list(q), list(target))
        self.send("monitor 1 1 1 1 1 1")
        step(0.005, q, F6(), F6(0, 0, -1, 0, 0, 0), target)
        self.assertEqual(self.send("state")["axis"], 3)
        self.send("clear", "overcurrent")
        step(0.005, q, F6(), F6(), target)
        self.send("clear")
        step(0.005, q, F6(), None, target)
        self.assertEqual(self.send("state")["fault"], "current_missing")
        step(0.005, q, F6(), F6(), target)
        self.send("clear")
        self.arm.tick()
        self.send("clear", "feedback")
        step(0.005, F6(float("nan")), F6(), F6(), target)
        self.send("clear", "feedback")

    def test_time_law(self):
        refs = self.finish("movej 20 -25 35 10 -30 15")
        np.testing.assert_allclose(np.degrees(refs[-1]), [20, -25, 35, 10, -30, 15], atol=0.0001)
        for path in (refs, self.finish("movel 192 57 330")):
            speed = np.diff(path, axis=0) * 200
            self.assertTrue(np.all(abs(speed) < [0.351] * 3 + [0.501] * 3))
            # Position telemetry rounds to five decimal places in degrees.
            accel = np.diff(speed, axis=0) * 200
            self.assertTrue(np.all(abs(accel) < [0.55] * 3 + [1.05] * 3), abs(accel).max(axis=0))


class TestTwin(ArmCase):
    def setUp(self):
        self.arm = Twin()

    def test_tool(self):
        np.testing.assert_allclose(self.send("state")["tcp"][:3], [0, 0, 427.67945], atol=0.0001)
        self.finish("movej 20 -25 35 10 -30 15")
        base = self.send("state")["tcp"]
        for length in [80, 17.25, 0]:
            tcp = self.send(f"tool {length}")["tcp"]
            np.testing.assert_allclose(
                tcp[:3], base[:3] + rotation(base)[:, 2] * length, atol=0.0001
            )
            np.testing.assert_allclose(tcp[:3], self.arm.data.site("tcp").xpos * 1000, atol=0.0001)

    def test_fk_ik_round_trip(self):
        arm = self.arm
        for length in [0, 25.5, 80]:
            self.send(f"tool {length}")
            for q in np.random.default_rng(200).uniform(-1, 1, (1000, 6)) * generate.LIMIT_DEG:
                arm.data.qpos[:] = np.radians(q)
                arm.mj.mj_forward(arm.model, arm.data)
                tcp = arm.data.site("tcp")
                pose = self.send("fk " + values(q))["tcp"]
                self.assertLess(math.dist(pose[:3], tcp.xpos * 1000), 0.0002)
                self.assertLess(np.linalg.norm(rotation(pose) - tcp.xmat.reshape(3, 3)), 0.0001)
                solution = self.send("ik " + values(pose))["q_deg"]
                arm.data.qpos[:] = np.radians(solution)
                arm.mj.mj_forward(arm.model, arm.data)
                self.assertLess(math.dist(pose[:3], tcp.xpos * 1000), 0.011)
                self.assertLess(np.linalg.norm(rotation(pose) - tcp.xmat.reshape(3, 3)), 0.00011)

    def test_cartesian(self):
        self.send("tool 80")
        self.finish("movel 0 0 497.67945")
        self.assertLess(math.dist([0, 0, 497.67945], self.send("state")["tcp"][:3]), 0.02)
        self.finish("movel 0 0 507.67945")
        self.assertLess(math.dist([0, 0, 507.67945], self.send("state")["tcp"][:3]), 0.02)
        self.finish("movep 100 50 430 0 0 0")
        self.assertLess(math.dist([100, 50, 430], self.send("state")["tcp"][:3]), 0.02)
        refs = self.finish("movel 100 50 420")
        for q in refs[::5]:
            pose = self.send("fk " + values(np.degrees(q)))["tcp"]
            self.assertLess(math.dist(pose[:2], [100, 50]), 0.04)
            self.assertLess(math.dist(pose[3:], [0, 0, 0]), 0.015)

    def test_stop_with_inertia(self):
        self.send("movej 35 20 30 0 -20 0")
        for _ in range(250):
            self.arm.tick()
        held = self.send("stop")["q_deg"]
        self.assertTrue(0 < held[0] < 35)
        for _ in range(150):
            self.arm.tick()
        state = self.send("state")
        self.assertEqual(state["mode"], "idle")
        np.testing.assert_allclose(state["q_deg"], held, atol=0.001)

    def test_disturbance(self):
        self.assertEqual(self.send("state")["current_source"], "estimate")
        self.send("monitor .25 .25 .25 .25 .25 .25")
        self.send("movej 5 5 5 5 5 5")
        f = self.arm.data.body("link6").xfrc_applied
        f[0] = 5
        for _ in range(70):
            self.arm.tick()
        self.assertEqual(self.send("state")["fault"], "overcurrent")
        self.send("stop")
        self.send("movej 0 0 0 0 0 0", "fault")
        self.send("clear", "overcurrent")
        f[0] = 0
        for _ in range(100):
            self.arm.tick()
        self.send("clear")
        for _ in range(20):
            self.arm.tick()
        self.assertEqual(self.send("state")["mode"], "idle")
