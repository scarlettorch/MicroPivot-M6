"""Compare the bare-arm C gravity estimate with static MuJoCo inverse dynamics."""

import ctypes as ct
import json
from pathlib import Path
import unittest

import mujoco as mj
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
Vector = ct.c_float * 6


class TestGravity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        cls.model.body_gravcomp[:] = 0
        cls.gravity = ct.CDLL(str(ROOT / "build/libm6.so")).m6_gravity_bare
        cls.gravity.argtypes = [ct.POINTER(ct.c_float)] * 2
        cls.gravity.restype = ct.c_bool

    def compare(self, angles):
        q = Vector(*angles)
        data = mj.MjData(self.model)
        data.qpos[:] = q  # Use the same rounded float inputs as the MCU.
        data.qvel[:] = 0
        mj.mj_forward(self.model, data)
        # At rest, bias contains only gravity, independent of contacts and PD.
        torque = Vector(*([float("nan")] * 6))
        self.assertTrue(self.gravity(q, torque))
        np.testing.assert_allclose(
            np.asarray(torque), data.qfrc_bias, atol=3e-6, rtol=0, equal_nan=False
        )

    def test_logged_lift(self):
        report = json.loads((ROOT / "docs/lift-audit-20261222.json").read_text())
        for field in ("start_deg", "end_deg"):
            with self.subTest(field=field):
                self.compare(np.deg2rad(report["plan"][field]))

    def test_sampled_joint_space(self):
        self.compare(np.zeros(6))
        rng = np.random.default_rng(20261222)
        low, high = self.model.jnt_range.T
        for i, q in enumerate(rng.uniform(low, high, size=(128, 6))):
            with self.subTest(sample=i):
                self.compare(q)

    def test_invalid_joint_preserves_entire_output(self):
        for joint, (low, high) in enumerate(self.model.jnt_range):
            for bad in (low - 0.001, high + 0.001, np.nan, np.inf, -np.inf):
                with self.subTest(joint=joint + 1, bad=bad):
                    q = Vector()
                    q[joint] = bad
                    torque = Vector(11, 22, 33, 44, 55, 66)
                    original = bytes(torque)
                    self.assertFalse(self.gravity(q, torque))
                    self.assertEqual(bytes(torque), original)


if __name__ == "__main__":
    unittest.main()
