"""Replay actual idle v13 diagnostics and verify the geometry notice."""

import json
from unittest.mock import Mock, patch
import unittest
import numpy as np
import mujoco as mj

from m6 import ROOT
from live import Live, posture
from drive_timeout import inspect_or_apply
from commission import diagnostic_response, wrist_info, check_info


class WristDiagnostics(unittest.TestCase):
    def setUp(self):
        self.trace = json.loads(
            (ROOT / "docs/wrist-v13-bench-20261222.json").read_text()
        )["log"]
        self.info = self.trace[0]["reply"]

    def test_only_known_idle_variant(self):
        self.assertTrue(wrist_info(self.info))
        self.assertEqual(check_info(self.info), 9)
        self.assertTrue(diagnostic_response("info", self.info))
        self.assertFalse(diagnostic_response("state", self.info))
        for invalid in [
            dict(wrist_phase="active"),
            dict(wrist_phase="fault"),
            dict(wrist_phase="ready"),
            dict(wrist_axis=5),
            dict(api=8),
            dict(bench_cycle19=False),
            dict(firmware="other"),
            dict(actuation=False),
        ]:
            self.assertFalse(diagnostic_response("info", dict(self.info, **invalid)))

    def test_no_implicit_wrist(self):
        usb = Mock()
        usb.port.in_waiting = 0
        usb.command.return_value = self.info
        with self.assertRaises(ValueError):
            inspect_or_apply(usb, dict(log=[]), apply=True)
        usb.command.assert_called_once_with("info")

    def test_bench_replay(self):
        usb = Mock()
        usb.port.in_waiting = 0

        def answer(cmd):
            row = self.trace.pop(0)
            self.assertEqual(cmd, row["command"])
            return row["reply"]

        usb.command.side_effect = answer
        report = dict(log=[])
        inspect_or_apply(usb, report, wrist=True, bench=True)
        self.assertFalse(self.trace)
        self.assertTrue(report["verified_100ms"])
        self.assertEqual(report["bench"]["reads_per_cycle"], 19)
        self.assertFalse(
            any(x["command"].startswith(("wrist-", "set-")) for x in report["log"])
        )

    def test_live_and_straight(self):
        board = {x["command"]: x["reply"] for x in self.trace}
        arm = Live("mock")
        self.addCleanup(arm.close)
        with patch("live.USB") as usb:
            usb.return_value.command.side_effect = board.__getitem__
            s = arm.snapshot(fixture=True)
            self.assertTrue(s["ok"], s)
            self.assertEqual(s["wrist_phase"], "locked")
            self.assertEqual(s["posture"]["jacobian_rank"], 6)
            self.assertGreater(s["posture"]["j6_from_up_deg"], 175)
            self.assertLess(s["tcp"][2], 20)
            self.assertTrue(
                all(
                    x.args[0] in ("info", "state") or x.args[0].startswith("axis ")
                    for x in usb.return_value.command.call_args_list
                )
            )
        arm.data.qpos[:] = 0
        mj.mj_forward(arm.model, arm.data)
        zero = posture(arm.model, arm.data)
        self.assertEqual(zero["jacobian_rank"], 3)
        self.assertTrue(zero["near_singularity"])
        self.assertEqual(zero["j6_from_up_deg"], 0)
        before = arm.data.site("tcp").xpos.copy()
        arm.data.qpos[5] = np.deg2rad(0.15)
        mj.mj_forward(arm.model, arm.data)
        np.testing.assert_allclose(arm.data.site("tcp").xpos, before, atol=1e-10)
