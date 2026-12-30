"""The fixed lift is a readback operation, never an actuator request."""

import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from lift_check import LiftCheck, _code_audit
from lift_geometry import sweep
from live import Live
from m6 import ROOT
from twin_workspace import Workspace


class TestLiftCheck(unittest.TestCase):
    def setUp(self):
        self.arm = Live("mock")
        self.addCleanup(self.arm.close)
        self.usb = self.enterContext(patch("live.USB")).return_value
        data = json.loads((ROOT / "docs/commission-v9-20261222.json").read_text())
        self.board = {r["command"]: r["reply"] for r in data["log"]}
        self.usb.command.side_effect = self.board.__getitem__
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.ws = Workspace(self.arm.model, self.folder / "workcell.json")
        self.check = LiftCheck(self.arm.model)
        self.lock = threading.Lock()

    def review(self, **kwargs):
        return self.check.run(kwargs, self.arm, self.lock, self.ws)

    def test_real_log_including_cad_drop(self):
        for i in range(1, 7):
            self.board[f"axis {i}"]["timeout_ticks"] = 0
        r = self.review()
        json.dumps(r, allow_nan=False)
        self.assertFalse(r["actuation"])
        self.assertFalse(r["clearance_confirmed"])
        self.assertIsNone(r["zone_check"])
        self.assertEqual(r["timeout_ticks"], [0] * 6)
        self.assertGreater(r["samples"], 70)
        audit = r["motor_audit"]
        self.assertEqual(audit["samples"], 601)
        self.assertEqual(audit["period_ms"], 5)
        self.assertEqual(audit["source"], "host")
        self.assertAlmostEqual(audit["end_dz_mm"], 5, delta=0.15)
        self.assertGreater(audit["delta_deg"][4], 1.5)
        self.assertEqual(audit["pm_delta_deg"][4], -audit["delta_deg"][4])
        self.assertLess(r["endpoint_error_deg"], 0.001)
        self.assertLess(r["max_tcp_xy_mm"], 0.01)
        self.assertGreater(r["links"][1]["max_drop_mm"], 0.7)
        self.assertGreater(r["links"][2]["max_xy_mm"], 2.5)
        wrist = r["links"][5]
        self.assertAlmostEqual(
            wrist["end_min_z_mm"] - wrist["start_min_z_mm"], 5, places=2
        )
        cmds = [c.args[0] for c in self.usb.command.call_args_list]
        self.assertEqual(cmds.count("lift-plan"), 1)
        self.assertEqual(cmds.count("state"), 2)
        for i in range(1, 7):
            self.assertEqual(cmds.count(f"axis {i}"), 2)
        self.assertEqual(
            set(cmds),
            {"info", "state", "lift-plan", *(f"axis {i}" for i in range(1, 7))},
        )
        self.assertFalse(list(self.folder.iterdir()))

    def test_no_user_targets_or_writes(self):
        for params in ({"execute": True}, {"dz": 1}, {"command": "movej"}):
            with self.assertRaises(ValueError):
                self.review(**params)
        self.usb.command.assert_not_called()
        self.board["state"]["drive_state"][1] = 1
        with self.assertRaises(ValueError):
            self.review()
        self.assertNotIn(
            "lift-plan", [c.args[0] for c in self.usb.command.call_args_list]
        )

    def test_discard_untrusted_or_wrong_plan(self):
        for changes in (
            dict(source="mujoco"),
            dict(actuation=True),
            dict(duration_s=4),
            dict(segments=8),
            dict(end_deg=[0] * 6),
            dict(end_tcp=[0] * 6),
        ):
            with (
                self.subTest(changes=changes),
                patch.dict(self.board["lift-plan"], changes),
            ):
                with self.assertRaises(ValueError):
                    self.review()

    def test_cannot_reuse_changed_pose(self):
        def respond(cmd):
            if cmd == "lift-plan":
                self.board["state"] = dict(self.board["state"], estop=False)
            return self.board[cmd]

        self.usb.command.side_effect = respond
        with self.assertRaises(ValueError):
            self.review()

    def test_check_pm_even_if_xout_unchanged(self):
        def respond(cmd):
            if cmd == "lift-plan":
                j5 = self.board["axis 5"]
                self.board["axis 5"] = dict(j5, pm_rad=j5["pm_rad"] + 0.01)
            return self.board[cmd]

        self.usb.command.side_effect = respond
        with self.assertRaisesRegex(ValueError, "电机位置"):
            self.review()

    def test_reject_invalid_axis_before_plan(self):
        for change in (dict(timeout_ticks=-1), dict(motor_c=55), dict(mos_c=55)):
            with self.subTest(change=change), patch.dict(self.board["axis 2"], change):
                with self.assertRaises(ValueError):
                    self.review()
        self.assertNotIn(
            "lift-plan", [c.args[0] for c in self.usb.command.call_args_list]
        )

    def test_distinguish_unreachable_line_from_link_error(self):
        self.board["lift-plan"] = {"ok": False, "error": "line_failed"}
        with self.assertRaisesRegex(ValueError, "^line_failed$"):
            self.review()
        self.assertEqual(self.usb.command.call_args_list[-1].args, ("lift-plan",))

    def test_mixed_coupler_can_dip_despite_tcp(self):
        capture = json.loads((ROOT / "docs/lift-mixed-20261223.json").read_text())
        audit = _code_audit(
            self.arm.model,
            capture["plan"]["start_deg"],
            capture["motor_audit"]["pm_rad"],
        )
        self.assertTrue(audit["above_start"])
        self.assertEqual(audit["samples"], 601)
        self.assertGreater(audit["combinations"], 63)
        self.assertEqual(audit["coupler_min_dz_mm"], 0)
        self.assertLess(audit["coupler_mixed_min_dz_mm"], -0.003)
        self.assertAlmostEqual(audit["end_dz_mm"], 4.981, delta=0.02)
        self.assertGreater(audit["max_backstep_mm"], 0)

    def test_return_path_is_not_stationary(self):
        q = self.board["lift-plan"]["start_deg"]
        end = self.board["lift-plan"]["end_deg"]
        a = sweep(self.arm.model, [q, end, q])
        self.assertGreater(a[1]["max_drop_mm"], 0.7)
        for part in a:
            self.assertAlmostEqual(part["start_min_z_mm"], part["end_min_z_mm"])
        with self.assertRaises(ValueError):
            sweep(self.arm.model, np.array([q, [float("nan")] * 6]))
