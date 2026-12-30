"""Replay a fixed disabled snapshot without opening a device or editing the workcell."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from tools import arm_roundtrip as arm


def workcell():
    # Freeze the matching workcell for tests even when the operator edits it.
    return dict(
        revision="e2defb5038e24c619d5cbf9188d8595a",
        spec=dict(
            bounds=dict(min=[-400, -400, 0], max=[400, 400, 500]),
            keepouts=[
                dict(name="禁入区 2", min=[-25, 114, 0], max=[426, 349, 500]),
                dict(name="禁入区 1", min=[-352, -266, 0], max=[-113, 224, 500]),
            ],
            margin_mm=5, tool_radius_mm=0,
        ),
    )


class ArmReplayTests(unittest.TestCase):
    def setUp(self):
        self.usb = self.enterContext(patch("m6.USB.__init__", side_effect=AssertionError("USB")))
        self.archive = json.loads(arm.DEFAULT.read_text())
        self.cell = workcell()

    def tearDown(self):
        self.usb.assert_not_called()

    def test_wide_roundtrip_from_board_preview(self):
        record = json.loads(arm.WIDE.read_text())
        result = arm.simulate(record, self.cell, wide=True)
        start = np.asarray(result["start_tcp"])
        self.assertFalse(result["actuation"])
        self.assertFalse(result["motion_permitted"])
        self.assertEqual(result["frames"], 4841)
        self.assertEqual(result["wrist_reason"], "complete")
        self.assertGreater(min(result["clearance_mm"].values()), 0)
        moves = result["moves"]
        self.assertEqual([m["end_frame"] for m in moves], [1210, 2420, 3630, 4840])
        self.assertTrue(all(m["duration_s"] == 6 and m["kind"] == "MOVEL" for m in moves))
        up, turned, straight, back = [np.asarray(m["end_tcp"]) for m in moves]
        self.assertAlmostEqual(np.linalg.norm(start[:2]) - np.linalg.norm(up[:2]), 16, delta=0.01)
        np.testing.assert_allclose((up - start)[2:], [40, 0, 0, 0], atol=0.01)
        np.testing.assert_allclose(turned - up, [0, 0, 0, 0, 0, 40], atol=0.01)
        np.testing.assert_allclose(straight, up, atol=0.01)
        np.testing.assert_allclose(back, start, atol=0.01)
        self.assertEqual(moves[1]["peak_axis"], 6)
        self.assertEqual(moves[1]["substep_ms"], 1)
        self.assertGreater(moves[1]["peak_speed_deg_s"], moves[1]["peak_5ms_deg_s"])
        c = result["controller_preview"]
        self.assertFalse(c["actuation"])
        self.assertFalse(c["motion_permitted"])
        self.assertFalse(c["lift_height_ok"])
        self.assertEqual((c["samples"], c["lift"]["samples"]), (4801, 1201))
        self.assertLess(c["first_hold_dz_per_axis_mm"][1], -0.02)
        self.assertLess(c["mixed"]["mixed_hold_min_dz_mm"], -0.02)
        self.assertLess(max(c["max_reference_difference_deg"]), 0.01)
        self.assertAlmostEqual(max(c["peak_deg_s"]), moves[1]["peak_5ms_deg_s"], delta=0.01)
        np.testing.assert_allclose(c["end_deg"][-1], result["start_deg"], atol=0.00001)

    def test_default_motion_and_quantization(self):
        result = arm.simulate(self.archive, self.cell)
        start = self.archive["scans"][-1]["state"]
        self.assertEqual(result["start_deg"], start["q_deg"])
        self.assertEqual(result["wrist_reason"], "cancelled")
        self.assertFalse(result["actuation"])
        self.assertFalse(result["motion_permitted"])
        self.assertEqual(result["sample_ms"], 5)
        self.assertEqual(result["frames"], 1631)
        self.assertGreater(min(result["clearance_mm"].values()), 0)
        self.assertGreater(result["max_quantization_mm"], 0)
        moves = result["moves"]
        self.assertEqual([m["kind"] for m in moves], ["MOVEL", "MOVEP", "MOVEJ"])
        self.assertEqual([m["start_frame"] for m in moves], [0, 610, 1020])
        self.assertEqual([m["end_frame"] for m in moves], [610, 1020, 1630])
        up, turn, back = [np.array(m["end_tcp"]) for m in moves]
        np.testing.assert_allclose(up - start["tcp"], [0, 0, 5, 0, 0, 0], atol=0.01)
        np.testing.assert_allclose(turn - up, [0, 0, 0, 0, 0, 1], atol=0.01)
        np.testing.assert_allclose(back, start["tcp"], atol=0.001)
        for field in ("reference_deg", "simulation_deg", "nearest_deg"):
            q = np.asarray(result[field])
            self.assertEqual(q.shape, (1631, 6))
            self.assertTrue(np.isfinite(q).all())
            np.testing.assert_allclose(q[-1], start["q_deg"], atol=0.0111)
        np.testing.assert_allclose(result["reference_deg"], result["nearest_deg"], atol=0.0111)
        # The nearest MIT code at the end of lift uses J5's negative motor sign.
        pm = self.archive["scans"][-1]["axes"][4]["pm_rad"]
        base = start["q_deg"][4]
        code = round((pm - np.deg2rad(result["reference_deg"][600][4] - base) + 12.5) * 65535 / 25)
        expected = base - np.rad2deg(code * 25 / 65535 - 12.5 - pm)
        self.assertAlmostEqual(result["nearest_deg"][600][4], expected, delta=0.0001)

    def test_review_format_and_invalid_readings(self):
        report = json.loads((arm.ROOT / "docs/arm-review-20261223.json").read_text())
        state, reason = arm.snapshot(report, self.cell)
        self.assertEqual(reason, "response_unresolved")
        self.assertEqual(state["q_deg"], report["scans"][-1]["state"]["q_deg"])
        with self.assertRaises(ValueError):
            arm.snapshot(dict(report, review_complete=False), self.cell)
        for path, bad in (
            (["zone_revision"], "changed"), (["actuation"], True),
            (["info", "bus_error"], 1), (["result", "disabled"], False),
            (["scans", 0, "state", "drive_state", 0], 1),
            (["scans", 1, "axes", 4, "sign"], 1),
            (["scans", 2, "axes", 5, "timeout_ticks"], 0),
            (["scans", 2, "axes", 0, "pm_rad"], 1),
            (["scans", 0, "state", "tcp", 0], 777),
            (["scans", 1, "state", "q_deg", 1], -76),
        ):
            with self.subTest(path=path), self.assertRaises(ValueError):
                record = json.loads(arm.DEFAULT.read_text())
                node = record
                for key in path[:-1]:
                    node = node[key]
                node[path[-1]] = bad
                arm.snapshot(record, self.cell)

    def test_reject_unreachable_fast_or_blocked_paths(self):
        with self.assertRaisesRegex(ValueError, "line_failed"):
            arm.simulate(self.archive, self.cell, lift_mm=50)
        with self.assertRaisesRegex(ValueError, "duration"):
            arm.simulate(self.archive, self.cell, seconds=(0.1, 2, 3))
        self.cell["spec"]["keepouts"].append(
            dict(name="障碍物", min=[210, -86, 55], max=[230, -65, 70]))
        with self.assertRaisesRegex(ValueError, "collision"):
            arm.simulate(self.archive, self.cell)

    def test_export_and_changed_workcell(self):
        tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        output = tmp / "plan.json"
        args = [str(arm.DEFAULT), "--output", str(output)]
        with patch.object(arm, "load_zones", return_value=self.cell), redirect_stdout(StringIO()):
            self.assertEqual(arm.main(args), 0)
        payload = output.read_bytes()
        self.assertEqual(len(json.loads(payload)["nearest_deg"]), 1631)
        with patch.object(arm, "simulate", return_value={"actuation": False}), redirect_stderr(StringIO()):
            with patch.object(arm, "load_zones", return_value=self.cell):
                self.assertEqual(arm.main(args), 1)
            with patch.object(arm, "load_zones", side_effect=[self.cell, dict(self.cell, revision="new")]):
                self.assertEqual(arm.main(["--output", str(tmp / "second.json")]), 1)
        self.assertFalse((tmp / "second.json").exists())
        self.assertEqual(output.read_bytes(), payload)
