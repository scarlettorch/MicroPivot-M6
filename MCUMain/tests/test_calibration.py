"""Recheck recorded calibration data without opening a serial port."""

from copy import deepcopy
import gzip
import json
import math
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np

import calibration as cal
from j6_panel import Workcell


STEM = cal.ROOT / "docs/calibration-20261223-1156"


class CalibrationTest(TestCase):
    def setUp(self):
        self.usb = self.enterContext(patch.object(cal, "USB"))
        with gzip.open(STEM.with_suffix(".json.gz")) as f:
            self.record = json.load(f)
        self.samples = self.record["rows"]

    def tearDown(self):
        self.usb.assert_not_called()

    def test_pose(self):
        result = cal.load(STEM.with_suffix(".json.gz"))
        cached = json.loads(STEM.with_suffix(".json").read_text())
        for key in ("q_deg", "range_deg", "from_time", "to_time", "zone_revision"):
            self.assertEqual(result[key], cached[key])
        self.assertEqual(result["phase"], "fault")
        self.assertFalse(result["motion_permitted"])
        self.assertFalse(result["calibrated"])
        self.assertFalse(result["actuation"])
        self.assertEqual(result["timeout_ticks"], [[2000]] * 6)
        g = result["geometry"]
        self.assertAlmostEqual(g["rise_mm"], 52.1973, places=4)
        self.assertAlmostEqual(g["forearm_elevation_deg"], -2.96108, places=4)
        self.assertAlmostEqual(g["tab_radial_change_mm"], -36.81044, places=4)
        self.assertAlmostEqual(result["raw_pm_minus_xout_deg"][5], -0.73146, places=4)

    def test_j6_unobservable_from_xyz(self):
        q = self.samples[0]["q_deg"]
        a = cal.geometry(q)
        b = cal.geometry(q[:5] + [q[5] + 180])
        np.testing.assert_allclose(a["flange_xyz_mm"], b["flange_xyz_mm"], atol=1e-6)
        self.assertLess(a["tab_radial_change_mm"], 0)
        self.assertGreater(b["tab_radial_change_mm"], 0)

    def test_geometry(self):
        for q2, q3 in [(-58, 34), (-30, 62), (-15, 22), (-71, 75)]:
            q = [-15, q2, q3, -5, 40, 70]
            g = cal.geometry(q)
            self.assertAlmostEqual(
                g["rise_mm"], 100 * math.cos(math.radians(q2)), places=6
            )
            self.assertAlmostEqual(g["forearm_elevation_deg"], 90 + q2 - q3, places=6)

    def test_inconsistent_archive(self):
        for what in (
            "phase",
            "reason",
            "state",
            "direction",
            "temperature",
            "span",
            "timeout",
            "revision",
            "time",
            "pm",
        ):
            with self.subTest(case=what):
                raw = deepcopy(self.record)
                row = raw["rows"][10]
                axis = row["axes"][4]
                if what == "phase":
                    raw["info"]["wrist_phase"] = "active"
                elif what == "reason":
                    raw["wrist_result"]["reason"] = "feedback"
                elif what == "state":
                    axis["drive_state"] = 1
                elif what == "direction":
                    axis["sign"] = 1
                elif what == "temperature":
                    axis["motor_c"] = 55
                elif what == "span":
                    axis["q_deg"] += 0.25
                    axis["xout_rad"] -= math.radians(0.25)
                elif what == "timeout":
                    axis["timeout_ticks"] = 0
                elif what == "revision":
                    row["zone_revision"] = "0" * 32
                elif what == "time":
                    row["checked_at"] = raw["rows"][9]["checked_at"]
                elif what == "pm":
                    axis["pm_rad"] += 0.01
                with self.assertRaises(ValueError):
                    cal.analyse(raw)

    def test_active_or_unconfirmed_no_scan(self):
        for key, value in (
            ("wrist_phase", "running"),
            ("estop", False),
            ("bus_error", 1),
        ):
            port = Mock()
            port.port.in_waiting = 0
            port.command.return_value = dict(self.record["info"], **{key: value})
            with self.assertRaises(ValueError):
                cal.capture(port, Mock())
            port.command.assert_called_once_with("info")
        port = Mock()
        port.port.in_waiting = 0
        port.command.side_effect = [
            self.record["info"],
            dict(self.record["wrist_result"], disabled=False),
        ]
        with self.assertRaises(ValueError):
            cal.capture(port, Mock())
        self.assertEqual(port.command.call_count, 2)

    @patch("calibration.time.sleep")
    def test_capture_queries(self, sleep):
        cell = Mock(spec=Workcell)
        cell.config = dict(revision=self.samples[0]["zone_revision"])
        port = Mock()
        port.port.in_waiting = 0
        expected = [
            ("info", self.record["info"]),
            ("wrist-result", self.record["wrist_result"]),
        ]
        header = expected.copy()
        for row in self.samples:
            state = {
                k: v
                for k, v in row.items()
                if k
                not in ("checked_at", "axes", "api", "zone_config_ok", "zone_revision")
            }
            expected.append(("state", state))
            expected.extend(
                (f"axis {i}", axis) for i, axis in enumerate(row["axes"], 1)
            )
        expected += header
        port.command.side_effect = [entry[1] for entry in expected]
        captured = cal.capture(port, cell)
        self.assertEqual(len(captured["rows"]), 41)
        self.assertEqual(
            [cmd.args[0] for cmd in port.command.call_args_list],
            [entry[0] for entry in expected],
        )
        self.assertEqual(sleep.call_count, 40)
