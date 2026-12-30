"""Exercise the bounded capture with recorded USB replies, without a device."""

import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from feedback_watch import DiagnosticReads, WINDOWS, capture
from m6 import ROOT


class FeedbackWatchTest(unittest.TestCase):
    def setUp(self):
        self.out = Path(self.enterContext(tempfile.TemporaryDirectory())) / "capture.json"
        self.usb = Mock()
        self.usb.port.in_waiting = 0
        self.events = []
        for i in range(WINDOWS):
            events = json.loads((ROOT / "docs/wrist-v13-bench-20261222.json").read_text())["log"]
            for event in events:
                if event["command"] == "info":
                    event["reply"]["bench_feedback_detail"] = True
            self.events.append(events)
        self.commands = []

        def answer(cmd):
            self.commands.append(cmd)
            window = self.events[0]
            event = window.pop(0)
            if not window:
                self.events.pop(0)
            self.assertEqual(cmd, event["command"])
            return event["reply"]

        self.usb.command.side_effect = answer

    def run_capture(self):
        r = capture(self.usb, self.out)
        self.assertFalse(r["actuation"] or r["motion_permitted"])
        self.assertEqual(json.loads(self.out.read_text()), r)
        self.assertLessEqual(set(self.commands), {"info", "timeout-status", "state", "bench-cycle19",
                                                   *(f"axis {i}" for i in range(1, 7))})
        return r

    def test_full_capture(self):
        result = self.run_capture()
        self.assertTrue(result["ok"], result.get("error"))
        self.assertEqual(result["cycles"], 120 * WINDOWS)
        self.assertEqual(self.events, [])

    def test_first_error_ends_capture(self):
        bad = dict(ok=False, error="feedback", id=1, cycle=118, rc=-5, actuation=False,
                   source="can_readonly", step=1, reg="XOUT", reason="q_delta_deg", value=-0.2,
                   limit=0.15, elapsed_us=480, q0_rad=0, pm0_rad=0)
        next(e for e in self.events[1] if e["command"] == "bench-cycle19")["reply"] = bad
        r = self.run_capture()
        self.assertFalse(r["ok"])
        self.assertEqual(r["completed"], 1)
        self.assertEqual(self.commands[-1], "bench-cycle19")
        self.assertEqual(r["windows"][-1]["log"][-1]["reply"], bad)
        self.assertEqual(r["feedback"]["reason"], "q_delta_deg")

    def test_config_change_stops_before_timing(self):
        self.events[0][0]["reply"].pop("bench_feedback_detail")
        self.assertFalse(self.run_capture()["ok"])
        self.assertEqual(self.commands, ["info"])

    def test_no_writes(self):
        for cmd in ("set-timeout-100ms", "wrist-hold", "reset-estop"):
            with self.assertRaises(ValueError):
                DiagnosticReads(self.usb).command(cmd)
        self.assertEqual(self.commands, [])

    def test_drift_across_windows(self):
        for entry in self.events[1]:
            if entry["command"] == "axis 1":
                entry["reply"]["pm_rad"] += math.radians(0.2)
        r = self.run_capture()
        self.assertFalse(r["ok"])
        self.assertIn("J1", r["error"])
        self.assertEqual(r["completed"], 1)

    def test_deadline(self):
        with patch("feedback_watch.time.monotonic", side_effect=[0, 25]):
            self.assertFalse(self.run_capture()["ok"])
        self.assertEqual(self.commands, [])
