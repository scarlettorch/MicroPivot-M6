"""Exercise the live USB preflight path with recorded read-only responses."""

import json
import unittest
from unittest.mock import call, patch

from fixture_twin import fixture_issues
from live import Live
from m6 import ROOT


class ReadbackTests(unittest.TestCase):
    def setUp(self):
        self.arm = Live("mock")
        self.addCleanup(self.arm.close)
        self.usb = self.enterContext(patch("live.USB")).return_value
        log = json.loads((ROOT / "docs/commission-v9-20261222.json").read_text())["log"]
        self.data = {r["command"]: r["reply"] for r in log}
        self.usb.command.side_effect = self.data.__getitem__

    def test_drive_power_cycle_during_usb_session(self):
        state = self.arm.snapshot()
        self.assertTrue(state["ok"], state)
        self.assertEqual([a["timeout_ticks"] for a in state["axes"]], [2000] * 6)
        self.usb.command.reset_mock()
        self.data["axis 2"] = dict(self.data["axis 2"], timeout_ticks=0)
        fresh = self.arm.snapshot(fixture=True)
        self.assertTrue(fresh["ok"], fresh)
        self.assertEqual(
            self.usb.command.call_args_list,
            [call("info"), *(call(f"axis {i}") for i in range(1, 7)), call("state")],
        )
        issues = fixture_issues(fresh, self.arm.model)
        self.assertTrue(any("J2 TIMEOUT" in msg for msg in issues), issues)
        self.assertTrue(any("50 mm" in msg for msg in issues), issues)

    def test_wrong_axis_or_board_drops_cache(self):
        for cmd, change in [
            ("axis 3", dict(id=1)),
            ("axis 1", dict(id=True)),
            ("info", dict(actuation=True)),
            ("info", dict(bus_error=-1)),
            ("state", dict(fault=True)),
            ("state", dict(actuation=True)),
        ]:
            with self.subTest(cmd=cmd, change=change):
                self.assertTrue(self.arm.snapshot()["ok"])
                with patch.dict(self.data[cmd], change):
                    self.assertFalse(self.arm.snapshot(fixture=True)["ok"])
                self.assertIsNone(self.arm.usb)
                self.assertEqual(self.arm.axes, [])

    def test_delayed_sweep_cannot_replace_fresh_feedback(self):
        self.assertTrue(self.arm.snapshot()["ok"])
        with patch("live.time.monotonic", side_effect=[1, 1.2, 1.25]):
            report = self.arm.snapshot(fixture=True)
        self.assertFalse(report["ok"])
        self.assertIn("过长", report["error"])
        self.assertEqual(self.arm.axes, [])

    def test_disconnect_and_can_errors_are_distinct(self):
        self.usb.command.side_effect = FileNotFoundError(2, "device missing")
        self.assertEqual(self.arm.snapshot(), dict(ok=False, error="usb_missing"))
        self.usb.command.side_effect = [
            self.data["info"],
            dict(ok=False, error="can_read"),
        ]
        self.assertEqual(self.arm.snapshot(), dict(ok=False, error="can_read"))
        self.assertIsNone(self.arm.usb)
