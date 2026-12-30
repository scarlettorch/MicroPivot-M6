"""Replay the v12 USB traces. No live port access."""

import json
import unittest
from unittest.mock import Mock

from drive_timeout import inspect_or_apply
from m6 import ROOT


class DriveTimeoutTests(unittest.TestCase):
    def trace(self, kind="timeout"):
        fixture = ROOT / f"docs/commission-v12-{kind}-20261222.json"
        return json.loads(fixture.read_text())["log"]

    def interface(self, events):
        usb = Mock()
        usb.port.in_waiting = 0

        def reply(cmd):
            event = events.pop(0)
            self.assertEqual(cmd, event["command"])
            return event["reply"]

        usb.command.side_effect = reply
        return usb

    def test_verified_write(self):
        events = self.trace()
        report = dict(log=[])
        inspect_or_apply(self.interface(events), report, apply=True)
        self.assertFalse(events)
        self.assertEqual(report["before"], [0] * 6)
        self.assertEqual(report["after"], [2000] * 6)
        self.assertTrue(report["verified_100ms"])
        self.assertEqual(sum(e["command"] == "set-timeout-100ms" for e in report["log"]), 1)

    def test_default_read_only_and_already_set(self):
        for apply in (False, True):
            events = self.trace("bench")
            report = dict(log=[])
            inspect_or_apply(self.interface(events), report, apply=apply, bench=True)
            self.assertFalse(events)
            self.assertTrue(report["bench"]["status_only_proxy"])
            self.assertEqual(report["bench"]["overruns"], 0)
        first = self.trace()[:9]
        report = dict(log=[])
        inspect_or_apply(self.interface(first + first), report)
        self.assertFalse(report["verified_100ms"])

    def test_failed_guard_never_sets(self):
        for i, change in (
            (0, {"firmware": "other"}),
            (0, {"actuation": True}),
            (0, {"estop": False}),
            (1, {"conflict_mask": 1}),
            (2, {"drive_state": 1}),
            (3, {"timeout_ticks": 500}),
            (6, {"motor_c": 60}),
            (8, {"estop": False}),
        ):
            with self.subTest(change=change):
                events = self.trace()
                events[i]["reply"].update(change)
                report = dict(log=[])
                with self.assertRaises(ValueError):
                    inspect_or_apply(self.interface(events), report, apply=True)
                self.assertNotIn("set-timeout-100ms", [e["command"] for e in report["log"]])

    def test_bad_ack_and_lost_setting_never_repeat(self):
        for i, change in (
            (9, {"ok": False}), (9, {"saved": True}), (9, {"operation": "check"}),
            (11, {"timeout_ticks": [0] * 6}), (16, {"timeout_ticks": 0}),
        ):
            with self.subTest(change=change):
                events = self.trace()
                events[i]["reply"].update(change)
                report = dict(log=[])
                with self.assertRaises(ValueError):
                    inspect_or_apply(self.interface(events), report, apply=True)
                self.assertEqual([e["command"] for e in report["log"]].count("set-timeout-100ms"), 1)
