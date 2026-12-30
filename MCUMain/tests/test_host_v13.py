"""Replay the r12 serial sample and exercise negative cases without any serial device."""

from copy import deepcopy
import json
from pathlib import Path
import runpy
from unittest import TestCase
from unittest.mock import Mock

from commission import check_pose
from verify_arm import _fk


SAMPLE = Path(__file__).resolve().parents[2] / "protocol/examples/usb-v13-check.py"
host = runpy.run_path(str(SAMPLE))


class HostV13Test(TestCase):
    def setUp(self):
        self.record = json.loads(SAMPLE.with_suffix(".json").read_text())

    def test_exchange(self):
        result = host["replay"](self.record)
        self.assertEqual(result["mode"], "offline_replay")
        self.assertTrue(result["usb_check_ok"])
        self.assertFalse(result["motion_permitted"])
        self.assertEqual(result["reason"], "response_unresolved")
        self.assertEqual(len(result["exchanges"]), 15)
        for entry in result["exchanges"]:
            r = entry["reply"]
            if "solutions_deg" in r:
                for q in r["solutions_deg"]:
                    check_pose(_fk(q), result["goal"], 0.011)
            if "end_deg" in r:
                check_pose(_fk(r["end_deg"]), result["goal"], 0.011)
            if "q_deg" in r and isinstance(r["q_deg"], list):
                check_pose(_fk(r["q_deg"]), r["tcp"])

    def test_mismatch(self):
        for idx, key, value in [
            (0, "wrist_phase", "active"),
            (1, "disabled", False),
            (1, "reason", "feedback"),
            (2, "drive_state", [1] * 6),
            (3, "id", 3),
            (8, "timeout_ticks", 0),
            (9, "tool_um", 500),
            (10, "solutions_deg", []),
            (11, "actuation", True),
            (11, "end_tcp", [0] * 6),
            (12, "q_deg", [0] * 6),
            (14, "phase", "done"),
        ]:
            r = deepcopy(self.record)
            r["exchanges"][idx]["reply"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                host["replay"](r)
        self.record["exchanges"][1]["request"] = "m6 reset-estop\r"
        with self.assertRaises(ValueError):
            host["replay"](self.record)

    def test_no_write_commands(self):
        serial = Mock()
        for bad in (
            "movej 0 0 0 0 0 0",
            "reset-estop",
            "wrist-prepare jog",
            "axis 6\rtool 2",
            "tool 1",
            "set-timeout-100ms",
            "plan-line 0 0 nan 0 0 0",
            "axis 7",
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                host["transact"](serial, bad)
        serial.write.assert_not_called()

    def test_framing(self):
        serial = Mock()
        serial.in_waiting = 0
        serial.write.side_effect = len
        serial.read_until.side_effect = [b"\n", b"\r\n", b'{"ok":true}\r\n']
        self.assertEqual(host["transact"](serial, "state"), {"ok": True})
        serial.write.assert_called_once_with(b"m6 state\r")
        for malformed in (b"{}", b'{"a":0,"a":1}\n', b'{"x":NaN}\n'):
            serial.read_until.side_effect = [malformed]
            with self.assertRaises(ValueError):
                host["transact"](serial, "info")
