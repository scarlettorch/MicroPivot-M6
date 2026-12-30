"""Exercise the read-only USB boundary with a fake serial transport."""

import unittest
from unittest.mock import call, patch

from live import Live


class TestLiveInterlock(unittest.TestCase):
    def setUp(self):
        self.arm = Live("mock")
        usb = patch("live.USB")
        self.usb = usb.start().return_value
        self.addCleanup(usb.stop)
        self.addCleanup(self.arm.close)
        self.ack = {"ok": True, "source": "can_readonly", "estop": True}
        self.info = dict(self.ack, bitrate=1000000, bus_error=0)

    def test_whitelist_and_confirmation(self):
        for cmd in ("movej 0 0 0 0 0 0", "clear", "reset-estop\n", "tool 50", "estop 0"):
            with self.assertRaises(ValueError):
                self.arm.interlock(cmd)
        self.usb.command.assert_not_called()
        self.usb.command.side_effect = [self.info, self.ack, dict(self.ack, estop=False)]
        self.assertTrue(self.arm.interlock("estop")["estop"])
        self.assertFalse(self.arm.interlock("reset-estop")["estop"])
        self.assertEqual(self.usb.command.call_args_list, [call("info"), call("estop"), call("reset-estop")])

    def test_wrong_source_does_not_receive_commands(self):
        self.usb.command.return_value = dict(self.info, source="loopback")
        self.assertFalse(self.arm.interlock("estop")["ok"])
        self.usb.command.assert_called_once_with("info")
        self.usb.port.close.assert_called_once()

    def test_bad_acknowledgement_or_timeout_closes_without_retry(self):
        for reply in (
            TimeoutError(),
            OSError("disconnected"),
            self.info,
            dict(self.ack, mode="readonly", drive_state=[0] * 6),
            dict(self.ack, source="mujoco"),
            dict(self.ack, estop=1),
            dict(self.ack, estop=False),
            {"ok": False, "error": "readonly"},
            [],
        ):
            with self.subTest(reply=reply):
                self.usb.reset_mock()
                self.usb.command.side_effect = [self.info, reply]
                self.assertEqual(self.arm.interlock("estop"), {"ok": False, "error": "unconfirmed"})
                self.assertEqual(self.usb.command.call_args_list, [call("info"), call("estop")])
                self.usb.port.close.assert_called_once()
                self.assertIsNone(self.arm.usb)

    def test_failed_reset_is_not_replayed_on_reconnect(self):
        self.usb.command.side_effect = [self.info, TimeoutError(), self.info, self.ack]
        self.assertFalse(self.arm.interlock("reset-estop")["ok"])
        self.assertTrue(self.arm.interlock("estop")["estop"])
        self.assertEqual(
            self.usb.command.call_args_list,
            [call("info"), call("reset-estop"), call("info"), call("estop")],
        )

    def test_heartbeat_cannot_reopen_a_lost_session(self):
        self.assertFalse(self.arm.heartbeat()["ok"])
        self.usb.command.assert_not_called()
        info = dict(self.info, heartbeat_ms=750)
        heartbeat = {"ok": True, "source": "can_readonly", "heartbeat_ms": 750}
        self.usb.command.side_effect = [info, dict(self.ack, estop=False), heartbeat, TimeoutError()]
        self.assertFalse(self.arm.interlock("reset-estop")["estop"])
        self.assertEqual(self.arm.heartbeat(), heartbeat)
        self.assertFalse(self.arm.heartbeat()["ok"])
        self.assertFalse(self.arm.heartbeat()["ok"])
        self.assertIsNone(self.arm.usb)
        self.assertEqual(self.usb.command.call_args_list,
                         [call("info"), call("reset-estop"), call("heartbeat"), call("heartbeat")])
