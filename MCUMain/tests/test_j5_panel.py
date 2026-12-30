"""No GUI actions or device access. Validate the on-site input gate."""

import unittest
from unittest.mock import Mock, call, patch
from j5_panel import HeldUSB, Hold, Panel, start_preview
from tools.encoder_review import progress_detail


class PanelTests(unittest.TestCase):
    @patch("j5_panel.entry_limits_match", return_value=True)
    @patch("j5_panel.jog.inspect")
    def test_preview_no_start_or_implicit_resume(self, inspect, limits):
        expected = dict(revision="station", q_deg=[0, 0, 0, 5.21, 14.26, 0])
        axes = [dict(q_deg=q, speed_rad_s=0) for q in expected["q_deg"]]
        info = dict(phase="idle", zone_revision="station")
        inspect.return_value = dict(info=info, axes=axes)
        axes[4]["q_deg"] = 22.23
        ready, text = start_preview(self.usb, expected)
        self.assertFalse(ready)
        self.assertIn("+7.97°", text)
        axes[4]["q_deg"] = 14.26
        self.assertTrue(start_preview(self.usb, expected)[0])
        axes[3]["q_deg"] = expected["q_deg"][3] = 2.27
        axes[4]["q_deg"] = expected["q_deg"][4] = -8.82
        self.assertFalse(start_preview(self.usb, expected)[0])
        info.update(park_j4_deg=2.27, park_j5_deg=-8.82)
        self.assertTrue(start_preview(self.usb, expected)[0])
        axes[2]["speed_rad_s"] = 0.06
        self.assertFalse(start_preview(self.usb, expected)[0])
        info.update(phase="fault", reason="target")
        self.assertFalse(start_preview(self.usb, expected)[0])
        panel = Panel.__new__(Panel)
        panel.start_ok = False
        panel.press(Mock(send_event=False))
        self.usb.command.assert_not_called()

    def test_signed_progress_detail(self):
        w = dict(
            signed=True,
            confirm=True,
            motor=0.18691,
            output=0.03832,
            longer=0.25748,
            longer_motor=0.51477,
            span=0.05525,
            motor_span=0.18691,
        )
        self.assertIn("0.05525°", progress_detail(w))
        self.assertEqual(progress_detail(dict(w, confirm_ms=1024)), "")
        last = dict(w, confirm_ms=1024, longer=0.05482, longer_motor=0.46169)
        self.assertIn("0.06000°", progress_detail(last))
        self.assertEqual(progress_detail(dict(last, minimum=0.01)), "")
        self.assertIn(
            "0.01000°", progress_detail(dict(last, minimum=0.01, longer=0.009))
        )
        self.assertIn(
            "1024 毫秒", progress_detail(dict(w, confirm_ms=1024, longer=0.02))
        )
        self.assertIn("768 毫秒", progress_detail(dict(w, longer=0.032)))
        self.assertIn("电机侧", progress_detail(dict(w, motor=0.01, motor_span=0.012)))
        self.assertIn("边界", progress_detail(dict(w, span=0.06)))
        self.assertEqual(progress_detail(dict(w, signed=False)), "")
        self.assertEqual(progress_detail(dict(w, span=0.14, output=-0.0087)), "")

    def setUp(self):
        self.usb = Mock()
        self.notify = Mock()
        self.down = True
        self.gate = HeldUSB(self.usb, lambda: self.down, self.notify)
        self.usb.command.return_value = dict(ok=True, phase="ready")

    @patch("j5_panel.clock")
    def test_refresh_timeout_is_latched_before_any_motion(self, clock):
        hold = Hold()
        hold.fresh = 5
        gate = HeldUSB(self.usb, hold.check, self.notify)
        clock.return_value = 5.01
        self.assertTrue(hold.check(refresh=True))
        clock.return_value = 5.06
        with self.assertRaisesRegex(RuntimeError, "未启动"):
            gate.command("info")
        self.assertFalse(hold.check(refresh=True))
        hold.cancel("鼠标移出了按钮")
        self.assertIn("刷新超时", hold.reason)
        self.usb.command.assert_not_called()

    @patch("j5_panel.clock")
    def test_release_during_checks_cannot_rearm(self, clock):
        clock.return_value = 10
        panel = Panel.__new__(Panel)
        panel.running, panel.down = True, 9
        panel.hold = Hold()
        panel.hold.fresh = 10
        gate = HeldUSB(self.usb, panel.hold.check, self.notify)
        gate.command("info")
        panel.release("鼠标左键已松开")
        panel.release("按钮失去焦点")
        self.assertEqual(panel.hold.reason, "鼠标左键已松开")
        self.assertFalse(panel.hold.check(refresh=True))
        with self.assertRaisesRegex(RuntimeError, "未启动"):
            gate.command("profile 5 + 6")
        self.usb.command.assert_called_once_with("info")

    @patch("j5_panel.clock")
    def test_timeout_while_running_stops_once(self, clock):
        hold = Hold()
        clock.return_value = hold.fresh = 1
        gate = HeldUSB(self.usb, hold.check, self.notify)
        gate.command("profile 5 + 6")
        self.usb.command.return_value = dict(ok=True, phase="run")
        gate.command("pulse 1 1")
        self.usb.command.return_value = dict(ok=True, phase="stopping")
        clock.return_value = 1.06
        self.assertFalse(hold.check(refresh=True))
        gate.command("pulse 1 2")
        self.assertEqual(
            self.usb.command.call_args_list,
            [call("profile 5 + 6"), call("pulse 1 1"), call("estop")],
        )

    def test_no_other_requests_or_unprepared_pulse(self):
        for line in (
            "profile 5 + 1",
            "profile 3 + 6",
            "ack-fault",
            "pulse 1 1",
            "set-timeout-100ms",
        ):
            with self.assertRaises(RuntimeError):
                self.gate.command(line)
        self.down = False
        with self.assertRaises(RuntimeError):
            self.gate.command("profile 5 + 6")
        self.usb.command.assert_not_called()

    def test_release_before_first_pulse(self):
        self.gate.command("profile 5 + 6")
        self.down = False
        self.usb.command.return_value = dict(ok=True, phase="idle")
        self.gate.command("pulse 1 1")
        self.assertEqual(
            self.usb.command.call_args_list, [call("profile 5 + 6"), call("estop")]
        )
        self.down = True
        with self.assertRaises(RuntimeError):
            self.gate.command("pulse 1 2")

    @patch("j5_panel.time.sleep")
    def test_no_renewal_after_release(self, sleep):
        self.gate.command("profile 5 + 6")
        self.usb.command.side_effect = [
            dict(ok=True, phase="run"),
            dict(ok=True, phase="run", cancelled=True),
            dict(ok=True, phase="stopping"),
            dict(ok=True, phase="fault", disabled=True),
        ]
        self.gate.command("pulse 1 1")
        self.down = False
        self.assertEqual(self.gate.command("pulse 1 2")["phase"], "stopping")
        self.assertTrue(self.gate.command("result")["disabled"])
        self.assertEqual(
            self.usb.command.call_args_list,
            [
                call("profile 5 + 6"),
                call("pulse 1 1"),
                call("estop"),
                call("result"),
                call("result"),
            ],
        )

    def test_success_is_one_shot(self):
        self.gate.command("profile 5 + 6")
        self.usb.command.return_value = dict(ok=True, phase="done", disabled=True)
        self.gate.command("pulse 1 1")
        self.down = False
        self.gate.command("trace 2144")
        self.down = True
        with self.assertRaises(RuntimeError):
            self.gate.command("profile 5 + 6")
