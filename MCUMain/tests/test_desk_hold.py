"""Desktop inputs and dry-only H723 exchanges. No physical device or clicks."""

from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, call, patch

import desk_hold as desk
from approach import STATION, SYNC_STAGE


def frame(ms):
    q = [-87.4, 5.4, 23.0, -1.45, 0.59, -104.1]
    u = ms / 100
    ref = q + (SYNC_STAGE - q) * (u**3 * (10 - 15 * u + 6 * u * u))
    return dict(
        ok=True,
        actuation=False,
        motion_permitted=False,
        observed_disabled_mask=63,
        watchdog_ok_mask=63,
        zone_revision=STATION,
        sample_us=75000 if ms == 0 else 100000 + 1000 * ms,
        stamp_us=100000 + 1000 * ms,
        elapsed_ms=ms,
        duration_ms=100,
        q_deg=q,
        reference_deg=ref.tolist(),
    )


RELEASE = dict(ok=True, actuation=False, motion_permitted=False, dry_active=False)


class DesktopTests(TestCase):
    def test_contact_display(self):
        info = dict(aux_pin="H1.7/PE2", aux_contact="closed", aux_latched=False)
        self.assertEqual(desk.contact_message(info), "")
        self.assertIn("开路", desk.contact_message(dict(info, aux_contact="open")))
        self.assertIn("锁定", desk.contact_message(dict(info, aux_latched=True)))
        self.assertIn("异常", desk.contact_message(dict(info, aux_contact="error")))
        self.assertEqual(desk.input_diagnostics(info), "")
        self.assertIn("尚未", desk.input_diagnostics(dict(info, aux_irq=0)))
        changed = dict(
            info, aux_latched=True, aux_irq=2, irq_high=0, irq_low=2, irq_error=0
        )
        self.assertIn("仍锁定", desk.contact_message(changed))
        self.assertIn("低电平 2 次", desk.input_diagnostics(changed))

    @patch("desk_hold.USB")
    @patch("desk_hold.controller")
    def test_live_gpio_while_can_faulted(self, controller, usb):
        usb.return_value = self.usb
        controller.return_value = dict(
            aux_pin="H1.7/PE2",
            aux_contact="open",
            aux_latched=True,
            aux_generation=20,
            desk_inhibit=False,
            fault=1,
            reason="can_rx_timeout",
            axis=3,
        )
        info, row = desk.stop_sample()
        self.assertIsNone(row)
        self.usb.command.assert_not_called()
        text, issue = desk.stop_state(info, row)
        self.assertIn("开路", text)
        self.assertIn("停止已锁定", text)
        self.assertIn("故障已锁定", text)
        self.assertIn("回包超时（轮询至 J3）", issue)
        self.assertIn("未取得完整六轴反馈", issue)
        self.assertNotIn("已断电", text + issue)
        self.assertIn(
            "发送超时", desk.monitor.problem(dict(info, reason="can_tx_timeout"))
        )
        self.assertNotIn("J0", desk.monitor.problem(dict(info, axis=0)))
        self.assertIn("J3 驱动器报警", desk.monitor.problem(dict(info, reason="drive")))

    def test_lost_feedback_preserves_targets_only(self):
        panel = desk.Panel.__new__(desk.Panel)
        panel.readout, panel.progress, panel.bar = Mock(), Mock(), Mock()
        panel.cells = [(Mock(), Mock(), Mock()) for _ in range(6)]
        panel.clear_feedback("状态未知")
        for measured, ref, target in panel.cells:
            measured.config.assert_called_once_with(text="—")
            ref.config.assert_called_once_with(text="—")
            target.config.assert_not_called()
        panel.bar.config.assert_called_once_with(value=0)
        panel.progress.config.assert_called_once_with(text="等待阶段轨迹")

    @patch("desk_hold.USB")
    @patch("desk_hold.controller")
    def test_explicit_probe_never_acknowledges(self, controller, usb):
        usb.return_value = self.usb
        info = dict(
            drive_probe=True,
            fault=1,
            reason="can_rx_timeout",
            axis=3,
            aux_latched=True,
            aux_generation=20,
            desk_inhibit=True,
        )
        row = dict(
            ok=True,
            actuation=False,
            motion_permitted=False,
            fault=1,
            sample_us=70000,
            observed_disabled_mask=63,
            timeout_ticks=[0] * 6,
        )
        for change in (dict(drive_probe=False), dict(fault=0), dict(reason="drive")):
            controller.return_value = dict(info, **change)
            with self.assertRaises(RuntimeError):
                desk.operate("probe", None, None)
        self.usb.command.assert_not_called()
        controller.return_value = info
        self.usb.command.return_value = row
        self.assertIn("均为 0", desk.operate("probe", None, None))
        self.usb.command.assert_called_once_with("probe-drives")
        for change in (
            dict(ok=False, error="can_tx_timeout"),
            dict(fault=0),
            dict(actuation=True),
            dict(observed_disabled_mask=31),
            dict(timeout_ticks=[0] * 5),
        ):
            self.usb.command.return_value = dict(row, **change)
            with self.assertRaises(RuntimeError):
                desk.operate("probe", None, None)
        self.usb.command.return_value = row
        controller.side_effect = [info, dict(info, aux_generation=21)]
        with self.assertRaisesRegex(RuntimeError, "有变化"):
            desk.operate("probe", None, None)
        self.assertTrue(
            all(c == call("probe-drives") for c in self.usb.command.call_args_list)
        )

    def test_contact_after_release_never_clears_itself(self):
        info = dict(
            aux_pin="H1.7/PE2",
            aux_contact="closed",
            aux_latched=True,
            aux_generation=20,
            desk_inhibit=False,
            fault=0,
        )
        text, issue = desk.stop_state(info, frame(0))
        self.assertIn("停止已锁定", text)
        self.assertIn("仍锁定", issue)
        self.assertTrue(desk.stop_state(dict(info, aux_latched=False), None)[1])
        self.assertTrue(
            desk.stop_state(
                dict(info, aux_latched=False), dict(frame(0), watchdog_ok_mask=0)
            )[1]
        )
        self.assertFalse(desk.stop_state(dict(info, aux_latched=False), frame(0))[1])

    def setUp(self):
        self.usb = Mock()
        self.hold = Mock()
        self.hold.check.return_value = True
        self.frames = []
        self.enterContext(patch("desk_hold.time.sleep"))

    def test_invalid_frame(self):
        row = frame(50)
        for update in (
            dict(zone_revision="old"),
            dict(observed_disabled_mask=31),
            dict(watchdog_ok_mask=0),
            dict(actuation=True),
            dict(motion_permitted=True),
            dict(reference_deg=[0] * 6),
            dict(stamp_us=100000),
            dict(elapsed_ms=49),
            dict(q_deg=[float("nan")] * 6),
            dict(duration_ms=99),
            dict(sample_us=250000, stamp_us=250000, elapsed_ms=100),
        ):
            with self.subTest(update=update), self.assertRaises(RuntimeError):
                desk.check_frame(dict(row, **update), frame(0), frame(0))

    @patch("desk_hold.ready")
    def test_complete(self, ready):
        self.usb.command.side_effect = [frame(0), frame(50), frame(100), RELEASE]
        result = desk.rehearse(self.usb, self.hold, self.frames.append)
        self.assertIn("预演完成", result)
        self.assertEqual([r["elapsed_ms"] for r in self.frames], [0, 50, 100])
        self.assertEqual(
            self.usb.command.call_args_list,
            [
                call("dry-home"),
                call("dry-next 100000"),
                call("dry-next 150000"),
                call("dry-release"),
            ],
        )

    @patch("desk_hold.ready")
    def test_release_during_calculation(self, ready):
        self.hold.check.side_effect = [True, True, False]
        self.hold.reason = "失焦"
        self.usb.command.side_effect = [frame(0), RELEASE]
        self.assertIn("失焦", desk.rehearse(self.usb, self.hold, self.frames.append))
        self.assertEqual(
            self.usb.command.call_args_list, [call("dry-home"), call("dry-release")]
        )
        self.assertEqual(self.frames, [])

    @patch("desk_hold.ready")
    def test_bad_response_is_not_retried(self, ready):
        self.usb.command.side_effect = [
            frame(0),
            dict(ok=False, error="dry_timeout"),
            RELEASE,
        ]
        with self.assertRaisesRegex(RuntimeError, "未及时"):
            desk.rehearse(self.usb, self.hold, self.frames.append)
        self.assertEqual(
            self.usb.command.call_args_list,
            [call("dry-home"), call("dry-next 100000"), call("dry-release")],
        )

    @patch("desk_hold.USB")
    def test_software_stop_not_blocked_by_checks(self, usb):
        usb.return_value = self.usb
        self.usb.command.return_value = dict(
            ok=True, desk_inhibit=True, dry_active=False
        )
        self.assertIn("已锁定", desk.operate("stop", None, None))
        self.usb.command.assert_called_once_with("desk-stop")
        self.usb.port.close.assert_called_once()

    @patch("desk_hold.monitor.info_for")
    def test_reject_other_profiles_or_latched_stop(self, info):
        base = dict(
            state="monitor",
            fault=0,
            local_job=False,
            dry_gap_ms=150,
            desk_inhibit=False,
        )
        for update in (
            dict(local_job=True),
            dict(dry_gap_ms=None),
            dict(state="running"),
            dict(fault=1),
            dict(desk_inhibit=True),
        ):
            info.return_value = dict(base, **update)
            with self.assertRaises(RuntimeError):
                desk.ready(self.usb)
        self.usb.command.assert_not_called()

    def test_cancellation_cannot_be_renewed(self):
        for case in ("mouse_up", "out", "focus", "close", "expired"):
            with self.subTest(case=case):
                panel = desk.Panel.__new__(desk.Panel)
                panel.root = Mock()
                panel.button = Mock()
                panel.mouse = Mock()
                panel.status = Mock()
                panel.job = panel.down = panel.hold = None
                panel.closing = False
                panel.enabled = True
                panel.press(SimpleNamespace(send_event=True))
                self.assertIsNone(panel.down)
                panel.press(SimpleNamespace(send_event=False))
                self.assertIsNotNone(panel.down)
                panel.job = Mock()
                panel.job.done.return_value = False
                panel.updates = desk.queue.SimpleQueue()
                panel.hold = desk.Hold()
                panel.hold.fresh = 0 if case == "expired" else desk.clock()
                panel.root.winfo_pointerxy.return_value = (5, 5)
                panel.mouse.down.return_value = case != "mouse_up"
                panel.root.focus_get.return_value = (
                    None if case == "focus" else panel.button
                )
                panel.root.winfo_containing.return_value = (
                    None if case == "out" else panel.button
                )
                if case == "close":
                    panel.close()
                panel.tick()
                self.assertIsNone(panel.down)
                self.assertFalse(panel.hold.check(refresh=True))
