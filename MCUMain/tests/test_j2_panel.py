"""In-memory J2 panel tests, without a GUI, serial device or background timer."""

import io
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import j2_panel as panel

ACK = dict(ok=True, source="j2_fixture")
INFO = dict(ACK, phase="locked", actuation=True, api=1, bus_error=0)
READY = dict(ACK, phase="ready", token=123, q_deg=[0] * 6, tcp=[0, 0, 427, 0, 0, 0])
STOPPING = dict(ACK, phase="stopping", disabled=False, seq=0)
DONE = dict(ACK, phase="done", disabled=True, seq=0, reason="complete")
CHECKS = [True] * len(panel.CHECKS)


class Fake:
    def __init__(self, configured=True):
        self.now = 0.0
        self.commands = []
        self.closed = False
        self.response = None
        self.twin = MagicMock(spec=["unchanged", "verify"])
        self.twin.unchanged.return_value = True
        self.twin.verify.return_value = "孪生已复核工装路径"
        self.session = panel.Session(self, lambda: self.now, twin=self.twin if configured else None)

    def send(self, command):
        if self.closed:
            raise AssertionError("write after close")
        self.commands.append(command)

    def receive(self):
        if self.closed:
            raise AssertionError("read after close")
        response, self.response = self.response, None
        if isinstance(response, Exception):
            raise response
        return response

    def close(self):
        if self.closed:
            raise AssertionError("closed twice")
        self.closed = True

    def tick(self, data=None, seconds=0):
        self.response = data
        self.now += seconds
        self.session.tick()

    def ready(self, data=READY):
        self.tick(INFO)
        self.session.prepare(CHECKS, "J2")
        self.tick(data, 0.2)

    def delay_checks(self, *delays):
        times = iter(delays)

        def slow_check():
            self.now += next(times)
            return True

        self.twin.unchanged.side_effect = slow_check


class TestSession(unittest.TestCase):
    def test_twin_required_before_prepare(self):
        for issue in (None, False, 1, ValueError("expired"), OSError("read")):
            with self.subTest(issue=issue):
                port = Fake(configured=issue is not None)
                port.twin.unchanged.side_effect = [issue]
                port.tick(INFO)
                port.session.prepare(CHECKS, "J2")
                port.session.press()
                self.assertEqual(port.commands, ["info"])
                self.assertIn("孪生", port.session.message)
                self.assertTrue(port.closed)

    def test_twin_verifies_measured_pose_before_token(self):
        port = Fake()
        port.ready()
        port.twin.verify.assert_called_once_with(READY["q_deg"], READY["tcp"])
        self.assertIn(port.twin.verify.return_value, port.session.pose)
        for issue in (None, "", True, ValueError("outside"), OSError("read")):
            with self.subTest(issue=issue):
                port = Fake()
                port.twin.verify.side_effect = [issue]
                port.ready()
                port.session.press()
                self.assertIsNone(port.session.token)
                self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_slow_twin_verification_cannot_extend_ready_window(self):
        port = Fake()

        def slow_verify(q, tcp):
            port.now += 10.0
            return "复核完成"

        port.twin.verify.side_effect = slow_verify
        port.ready()
        self.assertIsNone(port.session.token)
        self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_twin_rechecked_before_press_and_every_hold(self):
        for stage in ("press", "first_hold", "next_hold"):
            for failure in (False, OSError("missing"), ValueError("invalid")):
                with self.subTest(stage=stage, failure=failure):
                    port = Fake()
                    port.ready()
                    port.twin.unchanged.assert_called_once_with()
                    count = {"press": 0, "first_hold": 1, "next_hold": 2}[stage]
                    port.twin.unchanged.side_effect = [True] * count + [failure]
                    port.session.press()
                    expected = ["info", "prepare"]
                    if stage == "next_hold":
                        port.tick(dict(ACK, phase="active", seq=1), panel.PERIOD)
                        expected.append("hold 123 1")
                    port.session.press()
                    self.assertEqual(port.commands, expected + ["estop"])
                    self.assertIsNone(port.session.token)
                    self.assertIn("孪生", port.session.message)

    def test_slow_twin_check_cannot_authorize_late_first_hold(self):
        for start, delays in (
            (9.99, [0.011]),
            (9.99, [0.001, 0.010]),
            (0.2, [panel.MAX_GAP]),
            (0.2, [0.012, 0.024]),
        ):
            with self.subTest(start=start, delays=delays):
                port = Fake()
                port.ready()
                port.now = start
                port.delay_checks(*delays)
                port.session.press()
                self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_slow_recheck_respects_gap_and_run_deadlines(self):
        for deadline in ("gap", "run"):
            with self.subTest(deadline=deadline):
                port = Fake()
                port.ready()
                port.session.press()
                if deadline == "run":
                    port.session.run_until = port.now + 0.025
                port.delay_checks(0.016 if deadline == "gap" else 0.007)
                port.tick(dict(ACK, phase="active", seq=1), panel.PERIOD)
                self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "estop"])

    def test_hold_timer_restarts_at_actual_send_after_file_read(self):
        port = Fake()
        port.ready()
        port.session.press()
        port.delay_checks(0.010)
        port.tick(dict(ACK, phase="active", seq=1), panel.PERIOD)
        self.assertEqual(port.commands[-1], "hold 123 2")
        self.assertEqual(port.session.last_hold, port.now)
        port.tick(dict(ACK, phase="active", seq=2), 0.012)
        self.assertEqual(port.commands[-1], "hold 123 2")

    def test_reject_unrelated_or_busy_firmware(self):
        for bad in (
            dict(source="can_readonly"),
            dict(source="loopback"),
            dict(actuation=1),
            dict(api=True),
            dict(bus_error=False),
            dict(api=2),
            dict(phase="ready"),
            dict(phase="active"),
            dict(bus_error=-1),
            dict(ok=1),
            dict(ok=False),
        ):
            with self.subTest(bad=bad):
                port = Fake()
                port.tick(dict(INFO, **bad))
                port.session.prepare(CHECKS, "J2")
                port.session.press()
                port.session.cancel()
                port.session.close()
                self.assertTrue(port.closed)
                self.assertEqual(port.commands, ["info"])

    def test_no_reconnect(self):
        port = Fake()
        port.tick(seconds=1.1)
        port.tick(INFO)
        self.assertTrue(port.closed)
        self.assertEqual(port.commands, ["info"])

    def test_all_checks_and_fresh_press_required(self):
        port = Fake()
        session = port.session
        port.tick(INFO)
        session.prepare(CHECKS, "j2")
        session.prepare([], "J2")
        for i in range(len(CHECKS)):
            checks = CHECKS.copy()
            checks[i] = False
            session.prepare(checks, "J2")
        session.press()
        self.assertEqual(port.commands, ["info"])
        session.prepare(CHECKS, "J2")
        session.press()
        port.tick(READY)
        port.tick(seconds=1)
        self.assertEqual(port.commands, ["info", "prepare"])
        session.press()
        session.press()
        port.tick(dict(ACK, phase="starting", seq=1), 0.005)
        port.tick(seconds=0.008)
        self.assertEqual(port.commands, ["info", "prepare", "hold 123 1"])
        port.tick(seconds=0.008)
        self.assertEqual(port.commands[-1], "hold 123 2")

    def test_invalid_permit_or_pose(self):
        for bad in (
            dict(token=0),
            dict(token=-1),
            dict(token=2**32),
            dict(token=True),
            dict(token=2.0),
            dict(phase="locked"),
            dict(q_deg=[0]),
            dict(q_deg=[True] * 6),
            dict(q_deg=list(panel.CONTACT)),
            dict(tcp=[float("nan")] * 6),
            dict(tcp=[0, 0, 49.999, 0, 0, 0]),
            dict(ok=False),
        ):
            with self.subTest(bad=bad):
                port = Fake()
                port.ready(dict(READY, **bad))
                port.session.press()
                self.assertEqual(port.commands, ["info", "prepare", "estop"])
                port.twin.verify.assert_not_called()

    def test_expiry_before_or_at_click(self):
        for tick in (True, False):
            port = Fake()
            port.ready()
            port.now = 10
            if tick:
                port.tick()
            port.session.press()
            self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_release_outruns_ack_and_cannot_restart(self):
        port = Fake()
        port.ready()
        port.session.press()
        port.session.cancel()
        port.session.cancel()
        port.tick(dict(ACK, phase="starting", seq=1))
        port.session.press()
        self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "estop"])
        port.tick(STOPPING)
        port.tick(STOPPING)
        port.tick(seconds=0.021)
        port.tick(dict(DONE, phase="fault", reason="cancelled"))
        port.session.press()
        port.session.prepare(CHECKS, "J2")
        self.assertTrue(port.closed)
        self.assertEqual(port.commands[-3:], ["estop", "result", "result"])
        self.assertIn("J2 已确认失能，其他轴需现场核实", port.session.message)

    def test_cancel_during_prepare(self):
        port = Fake()
        port.tick(INFO)
        port.session.prepare(CHECKS, "J2")
        port.session.cancel()
        port.tick(READY)
        port.session.press()
        port.tick(dict(STOPPING, phase="locked"))
        port.tick(dict(STOPPING, phase="locked"))
        self.assertTrue(port.closed)
        self.assertEqual(port.commands, ["info", "prepare", "estop", "result"])

    def test_close_once_during_hold(self):
        port = Fake()
        port.ready()
        port.session.press()
        port.session.close()
        port.session.close()
        self.assertTrue(port.closed)
        self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "estop"])

    def test_wrong_sequence_or_missing_heartbeat_cancels_without_retry(self):
        for bad in (
            None,
            OSError("USB"),
            ValueError("malformed"),
            dict(ACK, phase="active", seq=True),
            dict(ACK, phase="active", seq=2),
            dict(ACK, phase="ready", seq=1),
            dict(ACK, phase="active", ok=False, seq=1),
            dict(ACK, phase="stopping", seq=1),
        ):
            with self.subTest(bad=bad):
                port = Fake()
                port.ready()
                port.session.press()
                port.tick(bad, 0.04 if bad is None else 0.003)
                port.tick(seconds=0.51)
                port.tick(INFO)
                self.assertTrue(port.closed)
                self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "estop"])
                self.assertIn(panel.UNCONFIRMED, port.session.message)

    def test_stalled_ui_never_catches_up(self):
        port = Fake()
        port.ready()
        port.session.press()
        port.tick(dict(ACK, phase="active", seq=1))
        port.tick(seconds=0.05)
        port.tick(seconds=0.05)
        self.assertEqual(port.commands[-2:], ["hold 123 1", "estop"])

    def test_unbounded_stream_impossible(self):
        port = Fake()
        port.ready()
        port.session.press()
        for seq in range(1, 80):
            port.tick(dict(ACK, phase="active", seq=seq), 0.021)
        self.assertEqual(port.commands[-1], "estop")
        self.assertEqual(port.commands.count("estop"), 1)
        self.assertLess(len(port.commands), 56)

    def test_terminal_hold_and_unconfirmed_disable(self):
        for phase in ("done", "fault"):
            for disabled in (True, False, 1):
                port = Fake()
                port.ready()
                port.session.press()
                port.tick(dict(ACK, phase=phase, seq=1))
                port.tick(dict(DONE, phase=phase, disabled=disabled))
                self.assertTrue(port.closed)
                self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "result"])
                self.assertEqual(panel.UNCONFIRMED in port.session.message, disabled is not True)
                self.assertEqual("J2 已确认失能" in port.session.message, disabled is True)


class TestUsb(unittest.TestCase):
    def setUp(self):
        self.usb = panel.USB.__new__(panel.USB)
        self.usb.fd = -1
        self.usb.buffer = bytearray()

    def test_wire_format(self):
        with patch("j2_panel.os.write", return_value=len(b"m6 hold 123 1\r")) as write:
            self.usb.send("hold 123 1")
            write.assert_called_once_with(-1, b"m6 hold 123 1\r")

    def test_short_write_fails(self):
        with patch("j2_panel.os.write", return_value=1) as write:
            with self.assertRaises(OSError):
                self.usb.send("estop")
            write.assert_called_once()

    def test_chunks_and_malformed_json(self):
        with patch(
            "j2_panel.os.read",
            side_effect=[
                b'\r\n{"ok":',
                BlockingIOError(),
                b'true}\r\n{"ok":false}\r\n',
                b'{"ok":false,"ok":true}\n',
                b"null\n",
                b"",
            ],
        ):
            self.assertIsNone(self.usb.receive())
            self.assertIsNone(self.usb.receive())
            self.assertEqual(self.usb.receive(), {"ok": True})
            self.assertEqual(self.usb.receive(), {"ok": False})
            with self.assertRaises(ValueError):
                self.usb.receive()
            with self.assertRaises(ValueError):
                self.usb.receive()
            with self.assertRaises(OSError):
                self.usb.receive()


class TestPanelEvents(unittest.TestCase):
    def make_panel(self, port):
        # Run the first tick, then dispatch queued events and idle callbacks
        # explicitly. No GUI, timer, device or real mouse is used.
        tk, root = MagicMock(), MagicMock()
        tk.EventType.Visibility = "15"
        root.bind = root.protocol = MagicMock()
        hold = tk.Label.return_value
        root.winfo_containing.return_value = hold
        with patch.dict("sys.modules", {"tkinter": tk}):
            panel.panel(root, port.session, "fake")
        callbacks = dict(call.args for call in root.bind.call_args_list + hold.bind.call_args_list)
        return root, hold, callbacks

    def test_premature_press_must_be_released_before_a_new_press(self):
        for queued in (True, False):
            with self.subTest(queued=queued):
                port = Fake()
                port.tick(INFO)
                port.session.prepare(CHECKS, "J2")
                root, hold, callbacks = self.make_panel(port)
                press, release = callbacks["<ButtonPress-1>"], callbacks["<ButtonRelease-1>"]
                event = SimpleNamespace(send_event=False, state=0)
                if not queued:
                    press(event)  # Press arrived during preflight.
                port.response = READY
                root.after.call_args.args[1]()
                self.assertEqual(port.session.state, "ready")
                hold.configure.assert_any_call(text=port.session.pose)
                if queued:
                    press(event)  # Tk processed a queued press just after verification.
                root.after_idle.call_args.args[0]()
                callbacks["<Leave>"](event)
                release(SimpleNamespace(send_event=True))
                root.after_idle.assert_called_once()
                press(event)
                self.assertEqual(port.commands, ["info", "prepare"])
                release(event)
                self.assertEqual(root.after_idle.call_count, 2)
                root.after_idle.call_args.args[0]()
                self.assertEqual(port.commands, ["info", "prepare"])
                press(event)
                self.assertEqual(port.commands[-1], "hold 123 1")

    def test_late_idle_cannot_start_cancelled_or_expired_session(self):
        for reason in ("escape", "focus", "obscured", "close", "expired", "unavailable"):
            with self.subTest(reason=reason):
                port = Fake()
                port.ready()
                root, _, callbacks = self.make_panel(port)
                idle = root.after_idle.call_args.args[0]
                if reason == "escape":
                    callbacks["<Escape>"](None)
                elif reason == "focus":
                    callbacks["<FocusOut>"](SimpleNamespace(widget=root, type="10"))
                elif reason == "obscured":
                    callbacks["<Visibility>"](SimpleNamespace(widget=root, type="15", state=1))
                elif reason == "close":
                    callbacks["WM_DELETE_WINDOW"]()
                elif reason == "expired":
                    port.now = port.session.ready_until
                else:
                    root.focus_displayof.return_value = None
                idle()
                root.focus_displayof.return_value = root
                callbacks["<ButtonPress-1>"](SimpleNamespace(send_event=False, state=0))
                self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_pointer_left_before_first_press_processed(self):
        port = Fake()
        port.ready()
        root, _, callbacks = self.make_panel(port)
        root.after_idle.call_args.args[0]()
        root.winfo_containing.return_value = None
        callbacks["<ButtonPress-1>"](SimpleNamespace(send_event=False, state=0))
        self.assertEqual(port.commands, ["info", "prepare", "estop"])

    def test_main_injects_twin_and_closes_session(self):
        tk, fixture = MagicMock(), MagicMock()
        with (
            patch.dict("sys.modules", {"tkinter": tk, "fixture_twin": fixture}),
            patch("sys.argv", ["j2_panel.py", "--device", "fake"]),
            patch("j2_panel.USB") as usb,
            patch("j2_panel.panel") as view,
        ):
            panel.main()
        session = view.call_args.args[1]
        self.assertIs(session.twin, fixture.FixtureTwin.return_value)
        usb.return_value.send.assert_called_once_with("info")
        usb.return_value.close.assert_called_once_with()

    def test_missing_twin_stops_before_usb_and_gui(self):
        tk = MagicMock()
        fixture = MagicMock()
        fixture.FixtureTwin.side_effect = ValueError("缺少许可")
        with (
            patch.dict("sys.modules", {"tkinter": tk, "fixture_twin": fixture}),
            patch("sys.argv", ["j2_panel.py", "--device", "fake"]),
            patch("sys.stderr", new_callable=io.StringIO) as err,
            patch("j2_panel.USB") as usb,
            self.assertRaises(SystemExit),
        ):
            panel.main()
        self.assertIn("缺少许可", err.getvalue())
        tk.Tk.assert_not_called()
        usb.assert_not_called()

    def test_bindings_cancel_only_a_fresh_press(self):
        for event in (
            "<ButtonRelease-1>",
            "<FocusOut>",
            "<Unmap>",
            "<Visibility>",
            "<Escape>",
            "<Leave>",
            "WM_DELETE_WINDOW",
        ):
            with self.subTest(event=event):
                port = Fake()
                port.ready()
                root, hold, callbacks = self.make_panel(port)
                hold.configure.assert_any_call(text=port.session.pose)
                root.after_idle.call_args.args[0]()
                press = callbacks["<ButtonPress-1>"]
                press(SimpleNamespace(send_event=True, state=0))
                press(SimpleNamespace(send_event=False, state=0x100))
                self.assertEqual(port.commands, ["info", "prepare"])
                press(SimpleNamespace(send_event=False, state=0))
                if event == "WM_DELETE_WINDOW":
                    callbacks[event]()
                else:
                    callbacks[event](
                        SimpleNamespace(
                            widget=root,
                            type="15" if event == "<Visibility>" else "",
                            state="VisibilityPartiallyObscured",
                        )
                    )
                press(SimpleNamespace(send_event=False, state=0))
                self.assertEqual(port.commands, ["info", "prepare", "hold 123 1", "estop"])
