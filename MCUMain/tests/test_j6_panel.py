"""No USB, GUI, thread or real-time dependency. Use the project CAD offline."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

import j6_panel as panel
from planning import rpy
from twin_workspace import BARE, save_zones

INFO = dict(
    ok=True,
    source="can_readonly",
    api=9,
    firmware="wrist-v13",
    actuation=True,
    estop=True,
    bus_error=0,
    wrist_axis=6,
    wrist_phase="locked",
)
READY = dict(
    ok=True,
    source="wrist",
    phase="ready",
    trial="hold",
    token=12345,
    q_deg=[0] * 6,
    tcp=[0, 0, 420, 0, 0, 0],
)
CHECKS = [True] * (len(panel.CHECKS) + 1)


def status(phase="starting", seq=0, trial="hold", **kwargs):
    done = phase in ("held", "done")
    result = dict(
        ok=True,
        source="wrist",
        trial=trial,
        seq=seq,
        phase=phase,
        disabled=done,
        reason="complete" if done else "none",
        peak_deg=0.14 if trial == "jog" else 0.01,
        last_deg=0.01,
        peak_nm=0.02,
    )
    result.update(kwargs)
    return result


class Fake:
    def __init__(self):
        self.commands = []
        self.now = 0.0
        self.closed = False
        self.next = None
        self.delay = 0
        self.cell = MagicMock()
        self.cell.verify.return_value = "CAD 余量 5 mm"
        self.session = panel.Session(self, self.cell, lambda: self.now)

    def close(self):
        if self.closed:
            raise AssertionError("second close")
        self.closed = True

    def send(self, cmd):
        if self.closed:
            raise AssertionError("send after close")
        self.commands.append(cmd)

    def receive(self):
        if self.closed:
            raise AssertionError("read after close")
        self.now += self.delay
        reply, self.next = self.next, None
        if isinstance(reply, Exception):
            raise reply
        return reply

    def tick(self, data=None, dt=0):
        self.next = data
        self.now += dt
        self.session.tick()

    def prepare(self, trial="hold"):
        self.tick(dict(INFO, wrist_phase="held" if trial == "jog" else "locked"))
        self.session.prepare(CHECKS, "J6")

    def ready(self, trial="hold", **overrides):
        self.prepare(trial)
        data = dict(READY, trial=trial)
        data.update(overrides)
        self.tick(data, 0.1)

    def start(self, trial="hold"):
        self.ready(trial)
        self.session.press()

    def run_to_stop(self, trial="hold"):
        self.start(trial)
        n = 20 if trial == "hold" else 44
        for seq in range(1, n):
            phase = "starting" if seq <= 5 else "active"
            self.tick(status(phase, seq, trial), 0.021)
        self.tick(status("stopping", n, trial), 0.002)
        self.tick(status("stopping", 0, trial), 0.002)
        self.tick(dt=0.021)

    def complete(self, trial="hold", **changes):
        self.run_to_stop(trial)
        data = status(panel.TERMINAL[trial], 0, trial)
        data.update(changes)
        self.tick(data, 0.15)


class SessionTests(unittest.TestCase):
    def test_response_identity_and_missing_return(self):
        info = dict(INFO, wrist_encoding=panel.RESPONSE_ENCODING, wrist_live=True,
                    wrist_trace=True, lift_audit=True)
        for k in ("wrist_live", "wrist_trace", "lift_audit"):
            f = Fake()
            f.tick(dict(info, **{k: False}))
            self.assertTrue(f.closed)
            self.assertEqual(f.commands, ["info"])
        f = Fake()
        f.tick(info)
        self.assertEqual(f.session.state, "locked")
        self.assertEqual(f.session.encoding, panel.RESPONSE_ENCODING)
        f = Fake()
        f.complete("jog", phase="fault", reason="response_unresolved", disabled=True,
                   peak_deg=0.08)
        self.assertFalse(f.session.success)
        self.assertIn("回程", f.session.message)

    def test_panel_single_direction_feed(self):
        f = Fake()
        session = f.session
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "panel.json"
            feed = session.feed = panel.Feed(path)
            try:
                f.tick(dict(INFO, wrist_live=True, wrist_encoding="nearest-p-v1"))
                session.prepare(CHECKS, "J6")
                f.tick(READY, .1)
                session.press()
                for seq in range(1, 20):
                    frame = status("starting" if seq <= 5 else "active", seq)
                    if seq > 6:
                        frame["live"] = dict(us=(seq-6)*20000, xout_udeg=3210,
                                             target_udeg=1200, torque_unm=-7300)
                    f.tick(frame, .021)
                f.tick(status("stopping", 20), .002)
                f.tick(status("stopping"), .002)
                f.tick(dt=.021)
                f.tick(status("held"), .15)
                self.assertTrue(session.success)
            finally:
                feed.close()
            self.assertIsNone(feed.error)
            data = json.loads(path.read_text())
            self.assertEqual(data["result"],session.summary)
            self.assertNotIn("token", path.read_text())
            self.assertFalse(data["active"])
            self.assertEqual(len(data["samples"]), 13)
            self.assertEqual(data["samples"][0],dict(ms=20, xout_deg=.00321,
                                                     target_deg=.0012,torque_nm=-.0073))
            self.assertFalse(any(c.startswith("wrist-trace") for c in f.commands))

    def test_live_sample_rejects_invalid_or_old_reading(self):
        base = dict(us=12000, xout_udeg=-125, target_udeg=3000, torque_unm=1250)
        for change in (dict(us=True),dict(us=10000),dict(us=300000),dict(xout_udeg=None),
                       dict(torque_unm=120002),dict(target_udeg=90000)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                panel.decode(dict(base, **change), "hold", 10)
        for bad in (dict(base), None):
            f = Fake()
            f.start()
            f.session.live_available = True
            for seq in range(1, 6):
                f.tick(status("starting", seq), .021)
            f.tick(status("active", 6, live=base), .021)
            f.tick(status("active", 7, **({"live": bad} if bad else {})), .021)
            self.assertEqual(f.commands[-1], "estop")
            self.assertFalse(f.session.success)

    def test_review_once_after_archive_preserves_jog_fault(self):
        f = Fake()
        f.complete("jog", phase="fault", reason="response_unresolved", peak_deg=0.01549)
        s = f.session
        self.assertTrue(f.closed)
        s.review_available = True
        report = dict(
            review_complete=True,
            plans=[dict(line_ok=True, zone_check=dict(ok=True)), dict(line_ok=False)],
        )
        with (
            patch("arm_review.collect", return_value=(Path("output.json"), report)) as read,
            redirect_stdout(StringIO()),
        ):
            self.assertFalse(s.review_after_stop())
            s.report_path = Path("panel.json")
            self.assertIn("1/2", s.review_after_stop())
            self.assertFalse(s.review_after_stop())
            read.assert_called_once_with(
                s.cell, expected=dict(s.summary, trial="jog"), panel_report=s.report_path
            )
        self.assertFalse(s.success)
        self.assertEqual(s.summary["reason"], "response_unresolved")

    def test_no_review_after_cancel_uncertain_stop_or_other_fault(self):
        with patch("arm_review.collect") as read:
            for changes in (dict(disabled=False), dict(phase="fault", reason="feedback")):
                f = Fake()
                f.complete(**changes)
                f.session.report_path = Path("panel.json")
                f.session.review_available = True
                self.assertFalse(f.session.review_after_stop())
            f = Fake()
            f.complete()
            f.session.report_path = Path("panel.json")
            self.assertFalse(f.session.review_after_stop())
            f.session.review_available = True
            f.session.abort_reason = "cancelled"
            self.assertFalse(f.session.review_after_stop())
            read.assert_not_called()

    def test_unresolved_jog_is_terminal_with_displacement_message(self):
        f = Fake()
        f.complete("jog", phase="fault", reason="response_unresolved", disabled=True,
                   peak_deg=0.0086, last_deg=-0.01192, peak_nm=0.01221)
        self.assertTrue(f.closed)
        self.assertFalse(f.session.success)
        self.assertEqual(f.session.summary["reason"], "response_unresolved")
        self.assertIn("未达 0.06°", f.session.message)
        self.assertIn("正向峰值 0.0086°", f.session.message)
        self.assertIn("失能", f.session.message)
        commands = list(f.commands)
        f.session.press()
        self.assertEqual(f.commands, commands)

    def test_wrist_v13_locked_only(self):
        for bad in (
            dict(source="wrist"),
            dict(firmware="commission-v12"),
            dict(actuation=False),
            dict(actuation=1),
            dict(estop=False),
            dict(api=9.0),
            dict(wrist_phase="done"),
            dict(wrist_phase="active"),
            dict(bus_error=False),
            dict(bus_error=5),
            dict(ok=False),
            dict(ok=1),
            dict(wrist_axis=2),
        ):
            with self.subTest(bad=bad):
                f = Fake()
                f.tick(dict(INFO, **bad))
                f.session.prepare(CHECKS, "J6")
                f.session.press()
                self.assertTrue(f.closed)
                self.assertEqual(f.commands, ["info"])

    def test_no_prepare_until_local_checks(self):
        f = Fake()
        f.tick(INFO)
        for i in range(len(CHECKS)):
            selection = CHECKS.copy()
            selection[i] = False
            f.session.prepare(selection, "J6")
            selection[i] = 1
            f.session.prepare(selection, "J6")
        f.session.prepare(CHECKS, "J2")
        f.session.prepare(CHECKS[:-1], "J6")
        f.session.press()
        self.assertEqual(f.commands, ["info"])
        f.session.prepare(CHECKS, "J6")
        f.session.press()
        f.tick(READY)
        f.tick(dt=1)
        self.assertEqual(f.commands, ["info", "wrist-prepare hold"])
        f.cell.verify.assert_called_once_with(READY["q_deg"], READY["tcp"])

    def test_both_trials_are_separate_and_single_use(self):
        for trial in ("hold", "jog"):
            with self.subTest(trial=trial):
                f = Fake()
                f.complete(trial)
                s = f.session
                self.assertTrue(f.closed)
                self.assertTrue(s.success)
                self.assertIsNone(s.token)
                s.prepare(CHECKS, "J6")
                s.press()
                s.cancel()
                s.close()
                self.assertEqual(
                    f.commands,
                    ["info", "wrist-prepare " + trial]
                    + [f"wrist-hold 12345 {i}" for i in range(1, s.seq + 1)]
                    + ["wrist-result", "wrist-result"],
                )
                self.assertIn("J6 已回读失能", s.message)

    def test_prepare_result_rejected(self):
        for bad in (
            dict(ok=False, error="low_tcp"),
            dict(source="other"),
            dict(phase="active"),
            dict(token=True),
            dict(token=0),
            dict(token=2**32),
            dict(q_deg=[False] * 6),
            dict(q_deg=[0] * 5),
            dict(tcp=[0, 0, 20, 0, 0, 0]),
            dict(tcp=[0, 0, float("nan"), 0, 0, 0]),
            dict(tcp=[0, 0, 30, 0, 0, 181]),
            dict(trial="jog"),
        ):
            with self.subTest(bad=bad):
                f = Fake()
                f.prepare()
                f.tick(dict(READY, **bad))
                f.session.press()
                self.assertIsNone(f.session.token)
                self.assertEqual(f.commands, ["info", "wrist-prepare hold", "estop"])

    def test_prepare_refusal_has_no_permit_to_cancel(self):
        f = Fake()
        f.prepare()
        f.tick(dict(ok=False, source="wrist", error="low_tcp", id=0))
        f.session.press()
        self.assertTrue(f.closed)
        self.assertIn("20 mm", f.session.message)
        self.assertEqual(f.commands, ["info", "wrist-prepare hold"])

    def test_bad_cad_or_config_replaced(self):
        f = Fake()
        f.cell.verify.side_effect = ValueError("keepout")
        f.ready()
        self.assertEqual(f.commands[-1], "estop")
        for stage in ("prepare", "ready", "press", "renew"):
            with self.subTest(stage=stage):
                f = Fake()
                if stage != "prepare":
                    f.ready()
                if stage == "renew":
                    f.session.press()
                f.cell.check.side_effect = FileNotFoundError("missing")
                if stage == "prepare":
                    f.prepare()
                    self.assertEqual(f.commands, ["info"])
                    continue
                if stage == "ready":
                    f.tick()
                elif stage == "renew":
                    f.tick(status("starting", 1), 0.021)
                f.session.press()
                self.assertEqual(f.commands[-1], "estop")
                self.assertEqual(f.session.seq, int(stage == "renew"))

    def test_slow_check_cannot_extend_permit_or_lease(self):
        for press in (True, False):
            f = Fake()
            f.ready()
            if not press:
                f.session.press()
            f.cell.check.side_effect = lambda: setattr(f, "now", f.now + 0.04)
            if press:
                f.session.press()
            else:
                f.tick(status("starting", 1), 0.021)
            self.assertEqual(f.commands[-1], "estop")
            self.assertEqual(f.session.seq, int(not press))

    def test_timeout_at_eight_seconds(self):
        for tick in (True, False):
            f = Fake()
            f.ready()
            f.now = 8.0
            if tick:
                f.tick()
            f.session.press()
            self.assertEqual(f.commands, ["info", "wrist-prepare hold", "estop"])

    def test_unused_expiry_allows_only_a_new_manual_preflight(self):
        for trial, phase in (("hold", "locked"), ("jog", "held")):
            idle = dict(ok=True, source="can_readonly", estop=True)
            end = status(phase, trial=trial, disabled=False, reason="none", peak_deg=0.0)
            for ack in (idle, end):
                with self.subTest(trial=trial, cancel_ack=ack):
                    f = Fake()
                    f.ready(trial)
                    f.tick(dt=8)
                    f.tick(ack)
                    f.tick(end)
                    self.assertEqual(f.commands[-3:], ["estop", "wrist-result", "info"])
                    f.tick(dict(INFO, wrist_phase=phase))
                    f.session.press()
                    f.tick(dt=10)
                    self.assertEqual(f.session.state, "locked")
                    self.assertEqual(f.session.expiries, 1)
                    self.assertIsNone(f.session.token)
                    self.assertEqual(f.session.pose, "")
                    self.assertEqual(f.commands[-1], "info")
                    f.session.prepare(CHECKS, "J6")
                    f.tick(dict(READY, trial=trial, token=12346))
                    self.assertEqual(f.commands[-1], "wrist-prepare " + trial)
                    f.session.press()
                    self.assertEqual(f.commands[-1], "wrist-hold 12346 1")

    def test_expiry_recheck_rejects_wrong_phase_changed_config_or_bus_error(self):
        for cause in ("state", "bus", "workcell", "fault", "cancel"):
            with self.subTest(cause=cause):
                f = Fake()
                f.ready()
                f.tick(dt=8)
                f.tick(status("locked"))
                if cause == "cancel":
                    f.session.cancel()
                f.tick(status("fault" if cause == "fault" else "locked"))
                if cause == "workcell":
                    f.cell.check.side_effect = OSError("changed")
                f.tick(dict(INFO, bus_error=int(cause == "bus"),
                            wrist_phase="held" if cause == "state" else "locked"))
                f.session.prepare(CHECKS, "J6")
                f.session.press()
                self.assertTrue(f.closed)
                self.assertEqual(f.session.expiries, 0)
                self.assertEqual(f.commands.count("wrist-prepare hold"), 1)
                self.assertFalse(any(cmd.startswith("wrist-hold") for cmd in f.commands))

    def test_faulty_lease_ack_and_missing_ack(self):
        for bad in (
            None,
            OSError("USB"),
            ValueError("json"),
            status(seq=2),
            status(seq=True),
            status("active", 1),
            status("ready", 1),
            status(seq=1, trial="jog"),
            status(seq=1, source="other"),
            status(seq=1, bus_error=1),
            status(seq=1, peak_deg=float("inf")),
            status(seq=1, disabled=1),
            status(seq=1, last_deg=False),
            status(seq=1, ok=False),
        ):
            with self.subTest(bad=bad):
                f = Fake()
                f.start()
                f.tick(bad, 0.035 if bad is None else 0.005)
                f.tick(dt=0.5)
                f.session.press()
                self.assertTrue(f.closed)
                self.assertFalse(f.session.success)
                self.assertEqual(f.commands[-2:], ["wrist-hold 12345 1", "estop"])
                self.assertIn(panel.UNCONFIRMED, f.session.message)

    def test_delayed_read_and_stall_do_not_catch_up(self):
        for delay in (0, 0.02):
            f = Fake()
            f.start()
            f.delay = delay
            f.tick(status(seq=1), 0.036 - delay)
            f.tick(dt=0.2)
            self.assertEqual(f.commands[-2:], ["wrist-hold 12345 1", "estop"])

    def test_finite_maximum_duration(self):
        f = Fake()
        f.start()
        for seq in range(1, 60):
            f.tick(status("starting" if seq <= 5 else "active", seq), 0.021)
        self.assertLess(f.session.seq, 28)
        self.assertEqual(f.commands.count("estop"), 1)
        self.assertFalse(f.session.success)

    def test_release_before_ack_never_revives(self):
        for preparing in (True, False):
            f = Fake()
            if preparing:
                f.prepare()
            else:
                f.start()
            f.session.cancel("中止")
            f.session.cancel()
            f.tick(READY if preparing else status(seq=1))
            f.session.press()
            f.tick(status("stopping"))
            f.tick(status("held"), 0.16)
            self.assertTrue(f.closed)
            self.assertEqual(f.commands[-2:], ["estop", "wrist-result"])
            self.assertFalse(f.session.success)
            self.assertNotIn("完成。", f.session.message)

    def test_never_succeed_after_stop_or_unconfirmed_disable(self):
        for override in (
            dict(disabled=False),
            dict(phase="done"),
            dict(phase="fault"),
            dict(phase="locked"),
            dict(trial="jog"),
            dict(reason="cancelled"),
            dict(seq=1),
            dict(peak_nm="0.02"),
            dict(disabled=1),
            dict(peak_deg=0.2),
            dict(peak_nm=0.13),
            dict(last_deg=-0.11),
        ):
            with self.subTest(override=override):
                f = Fake()
                if "trial" in override:
                    f.run_to_stop()
                    f.tick(status("done", trial="jog"), 0.15)
                else:
                    f.complete(**override)
                self.assertTrue(f.closed)
                self.assertFalse(f.session.success)
                self.assertNotIn("完成。", f.session.message)
        f = Fake()
        f.complete("jog", peak_deg=0.01)
        self.assertFalse(f.session.success)

    def test_early_terminal_and_result_timeout(self):
        f = Fake()
        f.start()
        f.tick(status("held", 1))
        f.tick(status("held"))
        self.assertFalse(f.session.success)
        f = Fake()
        f.run_to_stop()
        f.tick(status("held"), 0.01)
        self.assertFalse(f.session.success)
        f = Fake()
        f.run_to_stop()
        f.tick(dt=0.21)
        self.assertFalse(f.session.success)
        self.assertIn(panel.UNCONFIRMED, f.session.message)

    def test_changed_workcell_or_bad_status_during_observation(self):
        f = Fake()
        f.run_to_stop()
        f.cell.check.side_effect = ValueError("changed")
        f.tick(status("held"), 0.15)
        self.assertFalse(f.session.success)
        f = Fake()
        f.run_to_stop()
        f.tick(status("stopping", reason="cancelled"))
        f.tick(dt=0.021)
        f.tick(status("held"), 0.15)
        self.assertFalse(f.session.success)

    def test_error_write_has_no_retry(self):
        f = Fake()
        f.ready()
        f.send = MagicMock(side_effect=OSError("unplugged"))
        f.session.press()
        f.tick(dt=0.5)
        f.session.close()
        self.assertFalse(f.session.success)
        self.assertEqual(
            [c.args[0] for c in f.send.call_args_list], ["wrist-hold 12345 1", "estop"]
        )

    def test_report_omits_token(self):
        f = Fake()
        f.cell.config = {"revision": "f" * 32}
        f.complete()
        with tempfile.TemporaryDirectory() as path:
            text = panel.save_report(f.session, Path(path)).read_text()
            self.assertNotIn("token", text)
            self.assertNotIn("wrist-hold", text)
            result = json.loads(text)
            self.assertEqual(result["trial"], "hold")
            self.assertTrue(result["ok"])
            self.assertEqual(result["result"]["phase"], "held")

    def test_report_saved_only_once_after_port_close(self):
        f = Fake()
        with patch("j6_panel.save_report", return_value=Path("test.json")) as save:
            f.session.archive()
            save.assert_not_called()
            f.complete()
            self.assertTrue(f.closed)
            with redirect_stdout(StringIO()):
                f.session.archive()
                f.session.close()
                f.session.archive()
            save.assert_called_once()


class CellTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = panel.mj.MjModel.from_xml_path(str(panel.ROOT / "model/m6.xml"))

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "workcell.json"
        self.spec = dict(
            bounds=dict(min=[-600] * 3, max=[600] * 3),
            keepouts=[],
            margin_mm=0,
            tool_radius_mm=0,
        )

    def setup_cell(self, q=None):
        save_zones(self.path, self.spec)
        cell = panel.Workcell(self.path, self.model)
        checker = cell.checker
        q = q or [12, -23, 15, -5, 12, 10]
        tcp = checker.positions(q, BARE)[-1] + list(
            rpy(checker.data.xmat[checker.flange].reshape(3, 3))
        )
        return cell, q, tcp

    def test_invalid_replaced_and_deleted(self):
        with self.assertRaises(OSError):
            panel.Workcell(self.path, self.model)
        self.path.write_text("{}")
        with self.assertRaises(ValueError):
            panel.Workcell(self.path, self.model)
        cell, q, tcp = self.setup_cell()
        self.assertIn("模型余量", cell.verify(q, tcp))
        save_zones(self.path, self.spec)
        with self.assertRaises(ValueError):
            cell.check()
        self.path.unlink()
        with self.assertRaises(OSError):
            cell.verify(q, tcp)

    def test_body_obstacle_and_fk_mismatch(self):
        cell, q, tcp = self.setup_cell()
        for i in range(6):
            bad = tcp.copy()
            bad[i] += 1
            with self.assertRaises(ValueError):
                cell.verify(q, bad)
        self.spec["keepouts"] = [
            dict(name="架", min=[-100, -100, 70], max=[100, 100, 110])
        ]
        cell, q, tcp = self.setup_cell()
        with self.assertRaisesRegex(ValueError, "架"):
            cell.verify(q, tcp)

    def test_checks_peak_return_and_two_sided_envelope(self):
        cell, q, tcp = self.setup_cell()
        with patch.object(cell.checker, "check", wraps=cell.checker.check) as check:
            cell.verify(q, tcp)
            path = check.call_args.args[1]
            self.assertEqual(path, [q, q[:5] + [q[5] + 0.15], q])
        # Shrink the valid volume to leave only 0.01 mm after nominal sweep.
        result = cell.checker.check(self.spec, path, BARE)
        self.spec["margin_mm"] = result["clearance_mm"] - 0.01
        self.assertTrue(cell.checker.check(self.spec, path, BARE)["ok"])
        cell, q, tcp = self.setup_cell()
        with self.assertRaisesRegex(ValueError, "受限"):
            cell.verify(q, tcp)

    def test_joint_bound_both_directions(self):
        for j6 in (-179.61, 179.46):
            cell, q, tcp = self.setup_cell([0, 0, 0, 0, 0, j6])
            with self.assertRaisesRegex(ValueError, "限位"):
                cell.verify(q, tcp)


class EventTests(unittest.TestCase):
    def panel(self, f, station=False):
        tk, root = MagicMock(), MagicMock()
        tk.EventType.Visibility = "15"
        root.bind = root.protocol = MagicMock()
        hold = tk.Label.return_value
        root.winfo_containing.return_value = hold
        with patch.dict("sys.modules", {"tkinter": tk}):
            panel.panel(root, f.session, station=station)
        callbacks = dict(
            c.args for c in root.bind.call_args_list + hold.bind.call_args_list
        )
        return root, callbacks

    def test_station_filters_taps_and_stops_immediately_on_release(self):
        f = Fake()
        f.ready("jog")
        f.session.encoding = panel.RESPONSE_ENCODING
        root, callbacks = self.panel(f, station=True)
        tick = root.after.call_args.args[1]
        event = SimpleNamespace(send_event=False, state=0)
        for action in ("<ButtonRelease-1>", "<Leave>"):
            root.after_idle.call_args.args[0]()
            callbacks["<ButtonPress-1>"](event)
            for _ in range(7):
                f.now += 0.01
                tick()
            callbacks[action](event)
            f.now += 0.3
            tick()
            self.assertEqual(f.commands, ["info", "wrist-prepare jog"])
        root.after_idle.call_args.args[0]()
        callbacks["<ButtonPress-1>"](event)
        for _ in range(26):
            f.now += 0.01
            tick()
        self.assertEqual(f.commands[-1], "wrist-hold 12345 1")
        callbacks["<ButtonRelease-1>"](event)
        self.assertEqual(f.commands[-1], "estop")

    def test_station_stalled_lost_or_expired_press_never_starts(self):
        for lapse, visible in ((0.20, True), (0.003, False), (8.1, True)):
            f = Fake()
            f.ready()
            press = panel.LocalPress(f.session)
            press.down()
            f.now += lapse
            press.poll(visible)
            self.assertIsNone(press.start)
            self.assertEqual(f.commands, ["info", "wrist-prepare hold", "estop"])

    def test_station_refuses_old_firmware(self):
        f = Fake()
        f.tick(INFO)
        with patch.object(f.session, "archive"):
            self.panel(f, station=True)
        self.assertEqual(f.commands, ["info"])
        self.assertTrue(f.closed)

    def test_early_or_synthetic_press_never_starts(self):
        f = Fake()
        f.ready()
        root, callbacks = self.panel(f)
        press = callbacks["<ButtonPress-1>"]
        event = SimpleNamespace(send_event=False, state=0)
        press(event)
        root.after_idle.call_args.args[0]()
        callbacks["<ButtonRelease-1>"](SimpleNamespace(send_event=True))
        press(event)
        self.assertEqual(f.session.seq, 0)
        callbacks["<ButtonRelease-1>"](event)
        root.after_idle.call_args.args[0]()
        press(SimpleNamespace(send_event=True, state=0))
        press(SimpleNamespace(send_event=False, state=0x100))
        self.assertEqual(f.session.seq, 0)
        press(event)
        self.assertEqual(f.commands[-1], "wrist-hold 12345 1")

    def test_release_focus_and_close(self):
        for kind in (
            "<ButtonRelease-1>",
            "<Leave>",
            "<FocusOut>",
            "<Unmap>",
            "<Visibility>",
            "<Escape>",
            "WM_DELETE_WINDOW",
        ):
            with self.subTest(kind=kind):
                f = Fake()
                f.ready()
                root, callbacks = self.panel(f)
                root.after_idle.call_args.args[0]()
                press = callbacks["<ButtonPress-1>"]
                press(SimpleNamespace(send_event=False, state=0))
                if kind == "WM_DELETE_WINDOW":
                    callbacks[kind]()
                else:
                    callbacks[kind](
                        SimpleNamespace(
                            widget=root,
                            type="15" if kind == "<Visibility>" else "",
                            state="VisibilityPartiallyObscured",
                        )
                    )
                press(SimpleNamespace(send_event=False, state=0))
                self.assertEqual(f.commands[-2:], ["wrist-hold 12345 1", "estop"])
                self.assertFalse(f.session.success)
                if kind in ("<FocusOut>", "<Unmap>", "<Visibility>"):
                    event = f.session.window_event
                    self.assertEqual(event["widget"], "window")
                    self.assertEqual(event["seq"], 1)
                    self.assertEqual(event["phase"], "running")
                    self.assertEqual(event["elapsed_ms"], 0)
                    if kind == "<Visibility>":
                        self.assertEqual(event["visibility"], "VisibilityPartiallyObscured")
                else:
                    self.assertIsNone(f.session.window_event)

    def test_jog_countdown_never_changes_title_or_requests_output(self):
        f = Fake()
        f.ready("jog")
        tk, root = MagicMock(), MagicMock()
        title = MagicMock()
        tk.ttk.Label.side_effect = [title, MagicMock()]
        with patch.dict("sys.modules", {"tkinter": tk}):
            panel.panel(root, f.session)
        tick = root.after.call_args.args[1]
        f.now = 1.2
        tick()
        self.assertEqual(title.configure.call_count, 1)
        title.configure.assert_called_once_with(text=panel.LABEL["jog"])
        self.assertEqual(f.commands, ["info", "wrist-prepare jog"])

    def test_no_device_override_and_no_missing_cell(self):
        for args in (["--device", "fake"], []):
            with (
                patch("sys.argv", ["j6_panel.py", *args]),
                patch("j6_panel.Workcell", side_effect=ValueError("missing")),
                patch("j6_panel.USB") as usb,
                redirect_stderr(StringIO()),
                self.assertRaises(SystemExit),
            ):
                panel.main()
            usb.assert_not_called()

    def test_main_only_opens_pinned_device(self):
        with (
            patch("sys.argv", ["j6_panel.py"]),
            patch("j6_panel.Workcell"),
            patch("j6_panel.USB") as usb,
            patch("j6_panel.panel"),
            patch("j6_panel.save_report"),
            patch("pathlib.Path.is_char_device", return_value=True),
            patch("tkinter.Tk"),
            redirect_stdout(StringIO()),
        ):
            panel.main()
        usb.assert_called_once_with(
            "/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Wrist_30313939303551100018000F-if00"
        )
        usb.return_value.send.assert_called_once_with("info")
        usb.return_value.close.assert_called_once_with()
