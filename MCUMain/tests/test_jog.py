"""Host protocol regression tests. No serial device is opened."""

import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import jog
import encoder_log


class HostTests(unittest.TestCase):
    def test_long_wrist_trace_and_status(self):
        info = dict(
            axis=5,
            glide=True,
            advance=True,
            entry_active=True,
            drive_trace=True,
            phase="done",
            entry_gap_log_only=True,
            entry_limit_deg=2.0,
            gap_limit_deg=0.45,
            entry_guard=True,
            entry_track_deg=0.35,
        )
        self.assertEqual(encoder_log.trace_capacity(info), 2145)
        for change in (dict(axis=6), dict(entry_active=False), dict(glide=False)):
            self.assertEqual(encoder_log.trace_capacity(dict(info, **change)), 900)
        status = jog.monitor_status(dict(info=info))
        self.assertIn("单段差仅记录", status)
        self.assertIn("跨段限值 2.000°", status)
        self.assertIn("跟随限值 0.350°", status)

    def test_separate_motor_replies(self):
        info = dict(axis=5, cycles=1, drive_trace=True)
        tick = dict(n=0, mask=63, motor=[0] * 4 + [-0.3, 0], drive=[-0.28, -0.3, -0.31])
        self.assertEqual(encoder_log.drive_replies(info, tick), tick["drive"])
        for replies in ([], [-0.3], [-0.28, -0.3], [0, -0.4, 0], [0, -0.3, math.nan]):
            with self.assertRaises(ValueError):
                encoder_log.drive_replies(info, dict(tick, drive=replies))
        for replies in ([-0.3], [-0.28, -0.3]):
            fault = dict(tick, n=1, mask=16, drive=replies)
            self.assertEqual(encoder_log.drive_replies(info, fault), replies)
        self.assertEqual(encoder_log.drive_replies({}, tick), [])

    def test_current_guard_is_visible_after_ack(self):
        info = dict(phase="idle", gap_limit_deg=0.45)
        self.assertIn("检查开启，限值 0.450°", jog.monitor_status(dict(info=info)))
        info.update(
            phase="fault", reason="encoders", failed_axis=5, axis=5, gap_deg=0.45020
        )
        self.assertIn("本段位移差峰值 0.45020°", jog.monitor_status(dict(info=info)))

    def test_parked_gap_monitor(self):
        info = dict(
            phase="fault",
            reason="cumulative_encoders",
            axis=5,
            glide=True,
            entry_guard=True,
            entry_peak_deg=0.45650,
            gap_deg=0.11984,
            zone_revision=jog.J5_ENTRY_STATION,
        )
        a = dict(mapping_ok=True, ratio=10, q_deg=-5.80, pm_rad=math.radians(6.11))
        sample = dict(info=info, axes=[None] * 4 + [a, None])
        status = jog.monitor_status(sample)
        self.assertIn("故障锁定", status)
        self.assertIn("上段峰值 0.120°", status)
        self.assertIn("当前跨段差 0.4546° (PM)", status)
        self.assertNotIn("(MIT)", status)
        a.update(q_deg=-5.70990, pm_rad=0.1052567, mit_rad=0.1050968)
        status = jog.monitor_status(sample)
        for key, source in (("pm_rad", "PM"), ("mit_rad", "MIT")):
            gap = abs(a["q_deg"] + math.degrees(a[key]) - jog.J5_ENTRY_OFFSET_DEG)
            self.assertIn(f"{gap:.4f}° ({source})", status)
            self.assertEqual(gap > 0.45, source == "MIT")
        info["zone_revision"] = "other"
        self.assertNotIn("当前跨段差", jog.monitor_status(sample))
        self.assertEqual(jog.monitor_status(dict(info=dict(phase="idle"))), "六轴失能")

    def test_j5_margin_after_reset_and_roundtrip(self):
        info = dict(
            phase="idle",
            entry_guard=True,
            zone_revision=jog.J5_ENTRY_STATION,
            gap_limit_deg=0.45,
        )
        a = dict(mapping_ok=True, ratio=10, q_deg=-5.67)
        a.update(pm_rad=math.radians(6.03), mit_rad=math.radians(6.02))
        sample = dict(info=info, axes=[None] * 4 + [a, None])
        self.assertIn("复位起始段剩余 0.0354°", jog.monitor_status(sample))
        info.update(phase="done", axis=5, glide=False, entry_peak_deg=0.0)
        a.update(mit_rad=math.radians(5.98))
        status = jog.monitor_status(sample)
        self.assertIn("复位起始段超限 0.0046°", status)
        self.assertNotIn("上段峰值", status)
        a.pop("mit_rad")
        self.assertNotIn("复位起始段", jog.monitor_status(sample))
        a.update(q_deg=2.0)
        self.assertNotIn("当前跨段差", jog.monitor_status(sample))

    def setUp(self):
        self.commands = []
        self.usb = Mock()
        self.usb.command.side_effect = self.reply
        self.revision = json.loads((jog.ROOT / "config/workcell.json").read_text())[
            "revision"
        ]
        self.q = [0] * 6
        self.start = self.q.copy()
        self.result = dict(
            ok=True,
            firmware=jog.FIRMWARE,
            zone_revision=self.revision,
            failed_axis=0,
            phase="done",
            axis=5,
            disabled=True,
            cycles=590,
            reason="complete",
            out_deg=-0.7,
            pm_deg=-0.67,
            back_deg=-0.12,
        )
        self.enterContext(patch("jog.time.sleep"))

    def reply(self, command):
        self.commands.append(command)
        if command == "info":
            return dict(
                ok=True,
                firmware=jog.FIRMWARE,
                phase="idle",
                zone_revision=self.revision,
            )
        if command == "state":
            return dict(ok=True, q_deg=self.q, timeout_ticks=2000, drive_state=[0] * 6)
        if command == "prepare 5 - 2":
            return dict(
                ok=True,
                phase="ready",
                axis=5,
                q_deg=self.start,
                duration_ms=4720,
                delta_deg=-1,
                token=192,
            )
        if command == "pulse 192 1":
            return dict(ok=True, phase="run", seq=1, cancelled=False)
        if command == "pulse 192 2":
            return dict(ok=True, phase="stopping")
        if command == "result":
            return self.result
        if command == "estop":
            return dict(ok=True, phase="idle")
        self.fail(command)

    def run_j5(self):
        return jog.trial(self.usb, 5, -1, 2)

    def test_return(self):
        self.assertTrue(self.run_j5()["roundtrip"])
        self.assertEqual(
            self.commands[-4:], ["pulse 192 1", "pulse 192 2", "result", "state"]
        )

    def test_automatic_trace_after_disabled_fault(self):
        self.result.update(
            phase="fault",
            failed_axis=5,
            reason="cumulative_encoders",
            cycles=0,
            trace_count=1,
        )
        tick = dict(
            ok=True,
            n=0,
            ms=0,
            mask=16,
            ref=-0.4,
            out=[0] * 4 + [-0.22, 0],
            motor=[0] * 4 + [-0.34, 0],
            v=[0] * 6,
            effort=[0] * 6,
        )

        def answer(command):
            if "result" in self.commands:
                if command in ("info", "trace 0"):
                    self.commands.append(command)
                    return self.result if command == "info" else tick
            return self.reply(command)

        self.usb.command.side_effect = answer
        with TemporaryDirectory() as tmp, patch("encoder_log.ARCHIVE", Path(tmp)):
            report = self.run_j5()
            self.assertFalse(report["complete"])
            self.assertEqual(
                self.commands[-5:], ["result", "state", "info", "trace 0", "info"]
            )
            path = Path(report["encoder_log"])
            self.assertEqual(
                json.loads((path / "trace.json").read_text())["samples"], [tick]
            )
            with (path / "trace.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 6)
            self.assertEqual(rows[4]["motor_minus_out_deg"], "-0.12")
            self.assertEqual(rows[5]["valid"], "0")
            self.assertEqual(rows[5]["out_delta_deg"], "")
            self.assertNotIn("ack-fault", self.commands)

    def test_velocity_after_off_keeps_original_fault_and_partial_trace(self):
        self.result.update(
            phase="fault",
            reason="command_effort",
            failed_axis=5,
            cycles=0,
            trace_count=1,
            rejected_nm=-0.37896,
            effort_limit_nm=0.32,
        )
        off_error = dict(ok=False, error="velocity", axis=5)
        tick = dict(
            ok=True,
            n=0,
            ms=0,
            mask=0,
            ref=-0.1,
            **{key: [0] * 6 for key in ("out", "motor", "v", "effort")},
        )

        def answer(command):
            if "result" in self.commands and command in ("state", "info", "trace 0"):
                self.commands.append(command)
                return {"state": off_error, "info": self.result, "trace 0": tick}[
                    command
                ]
            return self.reply(command)

        self.usb.command.side_effect = answer
        with TemporaryDirectory() as tmp, patch("encoder_log.ARCHIVE", Path(tmp)):
            report = self.run_j5()
            self.assertFalse(report["complete"] or report["moved"])
            self.assertIsNone(report["after"])
            self.assertEqual(report["post_stop_error"], off_error)
            path = Path(report["encoder_log"])
            saved = json.loads((path / "trial.json").read_text())
            self.assertEqual(saved["result"], self.result)
            self.assertEqual(saved["post_stop_error"], off_error)
            self.assertEqual(
                json.loads((path / "trace.json").read_text())["samples"], [tick]
            )
            self.assertIn("0.379", jog.stop_description(saved["result"]))
            self.assertEqual(
                self.commands[-5:], ["result", "state", "info", "trace 0", "info"]
            )
            self.assertNotIn("ack-fault", self.commands)

    def test_record_only_reads_and_keeps_large_deviations(self):
        def answer(command):
            self.commands.append(command)
            if command == "info":
                return dict(
                    ok=True,
                    firmware=jog.FIRMWARE,
                    phase="fault",
                    disabled=True,
                    zone_revision=self.revision,
                )
            self.assertIn(command, [f"axis {i}" for i in range(1, 7)])
            i = int(command[-1])
            return dict(
                ok=True,
                id=i,
                drive_state=0,
                q_deg=1.0,
                pm_rad=math.radians(2.0),
                mit_rad=0.03,
                speed_rad_s=0,
                effort_nm=0,
                motor_c=28,
                mos_c=30,
                mapping_ok=True,
                timeout_ticks=2000,
            )

        self.usb.command.side_effect = answer
        with (
            TemporaryDirectory() as tmp,
            patch("encoder_log.ARCHIVE", Path(tmp)),
            patch("jog.time.monotonic", side_effect=[0, 0, 0, 1]),
            patch("jog.sys.stderr"),
        ):
            report = jog.record_encoders(self.usb, 1)
            self.assertEqual(report["scans"], 2)
            self.assertFalse(report["motion_permitted"] or report["actuation"])
            with (Path(report["directory"]) / "scans.csv").open() as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 12)
            self.assertEqual(rows[4]["signed_pm_deg"], "-2.0")
            self.assertEqual(rows[4]["out_minus_signed_pm_deg"], "3.0")
            self.assertEqual(rows[5]["signed_pm_deg"], "2.0")
            window = json.loads((Path(report["directory"]) / "window.json").read_text())
            self.assertEqual(window["controller_phase"], "fault")
            self.assertFalse(window["motion_permitted"])
            self.assertEqual(window["axes"][4]["max_offset_change_deg"], 0)

    def test_recording_uses_only_the_current_window(self):
        rows = []
        for t in range(20):
            axes = [dict(id=i, drive_state=0, pm_rad=0, q_deg=0.0) for i in range(1, 7)]
            axes[4].update(
                q_deg=-5.7 + (0.2 if t >= 10 else 0),
                pm_rad=math.radians(6 - (0.3 if t >= 10 else 0)),
            )
            rows.append(
                dict(
                    t=t / 4, info=dict(phase="fault", entry_peak_deg=0.4565), axes=axes
                )
            )
        j5 = encoder_log.window_summary(rows)["axes"][4]
        self.assertAlmostEqual(j5["motor_change_deg"], 0.3)
        self.assertAlmostEqual(j5["out_change_deg"], 0.2)
        self.assertAlmostEqual(j5["max_offset_change_deg"], 0.1)
        rows[-1]["axes"][4]["drive_state"] = 1
        with self.assertRaises(ValueError):
            encoder_log.window_summary(rows)

    def test_wrong_revision(self):
        self.revision = "unknown"
        with self.assertRaises(RuntimeError):
            self.run_j5()
        self.assertEqual(self.commands, ["info"])

    def test_wrist_home_step(self):
        q = [-92.96, 34.29, 47.99, 5.21, -6.13, -89.82]
        base = dict(
            ok=True,
            firmware=jog.FIRMWARE,
            zone_revision=self.revision,
            paired_xout=True,
            wrist_home=True,
        )
        state = dict(ok=True, q_deg=q, timeout_ticks=2000, drive_state=[0] * 6)
        ready = dict(
            ok=True,
            phase="ready",
            axis=6,
            advance=True,
            glide=False,
            delta_deg=-2,
            duration_ms=3760,
            token=192,
            q_deg=q,
        )
        done = dict(
            base,
            phase="done",
            axis=6,
            advance=True,
            glide=False,
            cycles=470,
            disabled=True,
            out_deg=-1.8,
            pm_deg=-1.85,
            back_deg=-1.8,
            reason="complete",
            failed_axis=0,
        )

        def step():
            return jog.trial(self.usb, 6, -1, 3, previous=q, advance=True)

        with self.assertRaises(RuntimeError):
            step()
        self.assertEqual(self.commands, ["info"])
        self.usb.command.side_effect = [
            dict(base, phase="idle"),
            state,
            ready,
            done,
            dict(state, q_deg=q[:-1] + [-91.62]),
        ]
        row = step()
        self.assertTrue(row["moved"] and not row["roundtrip"])
        self.assertEqual(self.usb.command.call_args_list[-3].args, ("wrist-home",))
        for sign, level in [(1, 3), (-1, 1)]:
            with self.assertRaises(RuntimeError):
                jog.trial(self.usb, 6, sign, level, previous=q, advance=True)
        q[5] = -91.56
        self.usb.command.side_effect = [dict(base, phase="idle")]
        with self.assertRaises(RuntimeError):
            jog.trial(self.usb, 6, -1, 2, previous=q, advance=True)
        self.usb.command.side_effect = [
            dict(base, phase="idle", wrist_trim=True),
            state,
            dict(ready, delta_deg=-1, duration_ms=2560),
            dict(done, wrist_trim=True, cycles=320, out_deg=-0.88, pm_deg=-0.95),
            dict(state, q_deg=q[:-1] + [-92.44]),
        ]
        row = jog.trial(self.usb, 6, -1, 2, previous=q, advance=True)
        self.assertTrue(row["moved"] and not row["roundtrip"])
        self.assertEqual(self.usb.command.call_args_list[-3].args, ("wrist-trim",))

    def test_drift_aborts_before_first_pulse(self):
        self.start[1] = 0.5
        with self.assertRaises(RuntimeError):
            self.run_j5()
        self.assertEqual(self.commands, ["info", "state", "prepare 5 - 2", "estop"])

    def test_unknown_disable_no_further_poll(self):
        self.result["disabled"] = False
        with self.assertRaises(RuntimeError):
            self.run_j5()
        self.assertEqual(self.commands[-2:], ["result", "estop"])

    def test_feedback_not_merely_ack(self):
        for change in (
            dict(pm_deg=0.3),
            dict(pm_deg=float("nan")),
            dict(failed_axis=3),
            dict(zone_revision="wrong"),
            dict(firmware="jog-v1"),
            dict(out_deg=0.2),
            dict(back_deg=-0.7),
            dict(phase="fault"),
            dict(cycles=589),
            dict(axis=4),
        ):
            with self.subTest(change=change), patch.dict(self.result, change):
                self.assertFalse(self.run_j5()["roundtrip"])

    def test_drift_between_steps_never_prepares(self):
        with self.assertRaisesRegex(RuntimeError, "between steps"):
            jog.trial(self.usb, 5, -1, 2, previous=[0.3] + [0] * 5)
        self.assertEqual(self.commands, ["info", "state"])

    def test_interrupt(self):
        def interrupt(command):
            if command.startswith("pulse"):
                raise KeyboardInterrupt
            return self.reply(command)

        self.usb.command.side_effect = interrupt
        with self.assertRaises(KeyboardInterrupt):
            self.run_j5()
        self.assertEqual(self.commands[-1], "estop")


class DemoTests(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch("jog.time.sleep"))
        self.enterContext(patch("jog.sys.stderr"))
        self.trial = self.enterContext(patch("jog.trial"))
        self.normal = dict(
            complete=True,
            roundtrip=True,
            after=dict(q_deg=[1] * 6),
            result=dict(out_deg=0.4, last_deg=0.01, reason="complete"),
        )
        self.trial.return_value = self.normal

    def test_one_pass(self):
        self.assertTrue(jog.demo(None)["complete"])
        calls = self.trial.call_args_list
        self.assertEqual(sorted(c.args[1] for c in calls), list(range(1, 7)))
        self.assertEqual(
            [(c.args[1], c.args[2], c.args[3]) for c in calls],
            [(3, 1, 1), (2, 1, 1), (1, -1, 1), (4, -1, 1), (5, -1, 1), (6, -1, 1)],
        )
        self.assertIsNone(calls[0].kwargs["previous"])
        for c in calls[1:]:
            self.assertEqual(c.kwargs["previous"], [1] * 6)

    def test_stop_without_retry(self):
        for stop in (
            dict(self.normal, roundtrip=False),
            dict(self.normal, complete=False, roundtrip=False),
            RuntimeError("drift"),
            TimeoutError("lost"),
        ):
            with self.subTest(stop=stop):
                self.trial.reset_mock()
                self.trial.side_effect = [self.normal, stop]
                result = jog.demo(None)
                self.assertFalse(result["complete"])
                self.assertEqual(result["stopped_at"], 2)
                self.assertEqual(self.trial.call_count, 2)
                self.assertEqual(result["steps"][0], self.normal)


class ReferenceTests(unittest.TestCase):
    def setUp(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path

        self.path = Path(self.enterContext(TemporaryDirectory())) / "home.json"
        self.enterContext(patch("jog.time.sleep"))
        self.current = {
            "info": {"phase": "idle", "zone_revision": "station"},
            "axes": [
                dict(id=i + 1, q_deg=q, limit_deg=limit, speed_rad_s=0, mapping_ok=True)
                for i, (q, limit) in enumerate(
                    zip([-90, 56, 121, 5, 65, -92], [180, 75, 120, 180, 90, 180])
                )
            ],
        }
        self.mock = self.enterContext(patch("jog.inspect", return_value=self.current))

    def test_reference_keeps_raw_position_and_reports_limit(self):
        r = jog.save_home(None, self.path)
        self.assertEqual(r["outside_limits"], [3])
        self.assertEqual(r["home_deg"][2], 121)
        self.assertEqual(self.mock.call_count, 13)
        original = self.path.read_bytes()
        self.current["axes"][2]["q_deg"] = 105
        self.assertEqual(
            jog.home_status(self.current, self.path)["relative_deg"][2], -16
        )
        self.assertEqual(self.path.read_bytes(), original)

    def test_home_check_preserves_user_override_and_reports_margin(self):
        jog.save_home(None, self.path)
        h = json.loads(self.path.read_text())
        h["captured_q_deg"] = h["q_deg"].copy()
        h["q_deg"][2] = 120
        h["overrides_deg"] = {"J3": 120}
        self.path.write_text(json.dumps(h))
        self.current["axes"][2]["q_deg"] = 10
        cfg = dict(
            revision="new",
            spec=dict(
                bounds={"min": [-400, -400, 0], "max": [400, 400, 500]},
                keepouts=[],
                tool_radius_mm=0,
                margin_mm=5,
            ),
        )
        with patch("twin_workspace.load_zones", return_value=cfg):
            result = jog.check_home(self.current, self.path)
            self.assertFalse(result["actuation"])
            self.assertFalse(result["board_matches_local"])
            self.assertTrue(result["goal"]["ok"])
            self.assertFalse(result["inside_jog_margin"])
            self.assertEqual(result["at_limit"], [3])
            self.assertEqual(result["joint_margin_deg"][2], 0)
            cfg["spec"]["keepouts"].append(
                dict(name="test", min=[-100, -100, 0], max=[100, 100, 500])
            )
            blocked = jog.check_home(self.current, self.path)
            self.assertFalse(blocked["geometry_clear"])
            self.assertEqual(blocked["goal"]["reason"], "keepout")
        self.assertEqual(json.loads(self.path.read_text()), h)

    def test_no_replace_on_unstable_or_unverified(self):
        jog.save_home(None, self.path)
        original = self.path.read_bytes()
        for key, value in [("speed_rad_s", 0.1), ("mapping_ok", False)]:
            with patch.dict(self.current["axes"][1], {key: value}):
                with self.assertRaises(RuntimeError):
                    jog.save_home(None, self.path)
        import copy

        drift = copy.deepcopy(self.current)
        drift["axes"][0]["q_deg"] += 0.25
        self.mock.side_effect = [self.current] * 12 + [drift]
        with self.assertRaises(RuntimeError):
            jog.save_home(None, self.path)
        self.assertEqual(self.path.read_bytes(), original)

    def test_explicit_capture_has_backup(self):
        from pathlib import Path

        jog.save_home(None, self.path)
        old = self.path.read_bytes()
        self.current["axes"][0]["q_deg"] += 1
        report = jog.save_home(None, self.path)
        self.assertEqual(Path(report["backup"]).read_bytes(), old)
        self.assertEqual(report["home_deg"][0], -89)
