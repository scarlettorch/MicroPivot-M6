"""Offline checks against board logs. This module never opens a real port."""

from copy import deepcopy
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

from commission import WRIST_DEVICE
from live import Live
from m6 import ROOT
from planning import local_plan
from twin_workspace import Workspace, save_zones
from verify_arm import ArmVerification, READS, _BenchReads


class ArmVerificationTest(unittest.TestCase):
    def setUp(self):
        self.arm = Live(str(WRIST_DEVICE))
        self.addCleanup(self.arm.close)
        self.usb = self.enterContext(patch("live.USB")).return_value
        self.usb.port.in_waiting = 0
        self.enterContext(patch("verify_arm.time.sleep"))
        self.board = {
            r["command"]: r["reply"]
            for r in json.loads(
                (ROOT / "docs/wrist-v13-bench-20261222.json").read_text()
            )["log"]
        }
        self.pose = json.loads((ROOT / "docs/upright-20261223.json").read_text())
        s = self.pose["start"]
        for a in s["axes"]:
            self.board[f"axis {a['id']}"] = a
        self.board["state"] = {k: s[k] for k in self.board["state"]}
        self.n = 0
        self.usb.command.side_effect = self.answer
        self.directory = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.check = ArmVerification(self.arm.model, self.directory)
        self.ws = Workspace(self.arm.model, self.directory / "workcell.json")

    def answer(self, cmd):
        if cmd.startswith(("plan-line ", "solutions ")):
            words = cmd.split()
            state = self.board["state"]
            r = local_plan(state, state["q_deg"], words[0], list(map(float, words[1:])))
            if r["ok"]:
                r["source"] = "can_readonly"
            return r
        r = deepcopy(self.board[cmd])
        if cmd == "state":
            self.n += 1
            if self.n % 2 == 0:
                for k in ("tcp", "q_deg", "velocity_rad_s", "effort_nm"):
                    r[k] = self.pose["end"][k]
        return r

    def verify(self, body=None):
        return self.check.run(
            {} if body is None else body, self.arm, threading.Lock(), self.ws
        )

    def test_bench_failure_keeps_raw_values_and_does_not_retry(self):
        for extra, expected in (
            ({}, "固件未报告具体触发项"),
            (dict(step=1, reg="XOUT", reason="q_delta_deg", value=-0.151, limit=0.15),
             "第 2 笔 XOUT，输出角偏移 ° 读数 -0.151，判定基准 0.15"),
            (dict(step=13, reg="STATUS", reason="velocity_rad_s", value=None, limit=0.05),
             "第 14 笔 STATUS，角速度 rad/s 读数 无有效值"),
        ):
            with self.subTest(extra=extra):
                failure = dict(ok=False, source="can_readonly", actuation=False,
                               error="feedback", id=1, cycle=118, rc=-5, **extra)
                self.usb.command.reset_mock()
                self.n = 0
                with patch.dict(self.board, {"bench-cycle19": failure}):
                    result = self.verify()
                self.assertFalse(result["ok"] or result["actuation"] or result["motion_permitted"])
                self.assertIn("J1",result["error"])
                self.assertIn(expected, result["error"])
                calls = [c.args[0] for c in self.usb.command.call_args_list]
                self.assertEqual(calls.count("bench-cycle19"),1)
                self.assertEqual(calls[-1],"bench-cycle19")
                evidence=json.loads((self.directory/result["report_file"]).read_text())["evidence"]
                self.assertEqual(evidence["diagnostic"]["log"][-1]["reply"],failure)

    def test_feedback_fields_are_scoped_to_the_failed_exchange(self):
        base = dict(ok=False, source="can_readonly", actuation=False, error="feedback",
                    id=1, cycle=118, rc=-5)
        diagnostic = dict(step=1, reg="XOUT", reason="q_delta_deg", value=None,
                          limit=0.15, q0_rad=-0.01, pm0_rad=0.02, elapsed_us=480)
        full = dict(diagnostic, step=-1, reg="FULL", elapsed_us=0)
        for cycle, extra, complete in (
            (118, {}, False), (118, diagnostic, True), (0, full, True), (120, full, True),
            (118, full, False), (120, diagnostic, False),
            (118, dict(diagnostic, reg="STATUS"), False),
            (118, dict(diagnostic, step=3), False),
            (118, dict(diagnostic, elapsed_us=True), False),
            (118, dict(diagnostic, step=0, reg="TIMEOUT"), False),
            (114, dict(diagnostic, step=0, reg="TIMEOUT"), True),
        ):
            with self.subTest(cycle=cycle, extra=extra):
                failure = dict(base, cycle=cycle, unrelated="local only", **extra)
                with patch.dict(self.board, {"bench-cycle19": failure}):
                    result = self.verify()
                expected = dict(id=1, cycle=cycle, rc=-5)
                if complete:
                    expected.update(extra)
                self.assertEqual(result["feedback"], expected)
                self.assertFalse(result["motion_permitted"] or result["actuation"] or result["ok"])
                report = json.loads((self.directory / result["report_file"]).read_text())
                self.assertEqual(report["summary"]["feedback"], expected)
                self.assertEqual(report["evidence"]["diagnostic"]["log"][-1]["reply"], failure)

    def test_sweep_and_negative_line(self):
        r = self.verify()
        self.assertTrue(r["ok"], r)
        self.assertNotIn("feedback", r)
        self.assertFalse(r["motion_permitted"])
        self.assertFalse(r["actuation"])
        self.assertEqual(r["samples"], 61)
        self.assertEqual([p["line_ok"] for p in r["plans"]], [True, False])
        self.assertIsNone(r["plans"][0]["zone_check"])
        self.assertEqual(r["plans"][1]["error"], "line_failed")
        self.assertEqual(r["bench"]["cycles"], 120)
        commands = [c.args[0] for c in self.usb.command.call_args_list]
        self.assertEqual(commands.count("bench-cycle19"), 1)
        self.assertEqual(commands.count("timeout-status"), 3)
        self.assertEqual(commands.count("axis 5"), 64)
        self.assertTrue(
            all(
                x in READS or x.startswith(("plan-line ", "solutions "))
                for x in commands
            )
        )
        full = json.loads((self.directory / r["report_file"]).read_text())
        self.assertEqual(full["summary"], r)
        self.assertEqual(len(full["evidence"]["samples"]), 61)

    def test_saved_zone_is_independent(self):
        save_zones(
            self.ws.file,
            dict(
                bounds=dict(min=[-60, -60, 0], max=[60, 60, 300]),
                margin_mm=2,
                keepouts=[],
                tool_radius_mm=0,
            ),
        )
        r = self.verify()
        self.assertTrue(r["ok"], r)
        self.assertTrue(r["plans"][0]["line_ok"])
        self.assertFalse(r["plans"][0]["zone_check"]["ok"])
        self.assertFalse(r["motion_permitted"])

    def test_refuse_execution_or_duplicate(self):
        for cmd in (
            "wrist-prepare hold",
            "wrist-hold 1 1",
            "set-timeout-100ms",
            "reset-estop",
        ):
            with self.assertRaises(ValueError):
                _BenchReads(self.usb).command(cmd)
            with self.assertRaises(ValueError):
                self.verify({"cmd": cmd})
        with self.check.busy, self.assertRaises(ValueError):
            self.verify()
        self.arm.device = "other"
        with self.assertRaises(ValueError):
            self.verify()
        self.usb.command.assert_not_called()

    def test_faults_and_evidence(self):
        for cmd, field, value in [
            ("info", "wrist_phase", "held"),
            ("axis 3", "timeout_ticks", 0),
            ("axis 1", "motor_c", 55),
            ("axis 6", "drive_state", 1),
            ("state", "estop", False),
            ("state", "drive_state", [0, 1, 0, 0, 0, 0]),
            ("state", "effort_nm", [0, 0, 0, 0, 0, 11]),
            ("bench-cycle19", "max_period_jitter_us", 501),
            ("bench-cycle19", "max_start_late_us", -1),
            ("bench-cycle19", "overruns", False),
            ("bench-cycle19", "max_elapsed_us", 5000),
            ("bench-cycle19", "max_delta_deg", float("nan")),
        ]:
            with (
                self.subTest(cmd=cmd, field=field),
                patch.dict(self.board[cmd], {field: value}),
            ):
                self.usb.reset_mock()
                self.n = 0
                r = self.verify()
                self.assertFalse(r["ok"])
                self.assertTrue((self.directory / r["report_file"]).exists())
                self.assertFalse(r["motion_permitted"])
                cmds = [c.args[0] for c in self.usb.command.call_args_list]
                self.assertFalse(any(c.startswith("solutions ") for c in cmds))
                self.assertEqual(
                    cmds.count("bench-cycle19"), int(cmd == "bench-cycle19")
                )

    def test_midrun_changes(self):
        def fail(cmd):
            r = self.answer(cmd)
            if self.n == 9 and cmd == "info":
                r["wrist_phase"] = "done"
            return r

        self.usb.command.side_effect = fail
        self.assertFalse(self.verify()["ok"])
        self.assertEqual(self.n, 9)
        self.assertEqual(
            sum(a.args[0] == "bench-cycle19" for a in self.usb.command.call_args_list),
            1,
        )

    def test_non_state_peaks_included(self):
        with patch.dict(
            self.board["axis 4"], {"velocity_rad_s": -0.047, "effort_nm": 0.13}
        ):
            r = self.verify()
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["peak_speed_rad_s"][3], 0.047)
        self.assertEqual(r["peak_effort_nm"][3], 0.13)

    def test_plan_fault_is_not_a_geometric_rejection(self):
        def answer(cmd):
            if cmd.startswith("plan-line "):
                return {"ok": False, "error": "can_read"}
            return self.answer(cmd)

        self.usb.command.side_effect = answer
        r = self.verify()
        self.assertFalse(r["ok"])
        self.assertFalse(r["motion_permitted"])
        self.assertEqual(
            sum(
                c.args[0].startswith("plan-line ")
                for c in self.usb.command.call_args_list
            ),
            1,
        )

    def test_workspace_changed_or_stale_port(self):
        before = self.ws.config()
        with patch.object(
            self.ws, "config", side_effect=[before, dict(before, revision="f" * 32)]
        ):
            r = self.verify()
            self.assertFalse(r["ok"])
            self.assertIn("区域", r["error"])

        def drop(cmd):
            r = self.answer(cmd)
            if self.n == 10 and cmd == "state":
                self.arm.usb = None
            return r

        self.usb.command.side_effect = drop
        self.n = 0
        self.assertFalse(self.verify()["ok"])
        self.assertEqual(self.n, 10)
