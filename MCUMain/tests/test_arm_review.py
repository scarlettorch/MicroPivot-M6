"""Replay actual board queries in order. Never create a USB device."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from random import Random
from contextlib import redirect_stderr
from io import StringIO

import arm_review as ar
from j6_panel import Workcell
from model.generate import LIMIT_DEG
from planning import local_plan, numbers
from trace_path import sample_path
from twin_workspace import BARE, save_zones
from tools import arm_board_preview
from verify_arm import _fk


class Replay:
    def __init__(self, archive="arm-review-20261223.json"):
        self.log = []
        self.port = self
        self.in_waiting = 0
        self.record = json.loads((ar.ROOT / "docs" / archive).read_text())
        self.scans = iter(self.record["scans"])
        self.plans = {}
        for row in self.record["evidence"]:
            for verb in ("solutions", "plan-line"):
                if verb in row:
                    self.plans[verb + " " + numbers(row["goal"])] = row[verb]

    def command(self, cmd):
        self.log.append(cmd)
        if cmd == "info":
            return self.record["info"]
        if cmd == "wrist-result":
            return self.record.get("wrist_result", self.record.get("result"))
        if cmd.startswith("wrist-trace "):
            return self.record["trace"][int(cmd.split()[1])]
        if cmd == "state":
            self.scan = next(self.scans)
            return self.scan["state"]
        if cmd.startswith("axis "):
            return self.scan["axes"][int(cmd.split()[1]) - 1]
        if cmd == "lift-audit":
            return {
                k: v
                for k, v in self.record["lift_audit"].items()
                if k != "gravity_model_error_nm"
            }
        return self.plans[cmd]


class ReviewTests(unittest.TestCase):
    def setUp(self):
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        file = Path(tmp) / "cell.json"
        save_zones(
            file,
            dict(
                bounds=dict(min=[-500] * 3, max=[500] * 3),
                margin_mm=5,
                tool_radius_mm=0,
                keepouts=[],
            ),
        )
        self.cell = Workcell(file)
        self.usb = Replay()
        self.report = {}

    def run_review(self):
        ar.review(self.usb, self.cell, self.report)

    def test_board_wide_preview(self):
        port = Replay("arm-preview-40-20261223.json")
        result = arm_board_preview.read(port, self.cell)
        self.assertFalse(result["actuation"])
        self.assertFalse(result["motion_permitted"])
        self.assertEqual(result["evidence"], port.record["evidence"])
        self.assertEqual(port.log.count("axis 6"), 2)
        self.assertEqual(port.log[-2:], ["info", "wrist-result"])
        self.assertEqual(len(port.plans), 7)
        poses = result["independent_previews"]
        self.assertEqual(poses["vertical"]["error"], "ik_failed")
        self.assertAlmostEqual(poses["vertical"]["reach"]["excess_mm"], 1.785685, places=5)
        for goal in ("up", "turned", "home"):
            self.assertEqual(poses[goal]["solutions"], 4)
            self.assertTrue(poses[goal]["line_ok"])
            self.assertTrue(poses[goal]["zone_check"]["ok"])
        self.assertEqual(poses["turned"]["goal"][:5], poses["up"]["goal"][:5])
        self.assertAlmostEqual(poses["turned"]["goal"][5] - poses["up"]["goal"][5], 40)
        port = Replay("arm-preview-40-20261223.json")
        port.record["scans"][1]["axes"][0]["drive_state"] = 1
        with self.assertRaisesRegex(ValueError, "J1"):
            arm_board_preview.read(port, self.cell)

    def test_replay_disabled_fault_and_same_xyz(self):
        self.run_review()
        self.assertTrue(self.report["review_complete"])
        self.assertEqual(self.report["info"]["wrist_phase"], "fault")
        self.assertEqual(self.report["wrist_result"]["reason"], "response_unresolved")
        self.assertEqual(self.usb.log.count("state"), 2)
        self.assertEqual(self.usb.log.count("axis 6"), 2)
        self.assertEqual(self.usb.log[-2:], ["info", "wrist-result"])
        self.assertEqual(self.report["trace"], self.usb.record["trace"])
        self.assertLess(self.report["lift_audit"]["gravity_model_error_nm"], 0.00001)
        plans = self.report["plans"]
        self.assertEqual(len(plans), 8)
        self.assertTrue(all(p["goal"][:3] == plans[1]["goal"][:3] for p in plans[1:]))
        self.assertEqual(
            [p["line_ok"] for p in plans], [True] * 4 + [False] * 2 + [True] * 2
        )
        down, near, feasible, farther = plans[-4:]
        self.assertEqual(down["error"], "ik_failed")
        self.assertAlmostEqual(down["reach"]["excess_mm"], 13.30998, places=4)
        self.assertEqual((near["solutions"], near["error"]), (4, "line_failed"))
        self.assertIsNone(near["zone_check"])
        self.assertTrue(feasible["zone_check"]["ok"])
        self.assertAlmostEqual(farther["reach"]["from_down_deg"], 15)
        self.assertEqual(self.report["evidence"], self.usb.record["evidence"])

    def test_radial_midpoints_and_unreachable_down(self):
        record = self.usb.record
        state = record["scans"][0]["state"]
        down, radial = record["evidence"][4:6]
        seed = radial["solutions"]["start_deg"]
        self.assertEqual(radial["plan-line"]["error"], "line_failed")
        plan = local_plan(state, seed, "plan-line", radial["goal"])
        self.assertFalse(plan["actuation"])
        trace = sample_path(seed, BARE, "line", radial["goal"])
        self.assertEqual((plan["segments"], trace["segments"]), (6, 6))
        self.assertAlmostEqual(plan["duration_s"], trace["duration_s"], delta=0.001)
        ar.check_pose(trace["end_tcp"], radial["goal"], 0.011)
        self.assertEqual(
            local_plan(state, seed, "solutions", down["goal"])["error"], "ik_failed"
        )
        with self.assertRaisesRegex(ValueError, "line_failed"):
            sample_path(seed, BARE, "line", down["goal"])

    def test_terminal_gate(self):
        for field, key, value, n in (
            ("info", "wrist_phase", "active", 1),
            ("info", "wrist_trace", False, 1),
            ("info", "estop", False, 1),
            ("wrist_result", "disabled", False, 2),
            ("wrist_result", "reason", "feedback", 2),
        ):
            with self.subTest(field=field, key=key):
                self.usb = Replay()
                self.usb.record[field][key] = value
                with self.assertRaises(ValueError):
                    self.run_review()
                self.assertEqual(len(self.usb.log), n)

    def test_bad_trace_or_feedback_no_plans(self):
        for problem in (
            "peak",
            "timeout",
            "powered",
            "axis",
            "velocity",
            "gravity",
            "sign",
        ):
            with self.subTest(problem=problem):
                self.usb = Replay()
                self.report = {}
                data = self.usb.record
                a = data["scans"][0]["axes"][0]
                audit = data["lift_audit"]
                if problem == "peak":
                    data["wrist_result"]["peak_deg"] += 0.01
                if problem == "timeout":
                    a["timeout_ticks"] = 0
                if problem == "powered":
                    a["drive_state"] = 1
                if problem == "axis":
                    a["id"] = 2
                if problem == "velocity":
                    a["velocity_rad_s"] = 1
                if problem == "gravity":
                    audit["estimated_free_arm_nm"][1] += 0.1
                if problem == "sign":
                    audit["pm_delta_deg"][4] *= -1
                with self.assertRaises(ValueError):
                    self.run_review()
                self.assertFalse(set(self.usb.log) & set(self.usb.plans))
                self.assertFalse(self.report.get("review_complete"))

    def test_changed_terminal(self):
        original = self.usb.command

        def changed(cmd):
            r = original(cmd)
            if cmd == "wrist-result" and self.usb.log.count("state") == 2:
                return dict(r, last_deg=0)
            return r

        self.usb.command = changed
        with self.assertRaisesRegex(ValueError, "主控状态"):
            self.run_review()
        self.assertFalse(self.report.get("review_complete"))

    def test_panel_match_and_record(self):
        result = self.usb.record["wrist_result"]
        self.usb.close = Mock()
        panel_file = Path("wrist-test.json")
        with (
            tempfile.TemporaryDirectory() as d,
            patch.object(ar, "ROOT", Path(d)),
            patch.object(ar, "USB", return_value=self.usb) as opened,
        ):
            path, result_report = ar.collect(
                self.cell, expected=result, panel_report=panel_file
            )
            self.assertTrue(result_report["review_complete"])
            self.assertEqual(json.loads(path.read_text())["panel_report"], panel_file.name)
            self.usb.close.assert_called_once()
            opened.assert_called_once_with(str(ar.WRIST_DEVICE))
        self.usb.log.clear()
        with self.assertRaisesRegex(ValueError, "面板记录"):
            ar.review(self.usb, self.cell, {}, expected=dict(result, trial="hold"))
        self.assertEqual(self.usb.log, ["info", "wrist-result"])

    def test_hold_export_with_later_disabled_scans(self):
        capture = json.loads(
            (ar.ROOT / "docs/j6-trace-hold-20261223.json").read_text()
        )
        trace = capture["trace"]
        self.usb.record.update(
            info=trace["info"], wrist_result=trace["result"], trace=trace["samples"]
        )
        ar.review(
            self.usb,
            self.cell,
            self.report,
            expected=dict(capture["panel"]["result"], trial="hold"),
        )
        self.assertTrue(self.report["review_complete"])
        self.assertEqual(len(self.report["trace"]), 60)
        self.assertEqual(self.report["info"]["wrist_phase"], "held")

    def test_total_budget(self):
        with (
            patch("arm_review.time.monotonic", side_effect=[0, 0, 0.01, 5.1]),
            self.assertRaisesRegex(ValueError, "复核超时"),
        ):
            self.run_review()
        self.assertEqual(self.usb.log, ["info"])

    def test_no_control_or_device_override(self):
        fake = Mock()
        fake.port.in_waiting = 0
        for cmd in (
            "axis 0",
            "axis 7",
            "estop",
            "reset-estop",
            "wrist-hold 1 1",
            "wrist-check-off",
            "wrist-prepare hold",
            "wrist-prepare jog",
            "set-timeout-100ms",
            "tool 0",
            "plan-line 1 2 3 4 5 6\r",
            "solutions 0 0 0 0 0 nan",
            "axis 1\nreset-estop",
        ):
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                ar.ReadOnly(fake).command(cmd)
        fake.command.assert_not_called()
        with (
            patch("arm_review.USB") as usb,
            redirect_stderr(StringIO()),
            self.assertRaises(SystemExit),
        ):
            ar.main(["--device", "other"])
        usb.assert_not_called()

    def test_bound_includes_bare_fk(self):
        rng = Random(20261223)
        for _ in range(180):
            q = [rng.uniform(-v, v) for v in LIMIT_DEG]
            self.assertLess(ar.reach_bound(_fk(q))["excess_mm"], 0.0002)
