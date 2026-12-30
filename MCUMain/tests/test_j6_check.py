"""Exercise the J6-only image and the attended desktop path on synthetic CAN."""

import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from approach import Check
from bench_feedback import capture
import j6_cable
import jog
from tests.test_jog_firmware import build_mock
from wrist_bench import preflight, run_once, WristUSB


class Clock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt


class J6Check(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.exe = build_mock(Path(tmp.name), j6_check=True)
        cls.model = Check()

    def bus(self, start=-73.0535965, scenario="--home-usb"):
        p = self.enterContext(
            subprocess.Popen(
                [self.exe, scenario],
                text=True,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                bufsize=1,
            )
        )

        def finish():
            p.stdin.close()
            self.assertEqual(p.wait(timeout=3), 0)

        self.addCleanup(finish)
        p.stdin.write(
            f"-92.616 -.19351 -1.96826 -.05347 11.046 .2696 20.64076 .75948 "
            f"-8.05862 -.14549 {start} -.36593\n"
        )

        def command(line):
            p.stdin.write(line + "\n")
            p.stdin.flush()
            return json.loads(p.stdout.readline())

        return Mock(command=Mock(side_effect=command))

    def test_roundtrip(self):
        bus = self.bus()
        clock = Clock()
        tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.enterContext(patch("bench_feedback.time", clock))
        self.enterContext(patch("jog.time", clock))
        self.enterContext(patch("encoder_log.ARCHIVE", tmp / "traces"))
        self.enterContext(patch("jog.USB", return_value=bus))
        ref = capture(bus)
        self.assertTrue(ref["observation"]["j6_check"])
        with self.assertRaises(RuntimeError):
            jog.trial(bus, 6, -1, 2)
        with self.assertRaises(RuntimeError):
            preflight(bus, ref, self.model, level=2)
        self.assertAlmostEqual(
            preflight(bus, ref, self.model, level=2, cable_test=True),
            -73.0536,
            places=3,
        )
        self.assertTrue(
            all(
                c.args[0].split()[0] in ("info", "axis", "state")
                for c in bus.command.call_args_list
            )
        )
        ok, status = run_once(
            ref, tmp / "one", lambda: True, Mock(), self.model, level=2, cable_test=True
        )
        self.assertTrue(ok, status)
        summary = json.loads((tmp / "one/assessment.json").read_text())
        self.assertTrue(summary["disabled"])
        self.assertEqual(summary["cycles"], 590)
        self.assertAlmostEqual(summary["out_deg"], -1, delta=0.03)
        self.assertLess(abs(summary["delta_deg"][5]), 0.03)
        after = json.loads((tmp / "one/after.json").read_text())
        self.assertAlmostEqual(
            summary["remaining_stage_deg"] + after["q_deg"][5], j6_cable.STAGE_DEG
        )
        self.assertNotEqual(
            summary["remaining_home_deg"], summary["remaining_stage_deg"]
        )
        self.assertFalse(bus.command("cable-test")["ok"])
        self.assertFalse(bus.command("ack-fault")["ok"])

    def test_desk_checks_cable_with_jog_snapshot(self):
        from motion_desk import validate
        from approach import SYNC_STAGE

        clock = Clock()
        with patch("bench_feedback.time", clock), patch("jog.time", clock):
            snap = capture(self.bus())
        with self.assertRaisesRegex(RuntimeError, "J6 限位"):
            validate(snap, 1, [-88, 50, 110, 2, 61, -92.44], 10, 1, 0)
        result, _ = validate(snap, 2, [], 10, 1, 0)
        run = result["with_gravity_model"]
        self.assertTrue(run["completed"] and run["cable_limited"])
        self.assertAlmostEqual(run["moves"][1]["goal_deg"][5], SYNC_STAGE[5], places=4)

    def test_only_allowed_request_and_release_before_first_pulse(self):
        bus = self.bus()
        for request in (
            "prepare 6 - 2",
            "prepare 5 + 3",
            "wrist-trim",
            "wrist-home",
            "advance 3 + 2",
            "profile 5 + 6",
            "set-timeout-100ms",
            "ack-fault",
        ):
            self.assertFalse(bus.command(request)["ok"])
        hold = Mock(return_value=True)
        gate = WristUSB(bus, hold, Mock(), level=2, cable_test=True)
        ready = gate.command("cable-test")
        self.assertEqual(ready["phase"], "ready")
        hold.return_value = False
        self.assertEqual(gate.command(f"pulse {ready['token']} 1")["phase"], "idle")
        self.assertEqual(bus.command.call_args.args, ("estop",))
        self.assertEqual(jog.state(bus)["drive_state"], [0] * 6)

    def test_wrong_start(self):
        for angle in (-73.061 + 0.26, -93.061, -53.061, 0):
            bus = self.bus(angle)
            self.assertFalse(bus.command("cable-test")["ok"])
            self.assertEqual(jog.state(bus)["drive_state"], [0] * 6)

    def test_heartbeat_loss_stop_and_unconfirmed_disable(self):
        for scenario in ("--j6-loss", "--j6-stop", "--j6-no-fd"):
            with self.subTest(scenario=scenario):
                bus = self.bus(scenario=scenario)
                token = bus.command("cable-test")["token"]
                end = bus.command(f"pulse {token} 1")
                self.assertEqual(end["phase"], "fault")
                self.assertFalse(bus.command("ack-fault")["ok"])
                self.assertFalse(bus.command("cable-test")["ok"])
                if scenario == "--j6-no-fd":
                    self.assertFalse(end["disabled"])
                    self.assertEqual(end["reason"], "disable_unconfirmed")
                    self.assertFalse(bus.command("state")["ok"])
                else:
                    self.assertTrue(end["disabled"])
                    self.assertLessEqual(end["cycles"], 8)
                    self.assertEqual(jog.state(bus)["drive_state"], [0] * 6)
