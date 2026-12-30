"""Run the actual controller and host planner with simulated CAN, never USB."""

import json
from pathlib import Path
from contextlib import redirect_stdout
from io import StringIO
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from tests.test_jog_firmware import build_mock
from home_panel import (
    ORIGIN,
    OFFSETS,
    RESUME,
    STAGE,
    TOL,
    Check,
    HeldUSB,
    Hold,
    HomeUSB,
    entry_issues,
    choose,
    preview_plan,
    validate_leg,
    controller_ok,
    run_steps,
    stop_message,
)
import jog


class TestHome(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.exe = build_mock(Path(cls.tmp.name))
        cls.model = Check()

    def sim(self, q=ORIGIN, offsets=OFFSETS, command="--home"):
        p = subprocess.Popen(
            [str(self.exe), command],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        p.stdin.write(
            " ".join(str(v) for pair in zip(q, offsets, strict=True) for v in pair)
            + "\n"
        )
        p.stdin.flush()
        return p

    def test_panel_to_firmware_and_archive(self):
        """Synthetic USB pipe only, including release between legs and explicit restart."""

        class Sim:
            def command(self, line):
                p.stdin.write(line + "\n")
                p.stdin.flush()
                return json.loads(p.stdout.readline())

        class SimTime:
            now = 0.0

            def monotonic(self):
                return self.now

            def sleep(self, t):
                self.now += t

        from home_panel import capture_still

        with (
            self.sim(command="--home-usb") as p,
            tempfile.TemporaryDirectory() as tmp,
            patch("bench_feedback.time", SimTime()),
            patch("jog.time", SimTime()),
            patch("encoder_log.ARCHIVE", Path(tmp) / "encoders"),
            redirect_stdout(StringIO()),
        ):
            usb = Sim()
            pre = capture_still(usb, Path(tmp), "start")
            info = jog.ask(usb, "info")
            n = 0
            for i in range(2):
                dest = Path(tmp) / f"attempt-{i}"
                dest.mkdir()
                hold = Mock()
                hold.check.return_value = True

                def notify(text, q):
                    if i == 0 and "正在复查下一段" in text:
                        hold.check.return_value = False
                        hold.reason = "鼠标左键已松开"

                done, pre, n, info = run_steps(
                    usb, pre, dest, hold, notify, self.model, info, n
                )
                self.assertEqual(done, bool(i))
                if not i:
                    self.assertEqual(n, 1)
                self.assertEqual(pre["drive_state"], [0] * 6)
            self.assertEqual(n, 39)
            self.assertEqual(len(list((Path(tmp) / "encoders").glob("*/trace.csv"))), n)
            p.stdin.close()
            self.assertEqual(p.wait(timeout=5), 0)

    def send(self, p, step, mode=0):
        p.stdin.write(f"{step[0]} {step[1]} {mode}\n")
        p.stdin.flush()
        line = p.stdout.readline()
        self.assertTrue(line)
        return json.loads(line)

    @patch("j5_panel.clock")
    def test_refresh_while_archiving_only(self, clock):
        hold = Hold()
        hold.fresh = 1.0
        gate = HomeUSB(Mock(), hold, Mock(), (2, 3))
        with self.assertRaises(RuntimeError):
            gate.begin_archive()
        clock.return_value = 1.005
        gate.usb.command.return_value = {"phase": "ready"}
        gate.command("homestp 2 + 3")
        gate.usb.command.return_value = {"phase": "done", "disabled": True}
        gate.command("pulse 1 1")
        gate.begin_archive()
        clock.return_value = 1.076
        self.assertTrue(hold.check(refresh=True))
        with self.assertRaises(RuntimeError):
            gate.command("pulse 1 2")
        clock.return_value = 1.15
        self.assertFalse(hold.check())
        hold.saving_disabled_trace(False)
        self.assertFalse(hold.check(refresh=True))

    def test_closed_loop_with_quantized_positions(self):
        steps, nominal, clearance = preview_plan(ORIGIN, self.model)
        self.assertGreater(clearance, 30)
        self.assertLessEqual(max(abs(STAGE - nominal)), TOL)
        self.assertEqual(steps[0], (2, 3))
        q = ORIGIN
        axes = set()
        with self.sim() as p:
            for n in range(80):
                step = choose(q)
                if step is None:
                    break
                a, k = step
                axes.add(a)
                ready = self.send(p, step)
                self.assertEqual(ready.get("phase"), "ready", ready)
                self.assertEqual(ready["duration_ms"], jog.home_duration(a, k))
                result = p.stdout.readline()
                self.assertLess(len(result), 970)
                info = json.loads(result)
                self.assertEqual(info["reason"], "complete", info)
                controller_ok(info)
                after = json.loads(p.stdout.readline())
                self.assertEqual(after["drive_state"], [0] * 6)
                end = np.array(after["q_deg"])
                self.model.path(q, end)
                row = dict(
                    result=info,
                    after=after,
                    complete=True,
                    moved=True,
                    encoder_log="mock",
                )
                validate_leg((q, q - OFFSETS), (end, end - OFFSETS), step, row)
                self.assertLessEqual(
                    info["cycles"], jog.encoder_log.trace_capacity(info)
                )
                q = end
            else:
                self.fail("no convergence")
            self.assertEqual(axes, {2, 3, 4, 5})
            self.assertLessEqual(max(abs(STAGE - q)), TOL)
            print(f"CAN simulation: {n} legs, {q.tolist()}", flush=True)
            p.stdin.close()
            self.assertEqual(p.wait(timeout=5), 0)

    def test_restart_at_measured_stop(self):
        q = RESUME
        offsets = OFFSETS + [0.05977, 0.05260, -0.01839, 0.21642, -0.64761, 0.00739]
        with self.sim(q, offsets) as p:
            for n in range(80):
                step = choose(q)
                if step is None:
                    break
                self.assertTrue(self.send(p, step)["ok"])
                result = json.loads(p.stdout.readline())
                controller_ok(result)
                end = np.array(json.loads(p.stdout.readline())["q_deg"])
                self.model.path(q, end)
                q = end
            self.assertLessEqual(max(abs(q - STAGE)), TOL)
            print(f"Restart simulation: {n} legs, {q.tolist()}", flush=True)
            p.stdin.close()
            self.assertEqual(p.wait(timeout=5), 0)

    def test_firmware_rejects_overshoot_and_invalid_starts(self):
        for q, offsets in [
            (STAGE, OFFSETS),
            (ORIGIN + [0, 5, 0, 0, 0, 0], OFFSETS),
            (ORIGIN, OFFSETS + [0, 0, 0, 0, -2.1, 0]),
            (ORIGIN + [1, 0, 0, 0, 0, 0], OFFSETS),
        ]:
            with self.sim(q, offsets) as p:
                self.assertFalse(self.send(p, (2, 3))["ok"])
                self.assertEqual(p.wait(timeout=5), 2)

    def test_passive_wrist_confirmation(self):
        for code in range(4, 11):
            with self.sim() as p:
                self.assertTrue(self.send(p, (3, 4), code)["ok"])
                info = json.loads(p.stdout.readline())
                self.assertTrue(info["disabled"])
                self.assertEqual(info["speed_axis"], 5)
                if code == 4:
                    self.assertEqual(info["reason"], "complete")
                    self.assertAlmostEqual(info["other_speed"], 0.05128, places=5)
                    self.assertTrue(json.loads(p.stdout.readline())["ok"])
                    p.stdin.close()
                    self.assertEqual(p.wait(timeout=5), 0)
                else:
                    self.assertEqual(info["phase"], "fault")
                    self.assertEqual(
                        info["reason"], "effort" if code == 8 else "velocity", code
                    )
                    self.assertEqual(p.wait(timeout=5), 1)

    def test_faults_latch(self):
        for mode in (1, 2, 3):
            with self.sim() as p:
                self.assertTrue(self.send(p, (2, 3), mode)["ok"])
                info = json.loads(p.stdout.readline())
                self.assertEqual(info["phase"], "fault")
                self.assertTrue(info["disabled"])
                self.assertIn(
                    info["reason"], ("cancelled", "no_progress", "command_effort")
                )
                self.assertEqual(p.wait(timeout=5), 1)

    def test_disabled_wrist_is_not_proof_of_rest(self):
        state = dict(
            info=dict(phase="fault", axis=3, failed_axis=5),
            axes=[dict(id=i + 1, speed_rad_s=0, drive_state=0) for i in range(6)],
        )
        state["axes"][4]["speed_rad_s"] = -0.54945
        self.assertIn("J5 仍有速度反馈", stop_message(state, "velocity"))
        state["axes"][4]["speed_rad_s"] = 0.00733
        self.assertIn("核对断力保持", stop_message(state, "velocity"))
        with self.assertRaises(RuntimeError):
            choose([-92.899, 38.013, 59.963, 2.837, 63.552, -92.277])

    def test_explain_different_start_without_scheduling_a_step(self):
        q = [-92.65966, -2.00737, 11.04510, 20.63804, -8.07156, -73.05170]
        issues = entry_issues(q)
        self.assertEqual(len(issues), 5)
        self.assertIn("J6 固定轴距目标 -19.39°", issues)
        self.assertIn("J4 需反向 15.31°", issues)
        with self.assertRaisesRegex(RuntimeError, "J6.*J4"):
            choose(q)
        self.assertEqual(entry_issues(ORIGIN), [])
        self.assertEqual(entry_issues(RESUME), [])
        self.assertEqual(
            entry_issues(ORIGIN + [0, 0, 0, 2.1, 0, 0]), ["当前姿态超出分段复位路径"]
        )

    def test_planner_and_gate(self):
        self.assertIsNone(choose(STAGE))
        for q in (
            np.zeros(6),
            ORIGIN + [0, 0, 0, 0, 0, 1],
            np.full(6, np.nan),
            STAGE + [0, 0, 3, 0, 0, 0],
        ):
            with self.assertRaises(RuntimeError):
                choose(q)
        for step in ((1, 1), (2, 4), (3, 6), (4, 3), (5, 6), (6, 2)):
            with self.assertRaises(RuntimeError):
                jog.home_duration(*step)
        usb = Mock()
        held = Mock(return_value=True)
        gate = HeldUSB(usb, held, Mock(), home_step=(3, 4))
        for bad in ("profile 5 + 6", "homestp 3 + 5", "pulse 1 1", "ack-fault"):
            with self.assertRaises(RuntimeError):
                gate.command(bad)
        usb.command.assert_not_called()
        usb.command.return_value = {"phase": "ready"}
        gate.command("homestp 3 + 4")
        held.return_value = False
        usb.command.return_value = {"phase": "idle"}
        gate.command("pulse 1 1")
        usb.command.assert_called_with("estop")
        held.return_value = True
        with self.assertRaises(RuntimeError):
            gate.command("pulse 1 2")
        usb.command.assert_called_with("estop")

    @patch("home_panel.jog.trial")
    def test_no_press(self, trial):
        hold = Mock()
        hold.check.return_value = False
        with self.assertRaises(RuntimeError):
            run_steps(Mock(), {}, None, hold, Mock(), self.model, {})
        trial.assert_not_called()
