"""Host-only checks for the jog-v7 one-shot wrist panel."""

from unittest import TestCase
from unittest.mock import Mock, call, patch
from tempfile import TemporaryDirectory
from pathlib import Path
import numpy as np

from wrist_bench import WristUSB, preflight, run_once, STATION


class WristBenchTests(TestCase):
    def test_second_profile_needs_a_new_press_and_does_not_chain(self):
        usb = Mock()
        for level in (0, 3, True):
            with self.assertRaises(RuntimeError):
                WristUSB(usb, Mock(), Mock(), level=level)
        held = Mock(return_value=False)
        gate = WristUSB(usb, held, Mock(), level=2)
        with self.assertRaises(RuntimeError):
            gate.command("prepare 6 - 2")
        held.return_value = True
        with self.assertRaises(RuntimeError):
            gate.command("prepare 6 - 1")
        usb.command.assert_not_called()
        usb.command.side_effect = [
            {"phase": "ready"},
            {"phase": "run"},
            {"phase": "done"},
        ]
        gate.command("prepare 6 - 2")
        gate.command("pulse 1 1")
        gate.command("pulse 1 2")
        with self.assertRaises(RuntimeError):
            gate.command("prepare 6 - 2")
        self.assertEqual(usb.command.call_count, 3)

    def test_command_done_without_output_return(self):
        from bench_probe import response_text

        r = dict(
            target_deg=-0.5,
            moved=True,
            result=dict(axis=6, out_deg=-0.09338, back_deg=-0.06297, pm_deg=-0.43108),
        )
        text = response_text(r)
        self.assertIn("0.030°", text)
        self.assertIn("0.06°", text)
        self.assertIn("回程未确认", text)
        self.assertIn("去程未确认", response_text(dict(r, moved=False)))

    def test_no_pulse_after_release_or_retry(self):
        usb = Mock()
        held = Mock(return_value=True)
        gate = WristUSB(usb, held, Mock())
        for bad in (
            "profile 5 + 6",
            "prepare 6 + 1",
            "prepare 6 - 3",
            "homestp 3 + 2",
            "ack-fault",
            "pulse 5 1",
        ):
            with self.assertRaises(RuntimeError):
                gate.command(bad)
        usb.command.assert_not_called()
        usb.command.return_value = dict(phase="ready")
        gate.command("prepare 6 - 1")
        held.return_value = False
        usb.command.return_value = dict(phase="idle")
        gate.command("pulse 5 1")
        held.return_value = True
        for bad in ("pulse 5 2", "prepare 6 - 1"):
            with self.assertRaises(RuntimeError):
                gate.command(bad)
        self.assertEqual(
            usb.command.call_args_list, [call("prepare 6 - 1"), call("estop")]
        )

    @patch("wrist_bench.check_pose")
    @patch("wrist_bench.jog.inspect")
    def test_station_and_drive_checks(self, inspect, check):
        q = np.array([-92.67, -2.0, 11.05, 20.61, -8.08, -72.9])
        check.return_value = q
        usb, model = Mock(), Mock()
        axes = [
            dict(
                q_deg=x,
                drive_state=0,
                timeout_ticks=2000,
                mode_id=1,
                mapping_ok=True,
                speed_rad_s=0,
                id=j + 1,
            )
            for j, x in enumerate(q)
        ]
        info = dict(
            firmware="jog-v7",
            phase="idle",
            zone_revision=STATION,
            paired_xout=True,
            seq=0,
        )
        inspect.return_value = dict(axes=axes, info=info)
        self.assertEqual(preflight(usb, {"q_deg": q.tolist()}, model), q[5])
        self.assertEqual(model.path.call_count, 2)
        done = dict(
            info,
            phase="done",
            disabled=True,
            axis=6,
            reason="complete",
            failed_axis=0,
            advance=False,
        )
        ref = dict(q_deg=q.tolist(), phase="done")
        with patch.dict(info, done):
            self.assertEqual(preflight(usb, ref, model, level=2), q[5])
            self.assertAlmostEqual(
                model.path.call_args_list[-2].args[1][5], q[5] - 1.65
            )
            for change in (
                dict(disabled=False),
                dict(reason="cancelled"),
                dict(axis=4),
                dict(phase="fault"),
                dict(advance=True),
            ):
                with patch.dict(info, change), self.assertRaises(RuntimeError):
                    preflight(usb, ref, model, level=2)
        for change in (
            dict(timeout_ticks=0),
            dict(q_deg=33),
            dict(speed_rad_s=0.1),
            dict(drive_state=1),
            dict(mapping_ok=False),
        ):
            with patch.dict(axes[3], change), self.assertRaises(RuntimeError):
                preflight(usb, {"q_deg": q.tolist()}, model)
        for change in (dict(seq=1), dict(phase="ready"), dict(zone_revision="old")):
            with patch.dict(info, change), self.assertRaises(RuntimeError):
                preflight(usb, {"q_deg": q.tolist()}, model)
        usb.command.assert_not_called()

    @patch("wrist_bench.jog.USB")
    @patch("wrist_bench.preflight")
    @patch("wrist_bench.probe")
    def test_only_one_run(self, probe, preflight_check, usb):
        probe.return_value = dict(
            disabled=True,
            returned_within_0_15_deg=True,
            out_deg=-0.48,
            delta_deg=[0] * 6,
        )
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "once"
            ok, _ = run_once({}, path, Mock(), Mock(), Mock())
            self.assertTrue(ok)
            self.assertEqual(probe.call_args.kwargs["level"], 1)
            self.assertEqual(probe.call_args.kwargs["sign"], -1)
            self.assertIsInstance(probe.call_args.args[0], WristUSB)
            with self.assertRaises(FileExistsError):
                run_once({}, path, Mock(), Mock(), Mock())
        usb.return_value.port.close.assert_called_once()
        preflight_check.assert_called_once()
        probe.assert_called_once()
