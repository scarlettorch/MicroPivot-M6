"""No device access. Supply every reply, including both terminal snapshots."""

from contextlib import redirect_stderr
from io import StringIO
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import wrist_trace as trace


class Fake:
    def __init__(self, trial="jog", phase="fault", count=2):
        self.port = self
        self.closed = False
        self.in_waiting = 0
        self.commands = []
        info = dict(
            ok=True,
            source="can_readonly",
            api=9,
            firmware="wrist-v13",
            actuation=True,
            wrist_axis=6,
            wrist_phase=phase,
            wrist_trace=True,
            bitrate=1000000,
            heartbeat_ms=750,
            timeout_setup=True,
            bench_cycle19=True,
            bus_error=0,
            estop=True,
        )
        result = dict(
            ok=True,
            source="wrist",
            phase=phase,
            trial=trial,
            seq=0,
            disabled=True,
            reason="deadline" if phase == "fault" else "complete",
            peak_deg=0.0086,
            last_deg=-0.01192,
            peak_nm=0.01221,
        )
        samples = [
            dict(
                ok=True,
                source="wrist_trace",
                actuation=False,
                trial=trial,
                count=count,
                index=i,
                t_us=i * 5000 + 400,
                target_code=30250 + i,
                pm0_rad=-0.960,
                xout0_rad=-0.949,
                mit_rad=-0.961 if i else -0.958,
                xout_rad=-0.946 if i else -0.953,
                torque_nm=-0.01221,
            )
            for i in range(count)
        ]
        self.replies = [info, result, *samples, info.copy(), result.copy()]

    def command(self, command):
        if self.closed:
            raise AssertionError("reused closed USB")
        self.commands.append(command)
        reply = self.replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        return reply

    def close(self):
        self.closed = True


class TestTrace(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        root = patch.object(trace, "ROOT", self.root)
        root.start()
        self.addCleanup(root.stop)
        usb = patch.object(trace, "USB")
        self.usb = usb.start()
        self.addCleanup(usb.stop)

    def read(self, fake):
        self.usb.return_value = fake
        path = trace.export()
        self.assertTrue(fake.closed)
        self.assertEqual(path.parent, self.root / "build/readings")
        return json.loads(path.read_text(encoding="utf-8"))

    def reject(self, fake, calls):
        self.usb.return_value = fake
        with self.assertRaises((ValueError, TimeoutError)):
            trace.export()
        self.assertTrue(fake.closed)
        self.assertEqual(len(fake.commands), calls)
        self.assertFalse(list(self.root.rglob("*.json")))

    def test_response_requires_pm_readback(self):
        for invalid in (None, True, float("inf"), -0.88):
            fake = Fake()
            fake.replies[0]["wrist_encoding"] = trace.RESPONSE_ENCODING
            if invalid is not None:
                fake.replies[2]["pm_rad"] = invalid
            self.reject(fake, 3)
        fake = Fake()
        for info in (fake.replies[0], fake.replies[-2]):
            info["wrist_encoding"] = trace.RESPONSE_ENCODING
        for row in fake.replies[2:4]:
            row["pm_rad"] = row["mit_rad"]
        peaks = self.read(fake)["peaks_deg"]
        self.assertEqual(peaks["mit_from_pm0"], peaks["pm_from_pm0"])

    def test_partial_fault_diagnostic_only(self):
        fake = Fake()
        report = self.read(fake)
        self.usb.assert_called_once_with(str(trace.WRIST_DEVICE))
        self.assertEqual(
            fake.commands,
            [
                "info",
                "wrist-result",
                "wrist-trace 0",
                "wrist-trace 1",
                "info",
                "wrist-result",
            ],
        )
        self.assertEqual(report["result"]["phase"], "fault")
        self.assertIs(report["motion_permitted"], False)
        self.assertIs(report["actuation"], False)
        self.assertNotIn("ok", report)
        peaks = report["peaks_deg"]
        self.assertAlmostEqual(peaks["mit_from_pm0"]["negative"], math.degrees(-0.001))
        self.assertAlmostEqual(peaks["mit_from_pm0"]["positive"], math.degrees(0.002))
        self.assertAlmostEqual(peaks["xout_from_xout0"]["negative"], math.degrees(-0.004))
        self.assertAlmostEqual(peaks["xout_from_xout0"]["positive"], math.degrees(0.003))
        self.assertAlmostEqual(
            peaks["target_from_pm0"]["positive"], math.degrees(30251 * 25 / 65535 - 12.5 + 0.96)
        )

    def test_full_trials_and_unresolved_response(self):
        for trial, phase, n in (("hold", "held", 60), ("jog", "done", 160), ("jog", "fault", 160)):
            with self.subTest(phase=phase):
                fake = Fake(trial, phase, n)
                if phase == "fault":
                    fake.replies[1]["reason"] = fake.replies[-1]["reason"] = "response_unresolved"
                report = self.read(fake)
                self.assertEqual(len(report["samples"]), n)
                self.assertEqual(fake.commands[2:-2], [f"wrist-trace {i}" for i in range(n)])
                self.assertIs(report["motion_permitted"], False)

    def test_refuse_wrong_or_busy_device(self):
        for key, value in (
            ("wrist_trace", None),
            ("wrist_trace", 1),
            ("actuation", False),
            ("estop", False),
            ("bus_error", 1),
            ("bus_error", False),
            ("firmware", "other"),
            ("wrist_axis", 1),
            ("wrist_phase", "locked"),
            ("wrist_phase", "active"),
            ("wrist_phase", "ready"),
        ):
            with self.subTest(key=key, value=value):
                fake = Fake()
                fake.replies[0][key] = value
                self.reject(fake, 1)

    def test_refuse_unconfirmed_or_inconsistent_results(self):
        for key, value in (
            ("disabled", False),
            ("disabled", 1),
            ("seq", False),
            ("seq", 1),
            ("phase", "done"),
            ("trial", "unknown"),
            ("reason", "complete"),
            ("reason", "disable_unconfirmed"),
            ("peak_nm", math.nan),
        ):
            with self.subTest(key=key, value=value):
                fake = Fake()
                fake.replies[1][key] = value
                self.reject(fake, 2)
        self.reject(Fake("jog", "held"), 2)
        self.reject(Fake("hold", "done"), 2)

    def test_refuse_invalid_samples_without_retry(self):
        for key, value in (
            ("ok", False),
            ("actuation", 0),
            ("source", "wrist"),
            ("trial", "hold"),
            ("count", True),
            ("count", 0),
            ("count", 161),
            ("index", False),
            ("index", 1),
            ("t_us", -1),
            ("t_us", 1.5),
            ("target_code", 65536),
            ("target_code", -1),
            ("pm0_rad", True),
            ("mit_rad", math.inf),
            ("xout_rad", "0"),
            ("torque_nm", None),
        ):
            with self.subTest(key=key, value=value):
                fake = Fake()
                fake.replies[2][key] = value
                self.reject(fake, 3)
        self.reject(Fake("jog", "done", 159), 3)
        incomplete = Fake("jog", "fault", 159)
        incomplete.replies[1]["reason"] = "response_unresolved"
        self.reject(incomplete, 3)
        self.reject(Fake("hold", "fault", 61), 3)
        for reply in ({"ok": False, "error": "trace_unavailable"}, TimeoutError(), None):
            fake = Fake()
            fake.replies[2] = reply
            self.reject(fake, 3)

    def test_refuse_mixed_records_and_late_changes(self):
        for key, value in (
            ("count", 3),
            ("index", 0),
            ("t_us", 400),
            ("t_us", 399),
            ("pm0_rad", -0.955),
            ("xout0_rad", -0.954),
        ):
            with self.subTest(key=key):
                fake = Fake()
                fake.replies[3][key] = value
                self.reject(fake, 4)
        fake = Fake()
        fake.replies[-2]["bench_six"] = False
        self.reject(fake, 6)
        fake = Fake()
        fake.replies[-1]["last_deg"] = 0.01
        self.reject(fake, 6)
        fake = Fake()
        fake.in_waiting = 1
        self.reject(fake, 0)

    def test_query_allowlist_and_extra_fields(self):
        fake = Fake()
        for command in ("estop", "wrist-prepare jog", "wrist-trace -1", "wrist-trace 160"):
            with self.assertRaises(ValueError):
                trace.query(fake, command)
        self.assertFalse(fake.commands)
        fake.replies[2]["extra"] = math.nan
        self.reject(fake, 3)

    def test_no_port_override_or_automatic_retry(self):
        with redirect_stderr(StringIO()):
            with self.assertRaises(SystemExit):
                trace.main(["--device", "other"])
            self.usb.assert_not_called()
            self.usb.side_effect = OSError("busy")
            self.assertEqual(trace.main([]), 1)
            self.usb.assert_called_once_with(str(trace.WRIST_DEVICE))


if __name__ == "__main__":
    unittest.main()
