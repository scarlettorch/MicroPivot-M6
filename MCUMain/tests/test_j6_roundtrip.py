"""Offline archive replay only. No device communication."""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import math
from pathlib import Path
import unittest

from tools import j6_roundtrip as rt


DOCS = Path(__file__).resolve().parents[1] / "docs"
ARCHIVE = DOCS / "arm-review-20261223.json"


def archive():
    return json.loads(ARCHIVE.read_text(encoding="utf-8"))


def synthetic(xout, pm=None):
    """Known nearest-position record with feedback specified in degrees."""
    d = archive()
    d["info"]["wrist_encoding"] = rt.PM_ENCODING if pm else "nearest-p-v1"
    peak = 0.0
    for i, row in enumerate(d["trace"]):
        t = min(i, 160 - i) / 80
        origin = row["pm0_rad"]
        target = origin + math.radians(0.15 * t * t * (3 - 2 * t))
        row["target_code"] = round((target + 12.5) * 65535 / 25)
        row["xout_rad"] = row["xout0_rad"] + math.radians(xout(i))
        row["mit_rad"] = origin + math.radians(xout(i))
        if pm:
            row["pm_rad"] = origin + math.radians(pm(i))
        peak = max(peak, xout(i))
    phase = "done" if peak >= 0.06 else "fault"
    d["info"]["wrist_phase"] = phase
    d["wrist_result"].update(
        phase=phase, reason="complete" if phase == "done" else "response_unresolved",
        peak_deg=peak, last_deg=xout(159),
    )
    return d


def ramp(i):
    return 0.12 * min(i, 160 - i) / 80


class TestRoundTrip(unittest.TestCase):
    def test_old_unresolved_full_trace(self):
        s = rt.analyze(archive())
        self.assertEqual(s["verified_frames"], 160)
        self.assertEqual(s["controller_reason"], "response_unresolved")
        self.assertIsNone(s["xout_pm_both_legs"])
        self.assertFalse(s["motion_permitted"])
        self.assertFalse(s["actuation"])
        self.assertTrue(s["angles"]["target"]["both_legs"])
        self.assertFalse(s["angles"]["xout"]["both_legs"])
        self.assertFalse(s["angles"]["mit"]["both_legs"])
        self.assertNotIn("pm", s["angles"])
        self.assertAlmostEqual(s["angles"]["xout"]["max_deg"], 0.01549, places=5)
        self.assertAlmostEqual(s["mit_peak_abs_nm"], 0.01221, places=5)
        self.assertGreater(s["torque_means_nm"][1], s["torque_means_nm"][0])

    def test_hold_no_roundtrip_claim(self):
        d = archive()
        old = json.loads((DOCS / "j6-trace-hold-20261223.json").read_text())["trace"]
        d.update(info=old["info"], wrist_result=old["result"], trace=old["samples"])
        s = rt.analyze(d)
        self.assertEqual(s["verified_frames"], 60)
        self.assertIsNone(s["xout_pm_both_legs"])
        self.assertIsNone(s["angles"]["xout"]["both_legs"])

    def test_new_windows_and_independent_references(self):
        s = rt.analyze(synthetic(ramp, ramp))
        self.assertTrue(s["xout_pm_both_legs"])
        for key in ("xout", "pm", "mit"):
            a = s["angles"][key]
            for got, expected in zip(a["means_deg"], [0.01425, 0.1125, 0.01575]):
                self.assertAlmostEqual(got, expected)
            self.assertAlmostEqual(a["forward_deg"], 0.09825)
            self.assertAlmostEqual(a["return_deg"], 0.09675)
            self.assertAlmostEqual(a["drift_deg"], 0.0015)
        self.assertFalse(s["motion_permitted"])

    def test_peak_alone_false_positive_drift_and_wrong_direction(self):
        for signal, note in (
            (lambda i: 0.09 if i == 80 else 0, "峰值达标"),
            (lambda i: 0.09 * i / 159, "首末偏移"),
            (lambda i: 0.09 if i > 50 else 0, "回程不足"),
            (lambda i: -0.7 * ramp(i), "往返不足"),
        ):
            with self.subTest(signal=signal):
                s = rt.analyze(synthetic(signal))
                self.assertFalse(s["angles"]["xout"]["both_legs"])
                self.assertIn(note, s["angles"]["xout"]["assessment"])
                self.assertIsNone(s["xout_pm_both_legs"])

    def test_reject_controller_result_contradicted_by_its_own_criteria(self):
        for d in (archive(), synthetic(ramp, lambda i: 0)):
            with self.subTest(encoding=d["info"].get("wrist_encoding")):
                d["info"]["wrist_phase"] = "done"
                d["wrist_result"].update(phase="done", reason="complete")
                with self.assertRaisesRegex(ValueError, "试验终态"):
                    rt.analyze(d)

    def test_pm_and_xout_must_each_follow(self):
        for xout, pm in ((ramp, lambda i: 0), (lambda i: 0, ramp)):
            d = synthetic(xout, pm)
            d["info"]["wrist_phase"] = "fault"
            d["wrist_result"].update(phase="fault", reason="response_unresolved")
            s = rt.analyze(d)
            self.assertNotEqual(s["angles"]["xout"]["both_legs"], s["angles"]["pm"]["both_legs"])
            self.assertFalse(s["xout_pm_both_legs"])

    def test_reject_invalid_review_or_disabled_state(self):
        for path, value in (
            (["review_complete"], 1), (["motion_permitted"], True),
            (["info", "bus_error"], False), (["info", "wrist_phase"], "done"),
            (["info", "wrist_encoding"], "unknown"),
            (["wrist_result", "disabled"], False), (["wrist_result", "phase"], "done"),
            (["wrist_result", "peak_deg"], 0), (["wrist_result", "peak_nm"], 0.001),
            (["scans", 0, "state", "drive_state", 2], 1),
            (["scans", 1, "state", "drive_state", 5], False),
            (["scans", 1, "axes", 4, "drive_state"], 1),
            (["scans", 0, "axes", 3, "timeout_ticks"], 0),
            (["scans", 0, "axes", 1, "id"], 1),
            (["scans", 0, "axes", 5, "pvt_max"], [12, 30, 10]),
            (["scans", 1, "axes"], []), (["scans"], []),
        ):
            with self.subTest(path=path), self.assertRaises(ValueError):
                d = archive()
                node = d
                for key in path[:-1]:
                    node = node[key]
                node[path[-1]] = value
                rt.analyze(d)

    def test_reject_partial_mixed_or_corrupted_trace(self):
        for key, value in (
            ("t_us", 5), ("count", 159), ("target_code", 30240), ("index", 8),
            ("trial", "hold"), ("actuation", True), ("pm0_rad", 0.0), ("xout0_rad", 0.0),
            ("mit_rad", math.inf), ("pm_rad", False), ("torque_nm", math.nan),
            ("xout_rad", 1e300),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                d = synthetic(ramp, ramp)
                d["trace"][9][key] = value
                rt.analyze(d)
        for indices in ([0], [85], range(160)):
            d = synthetic(ramp, ramp)
            for i in indices:
                del d["trace"][i]["pm_rad"]
            with self.assertRaises(ValueError):
                rt.analyze(d)
        d = archive()
        d["trace"].pop()
        with self.assertRaises(ValueError):
            rt.analyze(d)

    def test_local_cli_and_multiple_archives(self):
        out = StringIO()
        with redirect_stdout(out):
            self.assertEqual(rt.main([str(ARCHIVE)]), 0)
        self.assertIn("缺少逐帧 PM", out.getvalue())
        self.assertIn("反馈转矩", out.getvalue())
        out = StringIO()
        with redirect_stdout(out):
            self.assertEqual(rt.main(["--json", str(ARCHIVE),
                                      str(DOCS / "arm-review-recheck-20261223.json")]), 0)
        a, b = json.loads(out.getvalue())
        self.assertEqual(a["angles"], b["angles"])
        with redirect_stderr(StringIO()):
            self.assertEqual(rt.main([str(DOCS)]), 1)
            self.assertEqual(rt.main([str(DOCS / "j6-trace-hold-20261223.json")]), 1)
