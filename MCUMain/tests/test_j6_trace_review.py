"""Offline checks for the archived J6 response report. No device imports."""

from copy import deepcopy
import json
import unittest

from tools import j6_trace_review as review


class TraceReviewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = review.build_report()
        cls.hold = cls.report["trials"]["hold"]
        cls.jog = cls.report["trials"]["jog"]

    def test_targets_and_distinct_origins(self):
        for trial, result, count in (("hold", self.hold, 60), ("jog", self.jog, 160)):
            self.assertEqual(result["verified_targets"], count)
            raw = review.load_capture(trial)["trace"]
            for key, source in (
                ("mit_deg", "mit_from_pm0"),
                ("target_deg", "target_from_pm0"),
                ("xout_deg", "xout_from_xout0"),
            ):
                low, high = result["min_max"][key]
                self.assertAlmostEqual(
                    min(0, low), raw["peaks_deg"][source]["negative"]
                )
                self.assertAlmostEqual(
                    max(0, high), raw["peaks_deg"][source]["positive"]
                )
            self.assertNotEqual(result["pm0_rad"], result["xout0_rad"])
        self.assertEqual(self.hold["target_code_range"], [30246, 30246])
        self.assertEqual(self.jog["target_code_range"], [30246, 30253])
        self.assertAlmostEqual(self.jog["target_span_deg"], 0.15299857)
        self.assertEqual(self.jog["mit_code_counts"], {"30246": 23, "30247": 137})

    def test_peak_time_and_separate_postcheck(self):
        self.assertEqual(self.jog["first_last_us"], [717, 795470])
        self.assertEqual(self.jog["interval_range_us"], [4754, 5112])
        self.assertEqual(self.jog["xout_peak_t_us"], 390462)
        self.assertEqual(self.jog["xout_peak_index"], 78)
        self.assertAlmostEqual(self.jog["min_max"]["xout_deg"][1], 0.01549106)
        self.assertFalse(self.jog["jog_peak_reached"])
        self.assertIsNone(self.hold["jog_peak_reached"])
        self.assertEqual(self.jog["controller"]["reason"], "response_unresolved")
        self.assertAlmostEqual(self.jog["xout_last_target_deg"], -0.00609914)
        self.assertEqual(self.jog["controller"]["last_deg"], -0.00828)

    def test_torque_response(self):
        levels = self.jog["torque_by_target_code"]
        means = [level["mean_nm"] for level in levels.values()]
        self.assertEqual(means, sorted(means))
        self.assertAlmostEqual(means[0], -0.007326)
        self.assertAlmostEqual(means[-1], 0.011513143)
        self.assertEqual(
            {s["torque_code"] for s in self.jog["samples"]}, set(range(2045, 2051))
        )
        self.assertEqual(self.report["zero_request"]["code"], 2047)

    def test_windowed_response_is_separate_from_firmware_verdict(self):
        detail = self.report["response_detail"]
        self.assertEqual(detail["top_frames"], 35)
        self.assertEqual(detail["edge_frames_per_end"], 20)
        self.assertAlmostEqual(detail["mean_difference_deg"], 0.00709741)
        self.assertAlmostEqual(detail["peak_to_peak_deg"], 0.03502548)
        self.assertAlmostEqual(detail["stationary_estimate_nm"], 0.01478254)
        self.assertFalse(self.jog["jog_peak_reached"])

    def test_reject_inconsistent_sample(self):
        captured = review.load_capture("jog")
        expected = [s["target_code"] for s in self.jog["samples"]]
        for k, v in (("t_us", 717), ("target_code", 1), ("pm0_rad", 0), ("index", 0)):
            with self.subTest(field=k), self.assertRaises(ValueError):
                modified = deepcopy(captured)
                modified["trace"]["samples"][1][k] = v
                review.review("jog", modified, expected)

    def test_artifacts_current_and_self_contained(self):
        path = review.DOCS / review.STEM
        self.assertEqual(json.loads(path.with_suffix(".json").read_text()), self.report)
        html = review.render(self.report)
        self.assertEqual(path.with_suffix(".html").read_text(), html)
        self.assertIn('openTrial("jog")', html)
        self.assertIn('id="torque"', html)
        self.assertNotRegex(html, r"https?://")
        self.assertNotIn("fetch(", html)
