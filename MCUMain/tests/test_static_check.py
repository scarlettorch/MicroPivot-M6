"""Regression from the locked v4 board, using only archived measurements."""

import json
import math
import unittest

import numpy as np

from m6 import ROOT, Twin
from static_check import read_log, review


class StaticTest(unittest.TestCase):
    def setUp(self):
        self.rows = read_log(ROOT / "docs/static-v4.jsonl.gz")

    def test_report(self):
        summary = review(self.rows)
        saved = json.loads((ROOT / "docs/static-v4.json").read_text())
        self.assertEqual(summary["samples"], 240)
        self.assertEqual(summary["q_span_deg"], saved["q_span_deg"])
        self.assertTrue(summary["all_disabled"] and summary["all_locked"])

    def test_reject_bad_state(self):
        original = self.rows[1]["state"]
        for change in (
            {"estop": False},
            {"drive_state": [0, 0, 1, 0, 0, 0]},
            {"source": "mujoco"},
            {"q_deg": [float("nan")] * 6},
            {"tcp": [0] * 5},
            {"tool_mm": 10},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.rows[1]["state"] = dict(original, **change)
                review(self.rows[:3])

    def test_measured_tool_offsets_and_lock(self):
        report = json.loads((ROOT / "docs/tool-v4.json").read_text())
        self.assertTrue(report["complete"])
        checks = report["checks"]
        readings = [r for r in checks if "q_deg" in r]
        self.assertEqual([r["tool_mm"] for r in readings], [0, 0, 0, 12.345, 50, 80, 80, 80, 0, 0])
        self.assertTrue(readings[0]["locked"] and readings[-1]["locked"])
        sim = Twin()
        for r in readings:
            self.assertEqual(r["drive_state"], [0] * 6)
            self.assertTrue(sim.command(f'tool {r["tool_mm"]}')["ok"])
            fk = sim.command("fk " + " ".join(map(str, r["q_deg"])))
            self.assertLess(math.dist(fk["tcp"][:3], r["tcp"][:3]), 0.001)
            self.assertAlmostEqual(r["offset_mm"], r["tool_mm"], delta=0.001)
        rejected = [r for r in checks if r.get("response", {}).get("ok") is False]
        self.assertEqual([r["command"] for r in rejected], ["tool 50", "tool 80.001", "tool -0.001", "tool 50"])
        for i in (0, -1):
            self.assertEqual(rejected[i]["response"]["error"], "estop")

    def test_static_register_pairs(self):
        report = json.loads((ROOT / "docs/positions-v4.json").read_text())
        samples = report["samples"]
        self.assertEqual(len(samples), 5)
        for r in samples:
            self.assertTrue(r["estop"])
            self.assertEqual(r["drive_state"], [0] * 6)
        xout = np.array([r["xout_rad"] for r in samples])
        pm = np.array([r["pm_rad"] for r in samples])
        q = (np.degrees(xout) + 180) % 360 - 180
        q[:, 4] *= -1
        np.testing.assert_allclose(q, [r["q_deg"] for r in samples], atol=0.001)
        delta = (np.degrees(pm - xout) + 180) % 360 - 180
        np.testing.assert_allclose(delta.mean(axis=0), report["mean_delta_deg"], atol=0.00001)
