"""Offline cross-checks of measured six-axis timing runs and unpowered model."""

import json
import unittest

from m6 import ROOT
from j2_contact import analyze
from lift_contact import run
from passive_check import simulate


class Bench(unittest.TestCase):
    def setUp(self):
        self.log = json.loads((ROOT / "docs/can-bench-v8.json").read_text())

    def test_captured_results(self):
        for name in ("start", "end"):
            self.assertEqual(self.log[name]["drive_state"], [0] * 6)
            self.assertTrue(self.log[name]["estop"])
        self.assertEqual(self.log["timeout_ticks"], [2000] * 6)
        for reads in (6, 12):
            runs = [r for r in self.log["runs"] if r["reads_per_cycle"] == reads]
            self.assertEqual(sum(r["cycles"] for r in runs), 600)
            for r in runs:
                self.assertTrue(r["ok"])
                self.assertEqual(r["overruns"], 0)
                self.assertTrue(
                    0 < r["min_us"] <= r["mean_us"] <= r["max_us"] < r["budget_us"]
                )
                self.assertAlmostEqual(
                    r["virtual_tcp"][2] - r["measured_tcp"][2], 5, delta=0.3
                )

    def test_passive_case(self):
        result = simulate(self.log["end"])
        contact = result["first_contact"]
        self.assertEqual(set(contact["bodies"]), {"world", "link6"})
        self.assertTrue(0 < contact["ms"] < 100)
        self.assertGreater(contact["tcp_drop_mm"], 0)
        with self.assertRaises(ValueError):
            simulate(dict(self.log["end"], tool_mm=50))

    def test_j2_with_reported_wrist_contact(self):
        raw = json.loads((ROOT / "docs/j2-measured-v8.json").read_text())
        result = analyze(raw)
        self.assertEqual(result["samples"], 80)
        self.assertEqual(result["lowest_part"], "coupler")
        down, zero, up = result["fixed_other_joints"]
        self.assertLess(down["vertical_change_mm"], 0)
        self.assertEqual(zero["vertical_change_mm"], 0)
        self.assertGreater(up["vertical_change_mm"], 0)
        slope = (up["tcp_change_mm"][2] - down["tcp_change_mm"][2]) / 0.2
        self.assertAlmostEqual(slope, result["j2_tcp_mm_per_deg"][2], places=3)
        trace = result["only_j2_position_servo"]["trace"]
        self.assertTrue(
            any(
                set(pair) == {"link6", "support"}
                for r in trace
                for pair in r["contacts"]
            )
        )
        with self.assertRaises(ValueError):
            analyze(dict(raw, last=dict(raw["last"], tool_mm=40)))

    def test_j6_separation_from_local_support(self):
        snapshot = json.loads((ROOT / "docs/j6-contact-snapshot.json").read_text())
        r = run(snapshot)
        self.assertAlmostEqual(r["initial_gap_mm"], 0, delta=0.001)
        self.assertAlmostEqual(r["end_gap_mm"], 5, delta=0.02)
        self.assertLess(r["max_lateral_mm"], 0.05)
        self.assertLess(r["max_orientation_deg"], 0.02)
        self.assertEqual(r["samples"][-1]["contacts"], 0)
        self.assertTrue(
            all(
                a["gap_mm"] <= b["gap_mm"] + 1e-4
                for a, b in zip(r["samples"], r["samples"][1:])
            )
        )
        for changes in (
            dict(tool_mm=40),
            dict(estop=False),
            dict(drive_state=[0, 1, 0, 0, 0, 0]),
        ):
            with self.assertRaises(ValueError):
                run(dict(snapshot, **changes))
