"""Cross-check host traces, captured H723 plans and the framed task lifecycle."""

import gzip
import json
import math
import unittest
from unittest.mock import patch

import numpy as np

from m6 import ROOT
from protocol_v1_planner import forward
from replay_v1 import Loopback, exercise
from tools.replay_view import timeline
from trace_path import samples_rad


class TestSlowReplay(unittest.TestCase):
    def test_framed_motion_and_transcript(self):
        log = {}
        with patch("m6.USB.__init__", side_effect=AssertionError("unexpected USB")):
            result = exercise(transcript=log)
        self.assertFalse(result["actuation"])
        self.assertEqual(result["requests"], 352)
        self.assertEqual(result["events"], 335)
        self.assertEqual(len(log["messages"]), 352 * 2 + 335)
        self.assertEqual(result["final"]["mode"], "LOCKED")
        self.assertEqual(result["rejected"]["error"], "line_failed")
        self.assertTrue(timeline(result))
        for entry in result["moves"]:
            self.assertLess(entry["peak_speed_deg_s"], 0.5)
            self.assertLess(entry["max_tracking_deg"], 0.01)
            self.assertLess(entry["tcp_error_mm"], 0.01)
            self.assertEqual(len(entry["trace"]) * 50, entry["elapsed_ms"])
            self.assertEqual(
                entry["elapsed_ms"], 1000 * entry["target"]["duration_s"] + 50
            )
        self.assertGreater(
            result["moves"][0]["end_tcp"][2] - result["start"]["tcp"][2], 0.99
        )
        self.assertAlmostEqual(
            result["moves"][1]["end_tcp"][5] - result["moves"][0]["end_tcp"][5],
            0.25,
            delta=0.001,
        )
        self.assertLess(
            math.dist(result["start"]["q_deg"], result["final"]["q_deg"]), 0.001
        )

    def test_v13_planner_parity(self):
        # The v13 negative response has no start vector. Use its independently
        # captured solutions query as the nearest available seed for that case.
        for stamp in ("0046", "0049"):
            with gzip.open(ROOT / "docs" / f"verify-arm-20261223-{stamp}.json.gz") as f:
                records = json.load(f)["evidence"]["plans"]
            for record in records:
                line = record["plan-line"]
                pose = record["goal"]
                host = Loopback(line.get("start_deg", record["solutions"]["start_deg"]))
                args = dict(tool_rev=1, xyz_mm=pose[:3], rpy_deg=pose[3:])
                solutions = host.call("IK", **args)["solutions_deg"]
                self.assertEqual(
                    len(solutions), len(record["solutions"]["solutions_deg"])
                )
                result = host.call(
                    "PLAN", kind="MOVEL", zone_rev=1, **args, expected=line.get("error")
                )
                if record["dz_mm"] == 1:
                    self.assertEqual(result["segments"], line["segments"])
                    self.assertAlmostEqual(
                        result["duration_s"], line["duration_s"], delta=0.005
                    )
                    np.testing.assert_allclose(
                        result["end_deg"], line["end_deg"], atol=0.0001, rtol=0
                    )
                else:
                    self.assertEqual(result["error"], "line_failed")

    def test_single_use_start_change_and_missing_target(self):
        h = Loopback([20, -25, 35, 10, -30, 15])
        p = h.call(
            "PLAN",
            kind="MOVEJ",
            q_deg=[20, -25, 35, 10, -30, 16],
            tool_rev=1,
            zone_rev=1,
        )
        h.call("ENABLE")
        h.twin.data.qpos[0] += 0.01
        h.call("EXECUTE", plan_id=p["plan_id"], expected="start_changed")
        h.twin.data.qpos[0] -= 0.01
        h.call("EXECUTE", plan_id=p["plan_id"], expected="plan_expired")
        self.assertIsNone(h.call("STATE")["task_id"])

    def test_timed_c_trace(self):
        q = [20, -25, 35, 10, -30, 15]
        end = [20, -25, 35, 10, -30, 16]
        tool = dict(id=0, tcp=[0] * 6, mass_g=None)
        leg = dict(mode="joint", target=end, start_deg=q, end_deg=end, ticks=1200)
        timed = samples_rad(leg, tool)
        self.assertEqual(timed.shape, (1200, 6))
        self.assertAlmostEqual(np.rad2deg(float(timed[599, 5])), 15.5, places=4)
        self.assertAlmostEqual(np.rad2deg(float(timed[-1, 5])), 16, places=4)
        for invalid in (0, 1, 24001, True):
            with self.assertRaisesRegex(ValueError, "duration"):
                samples_rad(dict(leg, ticks=invalid), tool)
        with self.assertRaisesRegex(ValueError, "line_failed"):
            samples_rad(dict(leg, end_deg=q), tool)

    def test_tilted_tool_two_legs(self):
        h = Loopback([20, -25, 35, 10, -30, 15])
        tool = dict(
            id=18,
            type="fixture",
            height_mm=25,
            center_mm=[6, -3, 25],
            tcp=[6, -3, 25, 20, -14, 5],
            radius_mm=10,
            mass_g=61.4,
        )
        h.call("SET_TOOL", expected_rev=1, tool=tool)
        state = h.call("STATE")
        pose = forward(state["q_deg"], tool)
        pose[0] += 2.0
        pose[5] += 0.25
        done = h.run(
            kind="MOVEL", xyz_mm=pose[:3], rpy_deg=pose[3:], approach_mm=1, duration_s=6
        )
        self.assertGreaterEqual(done["planned"]["segments"], 2)
        self.assertLess(done["tcp_error_mm"], 0.01)
        self.assertLess(done["angle_error_deg"], 0.01)

    def test_h723_independent_pose_queries(self):
        comparison = json.loads(
            (ROOT / "docs/slow-v1-v13-queries-20261223.json").read_text()
        )
        self.assertIs(comparison["actuation"], False)
        self.assertEqual(
            [q["goal"] for q in comparison["queries"]], ["plus_1mm", "yaw_plus_0.25deg"]
        )
        for i, row in enumerate(comparison["queries"]):
            for phase in ("before", "after"):
                self.assertEqual(row[phase]["drive_state"], [0] * 6)
                self.assertEqual(row[phase]["wrist_phase"], "locked")
            goal = row["before"]["tcp"].copy()
            goal[5 if i else 2] += 0.25 if i else 1
            reply = row["reply"]
            self.assertEqual(reply["pose"], goal)
            self.assertIs(reply["actuation"], False)
            self.assertEqual(len(reply["solutions_deg"]), 8)
            (line,) = reply["line"]["segments"]
            self.assertIs(line["actuation"], False)
            self.assertEqual(line["source"], "can_readonly")
            host = Loopback(line["start_deg"])
            planned = host.call(
                "PLAN",
                kind="MOVEL",
                tool_rev=1,
                zone_rev=1,
                xyz_mm=goal[:3],
                rpy_deg=goal[3:],
            )
            self.assertAlmostEqual(
                planned["duration_s"], line["duration_s"], delta=0.0051
            )
            np.testing.assert_allclose(
                planned["end_deg"], line["end_deg"], atol=0.00025, rtol=0
            )
