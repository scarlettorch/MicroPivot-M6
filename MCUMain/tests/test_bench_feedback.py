"""Synthetic scans only. No serial port or movement."""

from copy import deepcopy
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

import jog
from approach import STATION
from bench_feedback import analyze, validate_snapshot
from bench_probe import check_entry, encoder_offset, probe
import numpy as np
from model.generate import LIMIT_DEG
from motion_desk import origin_for, validate
from tools.encoder_review import compare_rest, page, read_trial
from tools.arm_bench_check import sweep
from tools.j5_replay import replay as replay_j5


class BenchTests(TestCase):
    def setUp(self):
        info = dict(ok=True, firmware=jog.FIRMWARE, phase="idle", zone_revision=STATION)
        self.q = [-93, 34, 48, 5, -6, -89]
        self.rows = [
            dict(
                t=k / 4,
                info=info.copy(),
                axes=[
                    dict(
                        ok=True,
                        id=i + 1,
                        drive_state=0,
                        timeout_ticks=2000,
                        mapping_ok=True,
                        q_deg=q,
                        pm_rad=0,
                        mit_rad=0,
                        limit_deg=LIMIT_DEG[i],
                        speed_rad_s=0.00244,
                        effort_nm=0,
                        mode_id=1,
                        ratio=40 if i < 3 else 10,
                        motor_c=23,
                        mos_c=24,
                    )
                    for i, q in enumerate(self.q)
                ],
            )
            for k in range(17)
        ]
        self.snap = dict(
            at="2026-12-24T09:35:00+08:00",
            phase="idle",
            revision=STATION,
            serial=jog.SERIAL,
            source="signed_xout",
            drive_state=[0] * 6,
            q_deg=self.q,
            actuation=False,
            span_deg=[0.02] * 6,
            observation=analyze(self.rows),
        )

    def test_held_return_from_disabled_wrist(self):
        from home_preview import check, measured_offsets
        from approach import STAGE
        from tools.six_loop import run

        self.q[:] = [-92.899, 38.013, 59.963, 2.837, 63.552, -92.277]
        offsets = [-0.103, 0.795, 0.326, 0.035, -0.592, 1.006]
        for row in self.rows:
            row["info"].update(phase="fault", disabled=True)
            for i, a in enumerate(row["axes"]):
                pm = math.radians(self.q[i] - offsets[i]) * (-1 if i == 4 else 1)
                a.update(q_deg=self.q[i], pm_rad=pm, mit_rad=pm)
        self.snap.update(phase="fault", observation=analyze(self.rows))
        np.testing.assert_allclose(measured_offsets(self.snap, self.rows), offsets)
        with self.assertRaises(RuntimeError):
            measured_offsets(self.snap, self.rows[1:])
        for bad in (-5, 1, 30005):
            with self.assertRaises(ValueError):
                run(joints=STAGE.tolist(), target_hold_ms=bad)
        with patch("jog.USB", side_effect=AssertionError("USB")):
            _, report, trajectory = check(
                self.snap, origin=None, target_hold_ms=5000, offset_rows=self.rows
            )
        result = report["with_gravity_model"]
        self.assertTrue(result["completed"])
        self.assertFalse(result["actuation"] or result["motion_permitted"])
        self.assertEqual(result["replies"], result["cycles"] * 6)
        self.assertEqual(len(trajectory), result["cycles"] * 5 + 1)
        motion = result["moves"][1]
        self.assertEqual(motion["held_ms"], 5000)
        self.assertEqual(motion["cycles"] - motion["arrival_cycle"], 1000)
        self.assertGreater(motion["hold_peak_nm"][4], 0.18)
        self.assertLess(max(motion["hold_max_error_deg"]), 0.05)
        np.testing.assert_allclose(motion["end_deg"], STAGE, atol=0.05)
        self.assertFalse(report["without_feedforward"]["completed"])
        with patch("jog.USB", side_effect=AssertionError("USB")):
            _, report, trajectory = check(
                self.snap,
                origin=None,
                target_hold_ms=5000,
                offset_rows=self.rows,
                wrist_first=True,
            )
        result = report["with_gravity_model"]
        self.assertTrue(result["completed"])
        self.assertFalse(result["actuation"] or result["motion_permitted"])
        self.assertEqual(result["replies"], result["cycles"] * 6)
        wrist = result["wrist_ready_ms"]
        self.assertTrue(4300 <= wrist < 5000)
        prior = np.degrees(trajectory[wrist])
        self.assertAlmostEqual(prior[4], STAGE[4], delta=0.05)
        self.assertLess(max(abs(np.delete(prior - self.q, 4))), 0.05)
        self.assertLess(max(abs(np.degrees(trajectory[wrist:, 4]) - STAGE[4])), 0.05)
        self.assertLess(result["lead_other_max_deg"], 0.05)
        self.assertEqual(result["moves"][1]["held_ms"], 5000)
        self.assertLess(result["wrist_hold_error_deg"], 0.05)
        np.testing.assert_allclose(np.degrees(trajectory[-1]), STAGE, atol=0.05)

    def test_j5_offline_motor_samples(self):
        self.q[:] = [-92.96, 34.29, 47.99, 5.21, -5.69, -92.44]
        for row in self.rows:
            row["info"].update(entry_guard=True, phase="fault", disabled=True)
            for a, angle in zip(row["axes"], self.q):
                a["q_deg"] = angle
            row["axes"][4].update(pm_rad=0.1052567, mit_rad=0.1050968)
        self.rows[0]["axes"][4]["q_deg"] = -5.70990
        self.snap.update(phase="fault", observation=analyze(self.rows))
        with patch("jog.USB", side_effect=AssertionError("USB")):
            result = replay_j5(self.snap, self.rows)
            self.assertFalse(result["actuation"] or result["motion_permitted"])
            self.assertEqual(result["pm_rejected"], [])
            self.assertEqual(result["mit_rejected"], [])
            self.assertEqual(result["trials"][0]["outcomes"]["complete"], 17)
            self.assertEqual(result["trials"][-1]["outcomes"], {"tracking": 17})
            self.assertNotIn("complete", result["trials"][-1]["outcomes"])
            with self.assertRaises(RuntimeError):
                replay_j5(self.snap, self.rows[:-1])

    def test_sweep_start_and_threshold_scope(self):
        from bench_probe import entry_limits_match, offsets_ok

        q = np.array([-92.91, 34.25, 47.93, 5.21, -5.68, -92.33])
        check_entry(q, 6)
        self.assertEqual(jog.glide_duration(5, 6), 16000)
        for q5 in [-5.95, -5.35, 4.09, 4.51, 14.05, 14.48, 24.26]:
            q[4] = q5
            with self.assertRaises(RuntimeError):
                check_entry(q, 6)
        self.assertTrue(offsets_ok(np.array([0, 0, 0, 0, 1.95, 0])))
        self.assertFalse(offsets_ok(np.array([0, 0, 0, 0, 2.01, 0])))
        self.assertFalse(offsets_ok(np.array([0, 0, 0, 0, 0, -0.46])))
        info = dict(
            entry_guard=True,
            entry_limit_deg=2,
            entry_track_deg=0.35,
            gap_limit_deg=0.45,
            entry_gap_log_only=True,
        )
        self.assertTrue(entry_limits_match(info))
        self.assertFalse(entry_limits_match(info, 6))
        info.update(sweep_track_deg=2.0, progress_ms=512)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(confirm_ms=768, sweep_ms=9160)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(sweep_ms=16000)
        self.assertFalse(entry_limits_match(info, 6))
        self.assertFalse(entry_limits_match(dict(info, window_limit_deg=0.8), 6))
        info.update(window_limit_deg=2.0)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(window_signed=True)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(confirm_ms=1024)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(min_progress_deg=0.06)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(min_progress_deg=0.01)
        self.assertFalse(entry_limits_match(info, 6))
        info.update(brake_factor=3)
        self.assertFalse(entry_limits_match(dict(info, phase="idle"), 6))
        self.assertTrue(
            entry_limits_match(dict(info, phase="idle", j5_brake_nm=0.96), 6)
        )
        self.assertTrue(entry_limits_match(info, 6))
        self.assertFalse(entry_limits_match(dict(info, entry_active=True), 6))
        self.assertTrue(
            entry_limits_match(dict(info, entry_active=True, entry_track_deg=2), 6)
        )
        q[4] = -3.54
        check_entry(q, 6)
        q[4] = -2.76
        check_entry(q, 6)
        q[4] = -1.75
        check_entry(q, 6)
        q[4] = -0.28
        check_entry(q, 6)
        with self.assertRaises(RuntimeError):
            check_entry(q, 1)
        q[4] = 4.30
        check_entry(q, 6)
        q[4] = 14.26
        check_entry(q, 6)
        q[4] = 0.0
        with self.assertRaises(RuntimeError):
            check_entry(q, 6)
        q[4] = -2.51
        with self.assertRaises(RuntimeError):
            check_entry(q, 6)
        for k in info:
            self.assertFalse(
                entry_limits_match({key: v for key, v in info.items() if key != k}, 6)
            )

    def test_current_park_is_paired_and_sweep_only(self):
        q = np.array([-92.89, 34.24, 47.92, 2.27, -8.82, -92.32])
        check_entry(q, 6)
        for j4, j5, level in [
            (5.21, -8.82, 6),
            (2.27, 14.26, 6),
            (2.27, 1.18, 6),
            (2.27, -8.82, 1),
            (2.27, -5.68, 1),
            (2.63, -8.82, 6),
            (2.27, -9.03, 6),
        ]:
            q[3:5] = j4, j5
            with self.assertRaises(RuntimeError):
                check_entry(q, level)

    def test_slow_creep(self):
        for k, r in enumerate(self.rows):
            r["axes"][1]["q_deg"] += k * 0.008
        report = analyze(self.rows)
        self.assertFalse(report["observed_still"])
        self.assertFalse(report["motion_permitted"])
        self.assertGreater(report["axes"][1]["shift_deg"], 0.06)

    def test_rest_reference_is_separate_for_each_axis(self):
        with TemporaryDirectory() as d:
            start, finish = Path(d) / "start", Path(d) / "finish"
            start.write_text("\n".join(map(json.dumps, self.rows)))
            for row in self.rows:
                row["axes"][4].update(
                    q_deg=-5.7, pm_rad=math.radians(-0.76), mit_rad=math.radians(-0.76)
                )
                row["axes"][5].update(
                    q_deg=-88.7, pm_rad=math.radians(0.36), mit_rad=math.radians(0.36)
                )
            finish.write_text("\n".join(map(json.dumps, self.rows)))
            r = compare_rest(start, start, finish)
            self.assertEqual([x["above"] for x in r["axes"]], [0, 17])
            self.assertAlmostEqual(r["axes"][1]["median"], 0.46)
            self.assertAlmostEqual(r["axes"][0]["median"], 0.06)
            self.assertFalse(any(v > 2 for a in r["axes"] for v in a["values"]))

    def test_axis_sweep_offline(self):
        for row in self.rows:
            for a in row["axes"][3:]:
                a["speed_rad_s"] = 0.00733
        self.rows[2]["axes"][4]["speed_rad_s"] = 0.02198
        self.snap["observation"] = analyze(self.rows)
        with patch("jog.USB", side_effect=AssertionError("USB")):
            result = sweep(self.snap, self.rows)
            self.assertTrue(result["all_simulated_checks_passed"])
            self.assertEqual(result["velocity"]["rejected"], 1)
            self.assertFalse(result["motion_permitted"] or result["actuation"])
            self.assertEqual([r["axis"] for r in result["axes"]], list(range(1, 7)))
            self.assertGreater(result["axes"][4]["sensitivity_mm"][1]["stage"], 3)
            self.assertLess(result["axes"][5]["sensitivity_mm"][1]["stage"], 0.01)
            with self.assertRaises(RuntimeError):
                sweep(self.snap, self.rows[:-1])

    def test_entry_limits_and_pm_sign(self):
        q = np.array([-92.94, 34.3, 47.98, 5.21, -6.1, -92.33])
        check_entry(q, 1)
        for i, invalid in [
            (0, -92),
            (1, 35),
            (2, 47),
            (3, 4),
            (4, -6.51),
            (4, -1),
            (5, -91),
        ]:
            shifted = q.copy()
            shifted[i] = invalid
            with self.assertRaises(RuntimeError):
                check_entry(shifted, 1)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "angles.jsonl"
            for row in self.rows:
                row["axes"][4].update(
                    pm_rad=math.radians(6.75), mit_rad=math.radians(6.75)
                )
            path.write_text("\n".join(map(json.dumps, self.rows)))
            self.assertAlmostEqual(encoder_offset(path)[4], 0.75)

    def test_signed_wrist_and_spike(self):
        for k, r in enumerate(self.rows):
            a = r["axes"][4]
            a["q_deg"] += k * 0.005
            a["mit_rad"] = a["pm_rad"] = math.radians(-k * 0.005)
        report = analyze(self.rows)
        self.assertTrue(report["observed_still"])
        self.assertLess(report["axes"][4]["relative_gap_deg"], 1e-9)
        self.rows[3]["axes"][4]["speed_rad_s"] = 0.05128
        self.assertFalse(analyze(self.rows)["observed_still"])

    def test_dropouts_and_invalid(self):
        for change in (
            dict(mode_id=0),
            dict(timeout_ticks=0),
            dict(drive_state=1),
            dict(id=2),
            dict(mapping_ok=False),
            dict(mos_c=55),
            dict(pm_rad=0.03),
            dict(speed_rad_s=float("nan")),
        ):
            rows = deepcopy(self.rows)
            rows[4]["axes"][2].update(change)
            with self.assertRaises(RuntimeError):
                analyze(rows)
        for rows in (self.rows[:6], self.rows[:4] + self.rows[7:], self.rows[::-1]):
            with self.assertRaises(RuntimeError):
                analyze(rows)
        self.rows[-1]["info"]["phase"] = "done"
        with self.assertRaises(RuntimeError):
            analyze(self.rows)

    def test_pose_association(self):
        self.assertIsNone(origin_for(self.snap))
        with self.assertRaises(ValueError):
            origin_for({k: v for k, v in self.snap.items() if k != "observation"})
        for change in (
            dict(revision="other"),
            dict(q_deg=[0] * 6),
            dict(drive_state=[1] * 6),
        ):
            with self.assertRaises(RuntimeError):
                validate_snapshot(dict(self.snap, **change))
        with (
            patch("bench_probe.capture", return_value=self.snap),
            patch("bench_probe.jog.trial") as trial,
            TemporaryDirectory() as d,
        ):
            other = deepcopy(self.snap)
            other["q_deg"][1] += 1
            for key in ("min_deg", "max_deg"):
                other["observation"]["axes"][1][key] += 1
            with self.assertRaises(RuntimeError):
                probe(None, other, Path(d))
            trial.assert_not_called()

    def test_diagnostic_does_not_chain_or_ack(self):
        failed = dict(complete=False, result=dict(disabled=True, reason="velocity"))
        with (
            patch("bench_probe.capture", return_value=self.snap),
            patch("jog.trace", return_value={}),
            patch("jog.trial", return_value=failed) as trial,
            TemporaryDirectory() as d,
        ):
            with self.assertRaises(RuntimeError):
                probe(None, self.snap, Path(d))
            trial.assert_called_once()
            self.assertEqual(trial.call_args.args, (None, 6, -1, 0))

    def test_new_start_uses_passive_model_without_usb(self):
        with patch("jog.USB", side_effect=AssertionError("USB")):
            result, path = validate(
                self.snap, 1, [-75, 40, 101, -10, 48, -75], 14, 1, 1800
            )
        run = result["with_gravity_model"]
        self.assertEqual(run["retention_model"], "simulated_passive")
        self.assertEqual(run["start_deg"], self.q)
        self.assertFalse(run["actuation"] or run["motion_permitted"])
        self.assertEqual(len(path), run["cycles"] * 5 + 1)

    def test_missing_trip_sample_not_interpreted_as_zero(self):
        info = dict(
            self.rows[0]["info"],
            phase="fault",
            reason="encoders",
            axis=6,
            disabled=True,
            cycles=1,
            trace_count=2,
            gap_deg=0.45026,
        )
        samples = [
            dict(
                n=0,
                ms=0,
                mask=63,
                ref=-1.54,
                motor=[0] * 5 + [-1.29522],
                out=[0] * 5 + [-0.86682],
            ),
            dict(n=1, ms=8, mask=0),
        ]
        with TemporaryDirectory() as directory:
            p = Path(directory)
            (p / "trial.json").write_text(json.dumps(dict(target_deg=-2, result=info)))
            (p / "trace.json").write_text(json.dumps(dict(info=info, samples=samples)))
            for key in ("before", "after"):
                rows = deepcopy(self.rows)
                if key == "after":
                    for row in rows:
                        row["info"] = info
                        row["axes"][5].update(
                            q_deg=-89.87,
                            pm_rad=math.radians(-1.24),
                            mit_rad=math.radians(-1.24),
                        )
                (p / f"{key}.jsonl").write_text("\n".join(map(json.dumps, rows)))
            record = read_trial(p)
            self.assertEqual(record["missing"], 8)
            self.assertEqual(len(record["samples"]), 1)
            self.assertAlmostEqual(record["samples"][0][-1], 0.4284)
            self.assertAlmostEqual(record["after_gap"], 0.37)
            self.assertNotIn("/*DATA*/[]", page([record]))
            samples[0]["mask"] = 0
            (p / "trace.json").write_text(json.dumps(dict(info=info, samples=samples)))
            with self.assertRaises(RuntimeError):
                read_trial(p)

    def test_j5_partial_cycle_and_cumulative_trip(self):
        info = dict(
            self.rows[0]["info"],
            axis=5,
            phase="fault",
            reason="cumulative_encoders",
            disabled=True,
            gap_deg=0.12,
            entry_peak_deg=0.4565,
            entry_guard=True,
            advance=True,
            glide=True,
            cycles=0,
            trace_count=1,
        )
        sample = dict(
            n=0,
            ms=0,
            mask=16,
            ref=0.426,
            motor=[0] * 4 + [0.34, 0],
            out=[0] * 4 + [0.22, 0],
        )
        with TemporaryDirectory() as d:
            path = Path(d)
            (path / "trial.json").write_text(
                json.dumps(dict(result=info, target_deg=0.5))
            )
            (path / "trace.json").write_text(
                json.dumps(dict(info=info, samples=[sample]))
            )
            (path / "before.jsonl").write_text("\n".join(map(json.dumps, self.rows)))
            for r in self.rows:
                r["info"] = info
                r["axes"][4].update(
                    q_deg=-5.78, pm_rad=math.radians(-0.34), mit_rad=math.radians(-0.34)
                )
            (path / "after.jsonl").write_text("\n".join(map(json.dumps, self.rows)))
            result = read_trial(path)
            self.assertIsNone(result["missing"])
            self.assertEqual(result["axis"], 5)
            self.assertAlmostEqual(result["cumulative_peak"], 0.4565)
            self.assertAlmostEqual(result["samples"][0][-1], 0.12)
            self.assertAlmostEqual(result["after_gap"], 0.12)
