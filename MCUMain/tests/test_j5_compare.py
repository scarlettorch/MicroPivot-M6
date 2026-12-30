from unittest import TestCase
from tools.j5_compare import compare


def sample(reason, axis=5):
    return dict(
        info=dict(
            ok=True,
            firmware="jog-v7",
            axis=5,
            paired_xout=True,
            disabled=True,
            phase="fault",
            reason=reason,
            failed_axis=axis,
            cycles=0,
            trace_count=1,
            gap_deg=0.4502 if reason == "encoders" and axis == 5 else 0.12,
            entry_peak_deg=0.4565 if reason == "cumulative_encoders" else 0,
        ),
        samples=[
            dict(
                n=0,
                ms=0,
                ref=0.4,
                mask=16,
                motor=[0] * 4 + [0.34, 0],
                out=[0] * 4 + [0.22, 0],
            )
        ],
    )


class CompareTests(TestCase):
    def test_entry_records_segment_without_reclassifying(self):
        data = sample("cumulative_encoders")
        data["info"].update(
            phase="done",
            reason="complete",
            failed_axis=0,
            gap_deg=0.52,
            entry_limit_deg=2,
            entry_active=True,
            entry_gap_log_only=True,
            entry_track_deg=0.35,
            cycles=1,
        )
        data["samples"][0]["mask"] = 63
        result = compare(data)
        self.assertEqual(result["outcome"], "recorded_complete")
        self.assertTrue(result["segment_log_only"])
        self.assertEqual(result["recorded_entry_limit_deg"], 2)
        data["info"].update(entry_active=False)
        self.assertEqual(compare(data)["remaining_recorded_stops"], ["encoders"])

    def test_fixed_j5_entry_replay(self):
        import math
        from jog import J5_ENTRY_STATION, J5_ENTRY_OFFSET_DEG
        from tools.j5_replay import replay_prefix

        data = sample("cumulative_encoders")
        data["info"].update(
            glide=True,
            advance=True,
            entry_guard=True,
            drive_trace=True,
            zone_revision=J5_ENTRY_STATION,
        )
        tick = data["samples"][0]
        tick["drive"] = [0.34, 0.34, 0.37]

        def start(pm, mit):
            a = dict(
                q_deg=-5,
                pm_rad=math.radians(5 + J5_ENTRY_OFFSET_DEG + pm),
                mit_rad=math.radians(5 + J5_ENTRY_OFFSET_DEG + mit),
            )
            return dict(
                axes=[None] * 4 + [a, None],
                info=dict(drive_trace=True, gap_limit_deg=0.45),
            )

        rows = [start(-0.32, -0.32), start(-0.2, -0.46), start(0.4, 0.4)]
        outcome = replay_prefix(data, rows)
        self.assertEqual(
            [x["first_over_ms"] for x in outcome["rows"]], [0, "before_motion", None]
        )
        self.assertEqual(outcome["crossed_in_prefix"], 1)
        tick["drive"].pop()
        self.assertEqual(replay_prefix(data, rows)["crossed_in_prefix"], 0)
        tick["drive"].append(0.37)
        tick["mask"] = 63
        data["info"].update(reason="target", cycles=1, trace_count=2)
        data["samples"].append(dict(n=1, ms=8, ref=0.41, mask=0, drive=[]))
        result = replay_prefix(data, rows)
        self.assertEqual(result["last_recorded_ms"], 0)
        self.assertEqual(result["unpaired_fault_ms"], 8)
        self.assertEqual(result["recorded_reason"], "target")
        self.assertEqual(result["crossed_in_prefix"], 1)
        data["info"]["glide"] = False
        with self.assertRaises(RuntimeError):
            replay_prefix(data, rows)

    def test_independent_switches(self):
        for reason in ["encoders", "cumulative_encoders"]:
            for a in [False, True]:
                for b in [False, True]:
                    r = compare(sample(reason), disable_segment=a, disable_cumulative=b)
                    suppressed = a if reason == "encoders" else b
                    self.assertEqual(
                        r["outcome"],
                        "unknown_after_last_sample" if suppressed else "recorded_stop",
                    )
                    self.assertFalse(r["actuation"] or r["motion_permitted"])

    def test_unrelated_faults_not_masked(self):
        for reason, axis in [("encoders", 3), ("velocity", 5), ("drive", 2)]:
            r = compare(
                sample(reason, axis), disable_segment=True, disable_cumulative=True
            )
            self.assertEqual(r["remaining_recorded_stops"], [reason])

    def test_uses_both_paired_replies_but_not_pm(self):
        data = sample("encoders")
        data["info"]["drive_trace"] = True
        data["samples"][0]["drive"] = [0.6702, 0.34, 0.9]
        self.assertEqual(compare(data)["worst_pair"]["gap_deg"], 0.4502)
        data["samples"][0]["drive"] = []
        with self.assertRaises(ValueError):
            compare(data)

    def test_no_feedback_substitution(self):
        data = sample("feedback")
        data["samples"][0] = dict(n=0, ms=0, ref=0, mask=0)
        self.assertIsNone(compare(data)["worst_pair"])
        data["info"]["disabled"] = False
        with self.assertRaises(ValueError):
            compare(data)

    def test_reference_is_independent_of_encoder_pair(self):
        data = sample("encoders")
        data["info"]["drive_trace"] = True
        tick = data["samples"][0]
        tick.update(ref=0.5, drive=[0.4, 0.4])
        tick["motor"][4] = 0.4
        tick["out"][4] = 0.0
        report = compare(data, disable_segment=True, disable_cumulative=True)
        stats = report["reference_tracking"]["channels"]
        self.assertEqual(stats["output"]["first_over_ms"], 0)
        self.assertIsNone(stats["track"]["first_over_ms"])
        self.assertNotIn("pm", stats)
        self.assertTrue(report["reference_tracking"]["incomplete"])
        self.assertFalse(report["motion_permitted"])
        tick["ref"] = float("nan")
        with self.assertRaises(ValueError):
            compare(data)

    def test_synthetic_reference_cases(self):
        from tools.j5_tracking_test import evaluate

        t = sample("encoders")
        t["samples"][0]["ref"] = -0.5
        result = evaluate(t)
        cases = {a["case"]: a["first_over_ms"] for a in result["cases"]}
        self.assertIsNone(cases["nominal"])
        self.assertIsNone(cases["output_frozen_midway"])
        for case in ("output_frozen", "motor_frozen", "both_frozen", "reversed_output"):
            self.assertEqual(cases[case], 0)
        self.assertFalse(result["motion_permitted"] or result["actuation"])
        t["samples"][0]["mask"] = 0
        with self.assertRaises(ValueError):
            evaluate(t)
