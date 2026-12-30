"""Checks use generated data, without a serial port or a saved run."""

from contextlib import redirect_stdout
from io import StringIO
import json
from unittest import TestCase
from unittest.mock import patch

import numpy as np

import approach
from approach import DEGREES, ORIGIN, REFERENCE, STAGE, STATION, choose, on_path
import jog


class PlannerTests(TestCase):
    def test_arrival_is_monotone_and_stays_inside_corridor(self):
        for maximum in (1, 2, 3, 4, 5):
            q = ORIGIN.copy()
            for _ in range(500):
                choice = choose(q, maximum)
                if choice is None:
                    break
                joint, level = choice
                self.assertIn(joint, (2, 3, 4, 5))
                self.assertLessEqual(level, {2: 3, 3: 5, 4: 1, 5: 1}[joint])
                self.assertLessEqual(level, maximum)
                q[joint - 1] += DEGREES[level]
                self.assertTrue(on_path(q))
                self.assertLessEqual(q[joint - 1], STAGE[joint - 1])
            self.assertLess(max(abs(q - STAGE)), 0.65)
        self.assertEqual(STAGE[2], 117)
        self.assertEqual(REFERENCE[2], 120)

    def test_reject_outside_corridor(self):
        for joint, offset in [
            (0, 0.9),
            (1, -0.9),
            (2, 10),
            (3, 2.1),
            (4, 4.1),
            (5, 0.8),
            (3, np.nan),
        ]:
            q = ORIGIN.copy()
            q[joint] += offset
            with self.assertRaises(RuntimeError):
                choose(q, 2)
        for q in [REFERENCE, [5, 6], STAGE + 0.7]:
            with self.assertRaises(RuntimeError):
                choose(q, 1)

    def test_profile_restrictions(self):
        for axis, level in [(1, 1), (6, 1), (4, 3), (5, 4), (3, 6), (2, 0)]:
            with self.assertRaises(RuntimeError):
                jog.glide_duration(axis, level)
        self.assertEqual(jog.glide_duration(3, 4), 4360)
        self.assertEqual(jog.glide_duration(5, 1), 1960)

    def test_nothing_sent_when_staged(self):
        with patch.object(approach, "trial") as trial:
            self.batch([STAGE, STAGE])
            trial.assert_not_called()

    def batch(self, samples):
        with (
            patch.object(approach, "Check"),
            patch.object(
                approach,
                "read_pair",
                side_effect=[(q, q) for q in (samples[0], samples[-1])],
            ),
            patch.object(approach, "inspect", return_value={"info": {"phase": "idle"}}),
            patch.object(
                approach,
                "home_status",
                return_value={
                    "board_matches_local": True,
                    "home_deg": REFERENCE.tolist(),
                },
            ),
            patch.object(
                approach, "state", side_effect=[dict(q_deg=q.tolist()) for q in samples]
            ),
            patch("approach.time.sleep"),
            redirect_stdout(StringIO()),
        ):
            approach.run(None, StringIO(), 5, 1)

    def test_no_restart_on_bad_response(self):
        for fault, drift in [(True, 0), (False, 0.25), (False, 0)]:
            q = ORIGIN.copy()
            q[4] += drift
            if drift:
                q[1] += 0.4
            r = dict(
                reason="encoders" if fault else "complete",
                speed_rad_s=0.01,
                gap_deg=0.1,
                other_deg=drift,
                active_ticks=5,
                cruise_ticks=10,
            )
            row = dict(
                before={"q_deg": ORIGIN.tolist()},
                after={"q_deg": q.tolist()},
                result=r,
                complete=not fault,
                moved=not fault,
            )
            with (
                patch.object(approach, "trial", return_value=row) as trial,
                self.assertRaises(RuntimeError),
            ):
                self.batch([ORIGIN, ORIGIN, q, q])
            trial.assert_called_once()

    def test_profile_requires_mode_echo_and_completion(self):
        profile = dict(
            ok=True,
            firmware=jog.FIRMWARE,
            zone_revision=STATION,
            axis=3,
            advance=True,
            glide=True,
        )
        initial = dict(
            q_deg=ORIGIN.tolist(), drive_state=[0] * 6, ok=True, timeout_ticks=2000
        )
        ready = dict(
            profile,
            phase="ready",
            q_deg=initial["q_deg"],
            delta_deg=4,
            duration_ms=4360,
            token=37,
        )
        done = dict(
            profile,
            phase="done",
            disabled=True,
            failed_axis=0,
            reason="complete",
            out_deg=4,
            pm_deg=4,
            back_deg=4,
            cycles=545,
        )
        from unittest.mock import Mock

        usb = Mock()

        def run(first, last):
            usb.command.side_effect = [
                dict(profile, phase="idle"),
                initial,
                first,
                last,
                initial,
            ]
            return jog.trial(usb, 3, 1, 4, previous=ORIGIN, advance=True, glide=True)

        with patch(
            "jog.Path.read_text", return_value=json.dumps(dict(revision=STATION))
        ):
            result = run(ready, done)
            self.assertTrue(result["complete"] and result["moved"])
            self.assertFalse(result["roundtrip"])
            self.assertEqual(usb.command.call_args_list[2].args, ("profile 3 + 4",))
            self.assertFalse(run(ready, dict(done, glide=False))["complete"])
            with self.assertRaises(RuntimeError):
                run(dict(ready, glide=False), done)
            self.assertEqual(usb.command.call_args.args, ("estop",))


class PreviewTests(TestCase):
    def setUp(self):
        self.manual = dict(
            revision=STATION,
            at="offline",
            phase="fault",
            actuation=False,
            q_deg=[-92.6, 43.65, 55.18, -1.63, 11.74, -92.41],
            drive_state=[0] * 6,
        )

    def test_manual_origin_is_explicit(self):
        q = np.array(self.manual["q_deg"])
        self.assertEqual(choose(q, 1, origin=approach.MANUAL_ORIGIN), (5, 1))
        with self.assertRaises(RuntimeError):
            choose(q, 1)
        with self.assertRaises(RuntimeError):
            choose(q, 1, origin=q)

    def test_point_and_repeated_protocol(self):
        import home_preview

        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            m, r, t = home_preview.check(
                self.manual, origin=approach.MANUAL_ORIGIN, point_seed=48
            )
            a = r["with_gravity_model"]
            self.assertTrue(a["completed"])
            self.assertFalse(a["actuation"] or a["motion_permitted"])
            self.assertEqual(a["target"]["request"]["xyz_mm"], [7, -122, 178])
            self.assertEqual(
                [leg["kind"] for leg in a["moves"]], ["hold", "joints", "point"]
            )
            self.assertEqual(len(t), a["cycles"] * 5 + 1)
            home, end = a["moves"][-2:]
            np.testing.assert_allclose(home["end_deg"], STAGE, atol=0.1)
            np.testing.assert_allclose(home["end_deg"], end["start_deg"])
            np.testing.assert_allclose(end["end_tcp"][:3], [7, -122, 178], atol=0.1)
            self.assertFalse(r["without_feedforward"]["completed"])
            self.assertNotIn(
                "point", [x["kind"] for x in r["without_feedforward"]["moves"]]
            )
            log = home_preview.repeat_virtual(m, a, 2)
            self.assertFalse(log["actuation"])
            first, second = log["rounds"]
            self.assertEqual(second["start_ms"] - first["stop_ms"], 1800000)
            for row in (first, second):
                self.assertEqual(
                    [j["target"]["kind"] for j in row["legs"]], ["MOVEJ", "MOVEP"]
                )
                for j in row["legs"]:
                    self.assertEqual(
                        [e["status"] for e in j["transitions"]],
                        ["ACCEPTED", "RUNNING", "SETTLING", "DONE"],
                    )
            with (
                patch(
                    "replay_v1.Loopback.run", side_effect=ValueError("lease_expired")
                ) as execute,
                self.assertRaisesRegex(ValueError, "lease_expired"),
            ):
                home_preview.repeat_virtual(m, a, 2)
            execute.assert_called_once()
            self.assertEqual(self.manual["phase"], "fault")

    def test_target_parameters(self):
        import home_preview

        m = approach.Check()
        xyz = [7, -122, 178]
        angles = [-88, 50, 110, 2, 61, -88]
        rpy = [-124, 3, -175]
        waypoint = home_preview.select_target(m, xyz=xyz, rpy=rpy)
        np.testing.assert_allclose(waypoint["end_tcp"], xyz + rpy, atol=0.001)
        joint = home_preview.select_target(m, angles=angles, seconds=12)
        np.testing.assert_allclose(joint["end_deg"], angles, atol=0.001)
        self.assertEqual(joint["request"]["duration_s"], 12)
        for bad in (
            dict(angles=REFERENCE.tolist()),
            dict(angles=angles[:5]),
            dict(angles=[180] + angles[1:]),
            dict(xyz=[1000] * 3),
            dict(rpy=rpy),
            dict(angles=angles, xyz=xyz),
            dict(xyz=xyz, rpy=[181, 0, 0]),
            dict(xyz=xyz, seconds=1.001),
            dict(xyz=xyz, seconds=float("nan")),
            dict(xyz=xyz, point_seed=1),
        ):
            with self.subTest(bad=bad), self.assertRaises((RuntimeError, ValueError)):
                home_preview.select_target(m, **bad)

    def test_angles_and_missing_reply(self):
        import home_preview
        from tools.six_loop import run

        angles = [-88, 50, 110, 2, 61, -88]
        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            _, r, _ = home_preview.check(
                self.manual, origin=approach.MANUAL_ORIGIN, angles=angles, seconds=12
            )
            a = r["with_gravity_model"]
            self.assertTrue(a["completed"])
            self.assertEqual(a["moves"][-1]["kind"], "angles")
            np.testing.assert_allclose(a["moves"][-1]["end_deg"], angles, atol=0.1)
            kwargs = dict(
                snapshot=self.manual,
                expected_revision=STATION,
                joints=STAGE.tolist(),
                duration_ms=30000,
            )
            b = run(**kwargs, drop_axis=5, point_xyz_mm=[7, -122, 178])
            self.assertFalse(b["completed"])
            self.assertEqual(b["failed_move"], "hold")
            self.assertEqual(b["moves"], [])
            for bad in (
                dict(point_xyz_mm=[1, 2, 3], next_joints=angles),
                dict(point_rpy_deg=[0, 0, 0]),
                dict(next_joints=[0]),
                dict(point_xyz_mm=[0, 0, np.nan]),
            ):
                with self.assertRaises(ValueError):
                    run(**kwargs, **bad)

    def test_offline_only(self):
        import home_preview

        snap = dict(
            revision=STATION,
            at="offline",
            q_deg=[-92.73, 15.29, 23.17, -0.38, 16.77, -92.4],
            drive_state=[0] * 6,
        )
        with (
            patch("m6.USB.__init__", side_effect=AssertionError("USB")),
            patch("tools.six_loop.initial", side_effect=AssertionError("archive")),
        ):
            with self.assertRaises(RuntimeError):
                home_preview.check(dict(snap, revision="other"))
            with self.assertRaises(RuntimeError):
                home_preview.check(dict(snap, drive_state=[1] * 6))
            m, r, t = home_preview.check(snap)
            self.assertTrue(r["with_gravity_model"]["completed"])
            self.assertFalse(r["with_gravity_model"]["actuation"])
            self.assertFalse(r["with_gravity_model"]["motion_permitted"])
            self.assertLess(abs(np.degrees(t[-1, 2]) - 117), 0.1)
            self.assertGreater(r["with_gravity_model"]["clearance_mm"], 0)
            self.assertFalse(r["without_feedforward"]["gravity_feedforward"])


class TelemetryTests(TestCase):
    def setUp(self):
        self.info = dict(
            ok=True,
            firmware=jog.FIRMWARE,
            phase="fault",
            axis=5,
            reason="not_retained",
            disabled=True,
            cycles=2,
            trace_count=2,
            last_deg=1.14,
        )
        self.first = dict(
            ok=True,
            n=0,
            ms=0,
            mask=63,
            ref=0.0,
            motor=[0.0] * 6,
            out=[0.0] * 6,
            v=[0.0] * 6,
            effort=[0.0] * 6,
        )
        self.last = dict(
            self.first,
            n=1,
            ms=8,
            ref=0.5,
            motor=[0] * 4 + [0.51, 0],
            out=[0] * 4 + [0.93, 0],
        )

    def test_cached_only(self):
        from jog_plot import render

        with patch(
            "jog.ask", side_effect=[self.info, self.first, self.last, self.info]
        ) as ask:
            svg = render(jog.trace(None))
            self.assertIn("+1.140°", svg)
            self.assertEqual(
                [c.args[1] for c in ask.call_args_list],
                ["info", "trace 0", "trace 1", "info"],
            )

    def test_passive_velocity_uses_only_valid_feedback(self):
        from jog_plot import velocity_plot

        info = dict(self.info, axis=3, failed_axis=5, cycles=1, reason="velocity")
        last = dict(self.last, mask=28, v=[0, 0, 0.01221, 0, 0.05128, 0])
        report = dict(info=info, samples=[self.first, last])
        self.assertIn("0.05128", velocity_plot(report))
        for change in (dict(mask=12), dict(mask=24), dict(v=[0] * 6), dict(ms=16)):
            with self.assertRaises(ValueError):
                velocity_plot(dict(report, samples=[self.first, dict(last, **change)]))

    def test_require_disable_and_contiguous_trace(self):
        for k, v in [("phase", "run"), ("disabled", False), ("trace_count", 901)]:
            with (
                patch("jog.ask", return_value=dict(self.info, **{k: v})) as read,
                self.assertRaises(RuntimeError),
            ):
                jog.trace(None)
            read.assert_called_once()
        for bad in [
            dict(self.last, mask=3),
            dict(self.last, n=0),
            dict(self.last, ms=16),
            dict(self.last, v=[1] * 5),
        ]:
            with (
                patch("jog.ask", side_effect=[self.info, self.first, bad]),
                self.assertRaises(RuntimeError),
            ):
                jog.trace(None)

    def test_snapshot_does_not_ack_fault_or_move(self):
        info = dict(self.info, zone_revision=STATION)
        report = dict(
            info=info,
            axes=[
                dict(mapping_ok=True, timeout_ticks=2000, q_deg=x, speed_rad_s=0)
                for x in ORIGIN
            ],
        )
        with (
            patch("jog.inspect", return_value=report),
            patch("jog.time.sleep"),
            patch("jog.state", return_value=dict(q_deg=ORIGIN.tolist())),
            patch("jog.ask", side_effect=AssertionError("unexpected command")),
        ):
            snap = jog.snapshot(None)
            self.assertEqual(snap["q_deg"], ORIGIN.tolist())
            self.assertEqual(snap["phase"], "fault")
            report["axes"][3]["q_deg"] += 0.2
            with self.assertRaises(RuntimeError):
                jog.snapshot(None)
