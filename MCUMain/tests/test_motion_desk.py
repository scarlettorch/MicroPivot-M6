"""Readback, simulator and motion desk checks without a window or real USB."""

from unittest import TestCase
from unittest.mock import Mock, patch
from itertools import count
import numpy as np

from approach import MANUAL_ORIGIN, STATION, STAGE, SYNC_STAGE
import joint_monitor
import j6_cable
import desk_run
from jog import SERIAL
from model.generate import LIMIT_DEG
from motion_desk import (
    read_only,
    origin_for,
    real_target,
    real_waypoints,
    split_real_path,
    real_duration_ms,
    validate,
    validate_real_path,
)
from tools.jog_feedback_check import compare_feedback


class DeskTests(TestCase):
    def setUp(self):
        self.snap = dict(
            phase="fault",
            serial=SERIAL,
            drive_state=[0] * 6,
            revision=STATION,
            q_deg=MANUAL_ORIGIN.tolist(),
            source="signed_xout",
            span_deg=[0.02] * 6,
            at="sim",
            actuation=False,
        )

    def test_origin(self):
        np.testing.assert_equal(origin_for(self.snap), MANUAL_ORIGIN)
        for change in (
            dict(phase="run"),
            dict(source="stale"),
            dict(serial="different"),
            dict(actuation=True),
            dict(span_deg=[0.1] * 6),
            dict(q_deg=[0] * 6),
        ):
            with self.assertRaises((RuntimeError, ValueError)):
                origin_for(dict(self.snap, **change))

    def test_read_only(self):
        usb = Mock()
        q = self.snap["q_deg"]

        def respond(cmd):
            if cmd == "info":
                return dict(
                    ok=True,
                    firmware="jog-v7",
                    phase="fault",
                    zone_revision=STATION,
                    disabled=True,
                )
            if cmd.startswith("axis "):
                axis = int(cmd[5:])
                return dict(
                    ok=True,
                    id=axis,
                    drive_state=0,
                    timeout_ticks=2000,
                    mapping_ok=True,
                    mode_id=1,
                    limit_deg=LIMIT_DEG[axis - 1],
                    ratio=40 if axis < 4 else 10,
                    motor_c=25,
                    mos_c=26,
                    pm_rad=0,
                    mit_rad=0,
                    effort_nm=0,
                    q_deg=q[axis - 1],
                    speed_rad_s=0,
                )
            self.assertEqual(cmd, "state")
            return dict(ok=True, drive_state=[0] * 6, timeout_ticks=2000, q_deg=q)

        usb.command.side_effect = respond
        with (
            patch("desk_run.native_port", return_value=None),
            patch("joint_monitor.DEVICE") as device,
            patch("jog.USB", return_value=usb),
            patch("jog.time.sleep"),
            patch("bench_feedback.time.monotonic", side_effect=count(0, 0.125)),
        ):
            device.exists.return_value = False
            snap = read_only()
            self.assertEqual(snap["phase"], "fault")
            self.assertIsNone(origin_for(snap))
            self.assertFalse(snap["observation"]["motion_permitted"])
            usb.port.close.assert_called_once()
            usb.command.side_effect = TimeoutError()
            with self.assertRaises(TimeoutError):
                read_only()
            self.assertEqual(usb.port.close.call_count, 2)

    def test_invalid_mode(self):
        with self.assertRaises(ValueError):
            validate(self.snap, 3, [], 10, 1, 1800)

    def test_real_target_uses_home_or_validated_preview(self):
        with patch("motion_desk.desk_run.load_home", return_value=[1, 2, 3, 4, 5, 6]):
            self.assertEqual(real_target(2, {"with_gravity_model": {}}), [1, 2, 3, 4, 5, 6])
        result = {"with_gravity_model": {"target": {"end_deg": [-1, 2, 3, -4, 5, -6]}}}
        self.assertEqual(real_target(0, result), [-1, 2, 3, -4, 5, -6])
        with self.assertRaises(RuntimeError):
            real_target(0, {"with_gravity_model": {"target": None}})

    def test_real_path_rechecks_live_pose_and_cable(self):
        current = np.array([-91.9, 58.7, 74.6, -2.2, 69.4, -83.1])
        target = current.copy()
        target[0] += 1
        np.testing.assert_allclose(validate_real_path(current, target), target)
        large = target.copy()
        large[0] += 60
        np.testing.assert_allclose(validate_real_path(current, large), large)
        illegal = target.copy()
        illegal[2] = 125
        with self.assertRaises((RuntimeError, ValueError)):
            validate_real_path(current, illegal)
        cable = target.copy()
        cable[5] = j6_cable.HIGH + 1
        with self.assertRaises(RuntimeError):
            validate_real_path(current, cable)

    def test_real_path_defaults_to_one_segment_and_can_split_explicitly(self):
        current = np.array([-90.0, 0.0, 0.0, 0.0, 0.0, -104.31])
        target = current + np.array([45.0, -41.0, 39.0, 0.0, 0.0, 18.0])
        [one] = split_real_path(current, target)
        np.testing.assert_allclose(one, target)
        legs = split_real_path(current, target, 20.0)
        previous = current
        for leg in legs:
            self.assertLessEqual(max(abs(np.subtract(leg, previous))), 20.0)
            previous = np.asarray(leg)
        np.testing.assert_allclose(previous, target)

    def test_reset_real_duration_matches_preview(self):
        result = {"with_gravity_model": {"moves": [{}, {"duration_ms": 34295}]}}
        self.assertEqual(real_duration_ms(2, result, 10000), 34296)
        self.assertEqual(real_duration_ms(2, result, 100000), 100000)
        self.assertEqual(real_duration_ms(1, result, 10000), 10000)

    def test_real_waypoints_include_home_before_pose_target(self):
        result, _ = validate(
            self.snap,
            0,
            [13, -111, 195, -125.87775, 2.65913, -178.61192],
            10,
            1,
            0,
        )
        current = np.asarray(self.snap["q_deg"], dtype=float)
        legs = real_waypoints(0, result, current, 10000)
        self.assertGreater(len(legs), 1)
        previous = current
        for goal, duration in legs:
            self.assertGreaterEqual(duration, 1000)
            self.assertEqual(duration % 8, 0)
            previous = np.asarray(goal)
        np.testing.assert_allclose(
            previous,
            result["with_gravity_model"]["target"]["end_deg"],
            atol=1e-8,
        )

    def test_desk_preview_accepts_eight_ms_cycle(self):
        from tools.joint_home_check import validate_plan

        row = {
            "ok": True,
            "source": "live",
            "kind": "MOVEJ",
            "zone_revision": STATION,
            "actuation": False,
            "motion_permitted": False,
            "observed_disabled_mask": 63,
            "watchdog_ok_mask": 63,
            "duration_ms": 34296,
            "period_ms": 8,
            "samples": 4288,
            "motion_timeout_ms": 51448,
            "sample_us": 1,
            "q_deg": [-92.07, 58.62, 74.65, -1.99, 69.02, -83.63],
            "mid_deg": [-92.37, 57.53, 95.82, 1.67, 67.27, -87.31],
            "end_deg": [-92.67337, 56.43652, 117.0, 5.32833, 65.51208, -91.0],
            "tcp": [3.26, -103.30, 167.59, -125.93, 3.83, -179.46],
            "peak_gravity_nm": [0.0, 0.82, 1.29, 0.02, 0.26, 0.0],
            "j6_limits_deg": [j6_cable.LOW, j6_cable.HIGH],
            "j6_margin_deg": j6_cable.MARGIN,
        }
        validate_plan(row, "live")

    def test_ack_controller(self):
        u = Mock()
        info = dict(
            ok=True,
            firmware="joint-program",
            state="monitor",
            phase=-1,
            fault=0,
            axes=6,
            usb_motion=False,
            motion_permitted=False,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
        )
        ack = dict(
            ok=True,
            actuation=False,
            motion_permitted=False,
            cleared=True,
            fault=0,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
        )
        u.command.side_effect = [dict(info, fault=1), ack, info]
        self.assertEqual(joint_monitor.acknowledge(u), ack)
        self.assertEqual(
            [i.args[0] for i in u.command.call_args_list], ["info", "ack-fault", "info"]
        )
        stopped = dict(info, desk_inhibit=True)
        for after in (stopped, info):
            u.command.side_effect = [stopped, dict(ack, cleared=False), after]
            with self.assertRaises(RuntimeError):
                joint_monitor.acknowledge(u)
        u.command.side_effect = [
            stopped,
            dict(ack, cleared=False),
            dict(info, desk_inhibit=False),
        ]
        self.assertTrue(joint_monitor.acknowledge(u)["desk_released"])
        for bad in (
            dict(ack, actuation=True),
            dict(ack, observed_disabled_mask=31),
            dict(ack, ok=False, error="drive", axis=5),
        ):
            u.command.side_effect = [dict(info, fault=1), bad, info]
            with self.assertRaises(RuntimeError):
                joint_monitor.acknowledge(u)
        u.command.reset_mock()
        u.command.side_effect = [dict(info, state="running")]
        with self.assertRaises(RuntimeError):
            joint_monitor.acknowledge(u)
        u.command.assert_called_once_with("info")

    def monitor_samples(self):
        info = dict(
            ok=True,
            firmware="joint-program",
            state="monitor",
            usb_motion=False,
            motion_permitted=False,
            watchdog_ok_mask=63,
            phase=-1,
            fault=0,
            axes=6,
        )
        q = [-92.9, 38.0, 59.95, 2.84, 63.57, -92.29]
        pm = np.radians(q) * [1, 1, 1, 1, -1, 1]
        rows = [
            dict(
                ok=True,
                actuation=False,
                motion_permitted=False,
                observed_disabled_mask=63,
                zone_revision=STATION,
                sample_us=(k + 1) * 250000,
                q_deg=q,
                pm_rad=pm.tolist(),
                speed_rad_s=[0.00244] * 6,
                gravity_model_nm=[0.0] * 6,
                stage_deg=STAGE.tolist(),
                wrist_first_path_ok=True,
                watchdog_ok_mask=63,
            )
            for k in range(17)
        ]
        return info, rows

    def encoder_samples(self):
        info, rows = self.monitor_samples()
        info.update(
            stop_feedback="encoder",
            power_feedback=False,
            stop_window_ms=3000,
            max_gap_ms=500,
        )
        for i, row in enumerate(rows):
            row.update(
                timeout_ticks=[2000] * 6,
                quiet_ms=i * 250,
                stop_state="observed_still" if i >= 12 else "sampling",
            )
        return info, rows

    def synchronous_samples(self):
        info, rows = self.encoder_samples()
        info.update(observed_disabled_mask=63)
        for r in rows:
            r["wrist_first_path_ok"] = False
            r["q_deg"][5] = -86.0
            r["pm_rad"][5] = float(np.radians(-86.0))
            r["stage_deg"] = SYNC_STAGE.tolist()
        boot = dict(ok=False, error="workcell", actuation=False, motion_permitted=False)
        live = dict(
            ok=True,
            kind="MOVEJ",
            source="live",
            zone_revision=STATION,
            sample_us=rows[-1]["sample_us"] + 10000,
            q_deg=rows[-1]["q_deg"],
            actuation=False,
            motion_permitted=False,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
            duration_ms=34300,
            motion_timeout_ms=51450,
            period_ms=5,
            samples=6861,
            peak_gravity_nm=[0] * 6,
            tcp=[0] * 6,
            mid_deg=((np.array(rows[-1]["q_deg"]) + SYNC_STAGE) / 2).tolist(),
            end_deg=SYNC_STAGE.tolist(),
            j6_limits_deg=[j6_cable.LOW, j6_cable.HIGH],
            j6_margin_deg=j6_cable.MARGIN,
        )
        return info, rows, boot, live

    def test_cable_window_is_absolute_across_moves_and_restarts(self):
        from home_preview import select_target
        from approach import Check

        for direction in (-1, 1):
            edge = j6_cable.HIGH if direction == 1 else j6_cable.LOW
            self.assertTrue(j6_cable.allowed(edge, 0))
            self.assertFalse(j6_cable.allowed(edge + direction * 0.001, 0))
            self.assertFalse(j6_cable.allowed(edge - direction * 1.9))
            with self.assertRaises(RuntimeError):
                j6_cable.check_trace(
                    [0, edge + direction, 0]
                )
        model = Check()
        for deg in (j6_cable.LOW + 1, j6_cable.HIGH - 1):
            with self.assertRaisesRegex(RuntimeError, "J6 限位"):
                select_target(
                    model,
                    angles=[-88, 50, 110, 2, 61, deg],
                    stage=SYNC_STAGE.copy(),
                    seconds=20,
                )
        for seed in range(12):
            result = select_target(model, point_seed=seed, stage=SYNC_STAGE)
            self.assertTrue(j6_cable.allowed(result["end_deg"][5]))

    def test_disabled_axis_stats(self):
        from tools.joint_home_check import summarize_axes

        row = dict(
            actuation=False,
            motion_permitted=False,
            status_only_proxy=True,
            cycles=120,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
            over_0_01=12,
            over_preview=0,
            axis_over_0_01=[0, 0, 0, 7, 8, 0],
            axis_over_preview=[0] * 6,
            peak_cycle=[1] * 6,
            max_temp_c=[27] * 6,
            peak_raw_rad_s=[0.00244] * 3 + [0.02198, -0.03663, 0.00733],
            peak_step_deg=[0.007] * 6,
            span_deg=[0.058] * 6,
            max_abs_nm=[0.04] * 6,
        )
        self.assertIsNone(summarize_axes([dict(timing={})]))
        high = dict(
            row,
            peak_cycle=[48] * 6,
            over_preview=1,
            axis_over_preview=[0, 0, 0, 0, 1, 0],
            peak_raw_rad_s=[0.00244] * 3 + [0.02198, 0.05128, 0.00733],
            peak_step_deg=[-0.008] * 6,
        )
        axes = summarize_axes([dict(timing=row), dict(timing=high)])
        self.assertEqual(axes[4]["peak_window"], 2)
        self.assertEqual(axes[4]["peak_cycle"], 48)
        self.assertEqual(axes[4]["peak_step_deg"], -0.008)
        self.assertEqual(axes[4]["over_0_01"], 16)
        self.assertEqual(axes[4]["over_preview"], 1)
        for change in (
            dict(peak_cycle=[0] * 6),
            dict(over_preview=1),
            dict(peak_raw_rad_s=[float("nan")] * 6),
            dict(max_temp_c=[55] * 6),
            dict(over_0_01=16),
            dict(span_deg=[0.001] * 6),
            dict(actuation=True),
        ):
            with self.assertRaises(RuntimeError):
                summarize_axes([dict(timing=dict(row, **change))])

    def test_read_only_timing_windows(self):
        from tools.joint_home_check import timing_windows

        info, rows, _, live = self.synchronous_samples()
        info.update(
            local_job=False, j6_limits_deg=live["j6_limits_deg"], j6_margin_deg=2.0
        )
        timing = dict(
            ok=True,
            actuation=False,
            motion_permitted=False,
            status_only_proxy=True,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
            cycles=120,
            reads_per_cycle=19,
            budget_us=5000,
            min_us=4400,
            mean_us=4480,
            max_us=4510,
            overruns=0,
            max_delta_deg=0.06,
        )
        row = dict(rows[-1], sample_us=live["sample_us"] + 650000)
        usb = Mock()
        usb.command.side_effect = [
            info,
            timing,
            row,
            dict(timing, overruns=1, max_us=5080),
            dict(row, sample_us=row["sample_us"] + 650000),
            info,
        ]
        result = timing_windows(usb, live)
        self.assertEqual(result["cycles"], 240)
        self.assertEqual(result["margin_us"], -80)
        self.assertEqual(
            [c.args[0] for c in usb.command.call_args_list],
            ["info", "timing", "inspect", "timing", "inspect", "info"],
        )
        for bad in (
            dict(timing, actuation=True),
            dict(timing, motion_permitted=True),
            dict(timing, observed_disabled_mask=31),
            dict(timing, watchdog_ok_mask=31),
            dict(timing, max_us=5000),
            dict(timing, status_only_proxy=False),
        ):
            usb.command.side_effect = [info, bad]
            with self.assertRaises(RuntimeError):
                timing_windows(usb, live)
        for bad in (
            dict(row, sample_us=1),
            dict(row, speed_rad_s=[0.06] * 6),
            dict(row, q_deg=[0] * 6),
        ):
            usb.command.side_effect = [info, timing, bad]
            with self.assertRaises(RuntimeError):
                timing_windows(usb, live)

    def test_sync_desk_recovers_link_and_uses_board_duration(self):
        info, rows, _, live = self.synchronous_samples()
        info.update(
            local_job=False,
            boot_retries=1,
            j6_limits_deg=live["j6_limits_deg"],
            j6_margin_deg=live["j6_margin_deg"],
        )
        broken, connected = Mock(), Mock()
        broken.command.side_effect = [info, *rows[:4], TimeoutError("lost")]
        connected.command.side_effect = [info, *rows, info, live, info]
        with (
            patch("desk_run.native_port", return_value=None),
            patch("joint_monitor.DEVICE") as device,
            patch("jog.USB", side_effect=[broken, connected]),
            patch("time.sleep"),
        ):
            device.exists.return_value = True
            snap = read_only()
        for dev in (broken, connected):
            dev.port.close.assert_called_once()
            self.assertTrue(
                all(
                    call.args[0] in ("info", "inspect", "home-preview")
                    for call in dev.command.call_args_list
                )
            )
        self.assertEqual(snap["source"], "joint-movej")
        self.assertEqual(snap["feedback"]["samples"], rows)
        self.assertIsNone(origin_for(snap))
        for bad in (
            dict(q_deg=[0] * 6),
            dict(motion_permitted=True),
            dict(actuation=True),
        ):
            with self.assertRaises(RuntimeError):
                origin_for(dict(snap, **bad))
        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            result, trajectory = validate(snap, 2, [], 10, 1, 0)
        r = result["with_gravity_model"]
        self.assertTrue(r["completed"])
        self.assertFalse(r["wrist_first"] or r["motion_permitted"] or r["actuation"])
        self.assertEqual(r["retention_model"], "simulated_passive")
        self.assertEqual(r["moves"][1]["duration_ms"], live["duration_ms"])
        self.assertEqual(r["moves"][1]["held_ms"], 5000)
        np.testing.assert_allclose(
            np.degrees(trajectory[-1]), desk_run.load_home(), atol=0.05
        )

    def test_sync_preview_quantizes_eight_ms_board_duration_for_fixture(self):
        info, rows, _, live = self.synchronous_samples()
        live.update(
            duration_ms=34296,
            motion_timeout_ms=51448,
            period_ms=8,
            samples=4288,
        )
        # The board reports the center tick, rounded down for an odd step count.
        u = 2143 / 4287
        start = np.asarray(live["q_deg"])
        live["mid_deg"] = (start + (SYNC_STAGE - start) * u**3 * (10 - 15*u + 6*u*u)).tolist()
        from tools.joint_home_check import synchronized_snapshot

        snap = synchronized_snapshot(joint_monitor.feedback_snapshot(rows, "sim"), live)
        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            result, _ = validate(snap, 2, [], 10, 1, 0)
        run = result["with_gravity_model"]
        self.assertTrue(run["completed"])
        self.assertEqual(run["moves"][1]["duration_ms"], 34296)
        self.assertEqual(run["moves"][1]["motion_timeout_ms"], 51448)

    def test_independent_synchronous_preview_after_invalid_boot(self):
        from tools.joint_home_check import collect

        info, rows, boot, live = self.synchronous_samples()
        for change in (
            {},
            dict(actuation=True),
            dict(sample_us=1),
            dict(q_deg=[0] * 6),
            dict(end_deg=[0] * 6),
            dict(watchdog_ok_mask=31),
            dict(samples=1),
            dict(j6_limits_deg=[-181, 180]),
            dict(j6_margin_deg=0),
            dict(mid_deg=[0] * 6),
        ):
            usb = Mock()
            usb.command.side_effect = [
                info,
                boot,
                info,
                *rows,
                info,
                dict(live, **change),
                info,
            ]
            with patch("joint_monitor.time.sleep"):
                if change:
                    with self.assertRaises(RuntimeError):
                        collect(usb)
                else:
                    old, snap, plan = collect(usb)
                    self.assertFalse(old["ok"])
                    self.assertEqual(snap["source"], "disabled_feedback")
                    self.assertFalse(snap["motion_permitted"])
                    self.assertEqual(live, plan)
                    from tools.home_recovery import observation

                    self.assertEqual(
                        observation(dict(snapshot=snap, live=plan)), (snap, plan)
                    )
                    with self.assertRaises(RuntimeError):
                        observation(dict(snapshot=dict(snap, q_deg=[0] * 6), live=plan))
                    stale = dict(plan, sample_us=rows[-1]["sample_us"] + 500001)
                    with self.assertRaises(RuntimeError):
                        observation(dict(snapshot=snap, live=stale))
            self.assertTrue(
                all(
                    c.args[0] in ("info", "inspect", "home-boot", "home-preview")
                    for c in usb.command.call_args_list
                )
            )

    def test_fresh_read_after_link_loss(self):
        from tools import joint_home_check as review

        first, second = Mock(), Mock()
        discarded = Mock()
        with (
            patch.object(review, "USB", side_effect=[first, second]),
            patch.object(
                review, "collect", side_effect=[TimeoutError("link"), "new"]
            ) as capture,
            patch("time.sleep"),
        ):
            self.assertEqual(review.collect_fresh(on_disconnect=discarded), "new")
        self.assertEqual([c.args[0] for c in capture.call_args_list], [first, second])
        first.port.close.assert_called_once()
        second.port.close.assert_called_once()
        discarded.assert_called_once_with("link")

    def test_no_fault_retry_or_unbounded_reconnect(self):
        from tools import joint_home_check as review

        for failure, calls in ((RuntimeError("drive"), 1), (TimeoutError(), 2)):
            with (
                patch.object(review, "USB") as usb,
                patch.object(review, "collect", side_effect=failure),
                patch("time.sleep"),
                self.assertRaises(type(failure)),
            ):
                review.collect_fresh()
            self.assertEqual(usb.call_count, calls)
            self.assertEqual(usb.return_value.port.close.call_count, calls)

    def test_encoder_stop_feedback(self):
        info, rows = self.encoder_samples()
        usb = Mock()
        usb.command.side_effect = [info, *rows, info]
        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture(usb)
        self.assertEqual(snap["stop_feedback"], "encoder")
        self.assertNotIn("motion_blocker", snap)
        self.assertNotIn("power_feedback", snap)
        joint_monitor.validate(dict(snap, power_feedback=False))
        self.assertFalse(snap["motion_permitted"])
        self.assertIn("停稳", joint_monitor.stop_text(rows[-1]))
        joint_monitor.validate(snap)
        for change in (
            dict(stop_state="moving"),
            dict(quiet_ms=2999),
            dict(quiet_ms=True),
            dict(quiet_ms=5500),
            dict(stop_state="ok"),
            dict(stop_state="watchdog_mismatch", quiet_ms=0),
        ):
            with self.assertRaises(RuntimeError):
                joint_monitor.check_feedback(dict(rows[-1], **change))
        for change in (
            dict(quiet_ms=0, stop_state="sample_gap"),
            dict(quiet_ms=2750, stop_state="sampling"),
        ):
            with self.assertRaises(RuntimeError):
                joint_monitor.snapshot([*rows[:-1], dict(rows[-1], **change)], "sim")
        usb.command.side_effect = [info, self.monitor_samples()[1][0]]
        with self.assertRaisesRegex(RuntimeError, "停稳反馈"):
            joint_monitor.capture(usb)
        for change in (
            dict(max_gap_ms=700),
            dict(stop_window_ms=0),
        ):
            usb.command.side_effect = [dict(info, **change)]
            with self.assertRaisesRegex(RuntimeError, "观测参数"):
                joint_monitor.capture(usb)

    def test_shared_supply_does_not_require_a_power_input(self):
        info, rows = self.encoder_samples()
        del info["power_feedback"]
        usb = Mock()
        usb.command.side_effect = [info, *rows, info]
        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture(usb)
        self.assertNotIn("power_feedback", snap)
        self.assertEqual(snap["stop_feedback"], "encoder")
        self.assertTrue(snap["observation"]["observed_still"])
        self.assertFalse(snap["motion_permitted"])
        for samples in (0, 12, 16, 17):
            usb.command.side_effect = [info, *rows[:samples], TimeoutError("USB")]
            with patch("joint_monitor.time.sleep"), self.assertRaises(TimeoutError):
                joint_monitor.capture(usb, diagnostics=True)

    def test_encoder_timeout_configuration_mismatch(self):
        info, rows = self.encoder_samples()
        info["watchdog_ok_mask"] = 31
        for r in rows:
            r.update(
                watchdog_ok_mask=31,
                timeout_ticks=[2000] * 5 + [0],
                stop_state="watchdog_mismatch",
                quiet_ms=0,
            )
        usb = Mock()
        usb.command.side_effect = [info, *rows, info]
        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture(usb, diagnostics=True)
        self.assertEqual(snap["source"], "display_only")
        self.assertIn("未确认停稳", snap["reason"])
        self.assertFalse(snap["motion_permitted"])

    def test_watchdog_readback(self):
        info, rows = self.monitor_samples()
        example = dict(rows[0], timeout_ticks=[2000] * 6)
        joint_monitor.check_feedback(example)
        self.assertIn("100 ms", joint_monitor.watchdog_text(example))
        for invalid in ([0] * 6, [2000] * 5, [True] * 6, None):
            with self.assertRaises(RuntimeError):
                joint_monitor.check_feedback(dict(example, timeout_ticks=invalid))
        off = [dict(r, timeout_ticks=[0] * 6, watchdog_ok_mask=0) for r in rows]
        self.assertIn("均为 0", joint_monitor.watchdog_text(off[0]))
        off[-1]["timeout_ticks"][4] = 3000
        self.assertIn("J5=3000", joint_monitor.watchdog_text(off[-1]))
        with self.assertRaisesRegex(RuntimeError, "计数改变"):
            joint_monitor.snapshot(off, "sim")
        usb = Mock()
        usb.command.side_effect = [dict(info, watchdog_ok_mask=0), *off]
        with (
            patch("joint_monitor.time.sleep"),
            self.assertRaisesRegex(RuntimeError, "计数改变"),
        ):
            joint_monitor.capture(usb)

    def test_post_drop_replan(self):
        info, rows = self.monitor_samples()
        # No external site driver or optional diagnosis string is required
        # to sample disabled feedback. Never supply a motion permit.
        usb = Mock()
        before = [
            dict(
                rows[0],
                q_deg=[-92.9, 38, 59.95, 2.84, x, -92.29],
                wrist_first_path_ok=False,
                sample_us=(i + 1) * 250000,
            )
            for i, x in enumerate([14.36, 15.2, 28.5, 48.2, 59.0])
        ]
        after = [dict(r, sample_us=r["sample_us"] + len(before) * 250000) for r in rows]
        usb.command.side_effect = [info, *before, *after, info]
        with patch("joint_monitor.time.sleep"):
            snap = joint_monitor.capture(usb, diagnostics=True)
        self.assertEqual(snap["samples"], after)
        self.assertNotIn("motion_blocker", snap)
        self.assertEqual(snap["q_deg"][4], 63.57)
        self.assertFalse(snap["motion_permitted"])
        self.assertTrue(
            all(c.args[0] in ("info", "inspect") for c in usb.command.call_args_list)
        )

    def test_unsettled_or_outside_is_display_only(self):
        info, rows = self.monitor_samples()
        for override in [
            dict(
                wrist_first_path_ok=False,
                gravity_model_nm=None,
                q_deg=[-92, 38, 121.14, 2, 63, -92],
            ),
            dict(speed_rad_s=[0, 0, 0, 0, 0.15, 0]),
            dict(wrist_first_path_ok=False),
        ]:
            frames = [
                dict(rows[0], sample_us=(i + 1) * 250000, **override)
                for i in range(joint_monitor.MAX_SCANS)
            ]
            usb = Mock()
            usb.command.side_effect = [info, *frames, info]
            with patch("joint_monitor.time.sleep"):
                snap = joint_monitor.capture(usb, diagnostics=True)
            self.assertEqual(snap["latest"], frames[-1])
            self.assertFalse(snap["motion_permitted"])
            with self.assertRaises(ValueError):
                origin_for(snap)
            self.assertTrue(
                all(
                    c.args[0] in ("info", "inspect") for c in usb.command.call_args_list
                )
            )

    def test_joint_monitor(self):
        info, rows = self.monitor_samples()
        usb = Mock()
        usb.command.side_effect = [info, *rows, info]
        with (
            patch("desk_run.native_port", return_value=None),
            patch("joint_monitor.DEVICE") as device,
            patch("jog.USB", return_value=usb),
            patch("joint_monitor.time.sleep"),
        ):
            device.exists.return_value = True
            snap = read_only()
        self.assertEqual(
            [args.args[0] for args in usb.command.call_args_list],
            ["info"] + ["inspect"] * 17 + ["info"],
        )
        usb.port.close.assert_called_once()
        self.assertIsNone(origin_for(snap))
        self.assertNotIn("motion_blocker", snap)
        self.assertNotIn("stop_feedback", snap)
        self.assertIsNone(origin_for(dict(snap, motion_blocker="site_inputs_missing")))
        np.testing.assert_allclose(snap["encoder_offsets_deg"], 0, atol=1e-10)
        for change in (
            dict(phase="idle"),
            dict(q_deg=[0] * 6),
            dict(motion_permitted=True),
        ):
            with self.assertRaises(RuntimeError):
                origin_for(dict(snap, **change))
        for change in (
            dict(observed_disabled_mask=31),
            dict(actuation=True),
            dict(sample_us=250000),
            dict(zone_revision="stale"),
            dict(q_deg=[0] * 6),
            dict(stage_deg=[0] * 6),
            dict(wrist_first_path_ok=False),
            dict(speed_rad_s=[0.1] * 6),
        ):
            with self.assertRaises(RuntimeError):
                joint_monitor.snapshot(
                    [rows[0], dict(rows[1], **change), *rows[2:]], "sim"
                )
        with patch("jog.USB", side_effect=AssertionError("USB")):
            result, trajectory = validate(snap, 2, [], 10, 1, 0)
        run = result["with_gravity_model"]
        self.assertTrue(run["wrist_first"] and run["completed"])
        self.assertIsNone(run["moves"][0]["motion_timeout_ms"])
        self.assertEqual(run["moves"][1]["duration_ms"], 34300)
        self.assertEqual(run["moves"][1]["motion_timeout_ms"], 51450)
        self.assertEqual(run["moves"][1]["held_ms"], 5000)
        np.testing.assert_allclose(
            np.degrees(trajectory[-1]), desk_run.load_home(), atol=0.05
        )

    def test_wrist_program_replans_each_round(self):
        _, rows = self.monitor_samples()
        q = [-92.67, -1.99, 11.10, -10.82, -9.88, -91.93]
        for row in rows:
            row["q_deg"] = q
            row["pm_rad"] = (np.radians(q) * [1, 1, 1, 1, -1, 1]).tolist()
        snap = joint_monitor.snapshot(rows, "sim")
        pose = [8, -127, 180, -125.87775, 2.65913, -178.61192]
        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            result, _ = validate(snap, 0, pose, 10, 2, 1800)
        first, second = result["protocol"]["rounds"]
        self.assertEqual(second["start_ms"] - first["stop_ms"], 1800000)
        for run in (first, second):
            self.assertEqual([m["held_ms"] for m in run["legs"]], [300, 5000, 0])
            self.assertEqual(
                [(m["start_mode"], m["end_mode"]) for m in run["legs"]],
                [("LOCKED", "READY"), ("READY", "READY"), ("READY", "LOCKED")],
            )
        a, b, _ = first["legs"]
        self.assertGreater(
            a["target"]["duration_s"], second["legs"][0]["target"]["duration_s"]
        )
        self.assertEqual(
            round((a["target"]["duration_s"] + b["target"]["duration_s"]) * 1000)
            + a["held_ms"],
            result["with_gravity_model"]["moves"][1]["duration_ms"],
        )
        via = q.copy()
        via[4] = STAGE[4]
        np.testing.assert_allclose(a["target"]["q_deg"], via, atol=0.01)

    def test_velocity_replay(self):
        scan = [
            dict(
                id=i + 1,
                drive_state=0,
                mapping_ok=True,
                mode_id=1,
                timeout_ticks=2000,
                q_deg=q,
                speed_rad_s=0.00244 if i < 3 else 0.00733,
            )
            for i, q in enumerate(self.snap["q_deg"])
        ]
        variation = [dict(a) for a in scan]
        variation[4]["speed_rad_s"] = -0.02198
        data = dict(
            start=self.snap, end=self.snap, axes=[scan, variation], seconds=[0.02, 0.05]
        )
        with patch("m6.USB.__init__", side_effect=AssertionError("USB")):
            r = compare_feedback(data, [])
            self.assertEqual((r["accepted"], r["rejected"]), (1, 1))
            self.assertEqual((r["preview_accepted"], r["preview_rejected"]), (2, 0))
            self.assertFalse(r["actuation"])
            for speed, count_ok in ((-0.03663, 2), (-0.05128, 1)):
                variation[4]["speed_rad_s"] = speed
                self.assertEqual(
                    compare_feedback(data, [])["preview_accepted"], count_ok
                )
            variation[1]["speed_rad_s"] = 0.01221
            variation[4]["speed_rad_s"] = 0.00733
            self.assertEqual(compare_feedback(data, [])["preview_accepted"], 1)
            variation[4]["speed_rad_s"] = 0.03
            with self.assertRaises(RuntimeError):
                compare_feedback(data, [])


class RandomTargetTests(TestCase):
    def test_near_home_targets_respect_driver_envelope(self):
        home = desk_run.load_home()
        for seed in (100, 101, 102):
            angles, tcp, request = desk_run.random_plan_near(home, seed)
            self.assertEqual(request["kind"], "MOVEP")
            self.assertLessEqual(max(abs(a - b) for a, b in zip(angles, home)), 12.0)
            self.assertTrue(j6_cable.allowed(float(angles[5]), pad=5.5))
            self.assertTrue(np.isfinite(tcp).all())

    def test_far_home_target_is_selectable(self):
        home = desk_run.load_home()
        angles, tcp, request = desk_run.random_plan_near(
            home,
            6,
            xyz_mm=60,
            rpy_deg=20,
            max_joint_deg=35,
        )
        self.assertEqual(request["kind"], "MOVEP")
        self.assertGreater(
            max(abs(a - b) for a, b in zip(angles, home)), 20.0
        )
        self.assertLessEqual(
            max(abs(a - b) for a, b in zip(angles, home)), 35.0
        )
        self.assertTrue(np.isfinite(tcp).all())

    def test_minimum_duration_grows_for_large_moves(self):
        home = desk_run.load_home()
        self.assertEqual(desk_run.minimum_duration_ms(home, home, 6000), 6000)
        large = list(home)
        large[0] += 160.0
        large[1] += 40.0
        duration = desk_run.minimum_duration_ms(home, large, 6000)
        self.assertGreater(duration, 6000)
        self.assertEqual(duration % 20, 0)

    def test_next_target_waits_for_a_new_completed_target(self):
        usb = Mock()
        prior = dict(
            ok=True,
            state="running",
            phase=5,
            power=True,
            started=True,
            next_pending=False,
            next_error=False,
            run_seq=3,
            target_seq=10,
            target_done_seq=7,
        )
        arrived = dict(prior, target_seq=11, target_done_seq=8)
        telemetry = dict(
            ok=True,
            q_deg=[1.2] * 6,
            target_deg=[1.0] * 6,
        )
        usb.command.side_effect = [
            prior,
            {"ok": True, "q_deg": [0.0] * 6},
            {"ok": True, "desk_next": True},
            prior,
            dict(prior, phase=4, target_seq=11),
            arrived,
            telemetry,
        ]
        result = desk_run.next_target(usb, [1.0] * 6, 4000)
        self.assertEqual(result["target_done_seq"], 8)
        self.assertEqual(
            [call.args[0].split()[0] for call in usb.command.call_args_list],
            [
                "desk-status",
                "desk-telemetry",
                "desk-next",
                "desk-status",
                "desk-status",
                "desk-status",
                "desk-telemetry",
            ],
        )

    def test_next_target_reports_replan_rejection(self):
        usb = Mock()
        prior = dict(
            ok=True,
            state="running",
            phase=5,
            power=True,
            started=True,
            next_pending=False,
            next_error=False,
            run_seq=3,
            target_seq=10,
            target_done_seq=7,
        )
        usb.command.side_effect = [
            prior,
            {"ok": True, "q_deg": [0.0] * 6},
            {"ok": True, "desk_next": True},
            dict(
                prior,
                phase=3,
                target_seq=11,
                next_pending=False,
                next_error=True,
            ),
        ]
        with self.assertRaisesRegex(RuntimeError, "主控拒绝下一目标"):
            desk_run.next_target(usb, [1.0] * 6, 4000)

    @patch("desk_run.time.sleep")
    def test_hold_report_requires_consecutive_quiet_samples(self, sleep):
        usb = Mock()
        telemetry = dict(
            ok=True,
            q_deg=[1.0] * 6,
            target_deg=[1.0] * 6,
            velocity_rad_s=[0.01] * 6,
        )
        usb.command.side_effect = [telemetry.copy() for _ in range(6)]
        result = desk_run.hold_report(usb)
        self.assertEqual(result[2], 0)
        self.assertEqual(usb.command.call_count, 6)
        self.assertEqual(sleep.call_count, 5)

    @patch("desk_run.time.sleep")
    def test_hold_report_rejects_slow_wrist_drift(self, sleep):
        usb = Mock()
        usb.command.side_effect = [
            dict(ok=True, q_deg=[0] * 4 + [x, 0], target_deg=[0] * 6, velocity_rad_s=[0] * 6)
            for x in [0, .06, .12, .18, .24, .30, .30, .30, .30, .30]
        ]
        self.assertEqual(desk_run.hold_report(usb)[2], 4)
        self.assertEqual(usb.command.call_count, 10)

    @patch("desk_run.time.sleep")
    def test_hold_report_resets_quiet_samples_after_velocity_spike(self, sleep):
        usb = Mock()
        quiet = dict(
            ok=True,
            q_deg=[1.0] * 6,
            target_deg=[1.0] * 6,
            velocity_rad_s=[0.01] * 6,
        )
        moving = dict(quiet, velocity_rad_s=[0.25] * 6)
        usb.command.side_effect = [moving, *([quiet] * 6)]
        result = desk_run.hold_report(usb)
        self.assertEqual(result[2], 0)
        self.assertEqual(usb.command.call_count, 7)
