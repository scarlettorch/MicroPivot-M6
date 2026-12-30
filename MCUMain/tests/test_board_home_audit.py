from unittest import TestCase
from unittest.mock import Mock, patch
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from tools import board_home_audit as audit


def window(k):
    q = audit.SYNC_STAGE.copy()
    q[1] -= 2
    u = min(k + 19, 40) / 40
    return dict(
        ok=True,
        kind="home-audit",
        actuation=False,
        motion_permitted=False,
        zone_revision=audit.STATION,
        observed_disabled_mask=63,
        watchdog_ok_mask=63,
        period_us=5000,
        samples=41,
        start=k,
        next=min(41, k + 20),
        token=100 + k if k < 40 else 0,
        drift_deg=0.001,
        origin_deg=q.tolist(),
        q_deg=q.tolist(),
        gravity_nm=[0.0] * 6,
        reference_deg=(
            q + (audit.SYNC_STAGE - q) * u**3 * (10 - 15 * u + 6 * u * u)
        ).tolist(),
        peak_nm=[0.0] * 6,
        max_us=4350,
        overruns=0,
    )


class BoardHomeTests(TestCase):
    def test_windows(self):
        a, b, c = map(window, (0, 20, 40))
        audit.check_window(a)
        audit.check_window(b, a)
        audit.check_window(c, b)
        for update in (
            dict(token=100),
            dict(token=0),
            dict(next=39),
            dict(start=21),
            dict(reference_deg=a["reference_deg"]),
            dict(q_deg=[0] * 6),
            dict(actuation=True),
            dict(motion_permitted=True),
            dict(observed_disabled_mask=62),
            dict(watchdog_ok_mask=0),
            dict(max_us=5010),
            dict(gravity_nm=[np.nan] * 6),
        ):
            with self.subTest(update=update), self.assertRaises(RuntimeError):
                audit.check_window(dict(b, **update), a)
        with self.assertRaises(RuntimeError):
            audit.check_window(c, c)
        with self.assertRaisesRegex(RuntimeError, "audit_stop"):
            audit.check_window(dict(ok=False, error="audit_stop"))

    @patch("tools.board_home_audit.joint_monitor.check_feedback")
    @patch("tools.board_home_audit.joint_monitor.capture")
    @patch("tools.board_home_audit.desk_hold.controller")
    def test_no_enable_or_ack(self, controller, capture, check):
        controller.return_value = dict(
            home_audit=True,
            fault=0,
            aux_contact="closed",
            desk_inhibit=False,
            aux_latched=True,
            observed_disabled_mask=63,
            watchdog_ok_mask=63,
        )
        q = window(0)["q_deg"]
        capture.return_value = dict(q_deg=q)
        usb = Mock()
        usb.command.side_effect = [
            window(0),
            window(20),
            window(40),
            dict(q_deg=q, timeout_ticks=[2000] * 6),
        ]
        with TemporaryDirectory() as tmp:
            rows, _ = audit.capture(usb, Path(tmp))
        self.assertEqual(len(rows), 3)
        self.assertEqual(
            [c.args[0] for c in usb.command.call_args_list],
            ["home-audit", "audit-next 100", "audit-next 120", "inspect"],
        )
        usb.reset_mock()
        usb.command.side_effect = [window(0), dict(ok=False, error="audit_stop")]
        with (
            TemporaryDirectory() as tmp,
            self.assertRaisesRegex(RuntimeError, "audit_stop"),
        ):
            audit.capture(usb, Path(tmp))
        self.assertEqual(usb.command.call_count, 2)
