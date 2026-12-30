"""Offline v9 replay and fixed-URL HTTP tests with no network access."""

from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import call, patch

from m6 import ROOT, Twin
from standstill import read_state, replay, review, sample


class TestStandstill(unittest.TestCase):
    def setUp(self):
        self.dir = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.http = self.enterContext(patch("standstill.HTTPConnection"))
        log = json.loads((ROOT / "docs/commission-v9-20261222.json").read_text())["log"]
        packets = {r["command"]: r["reply"] for r in log}
        self.first = dict(
            packets["state"],
            api=9,
            zone_revision=None,
            zone_config_ok=True,
            axes=[packets[f"axis {i}"] for i in range(1, 7)],
            checked_at="2026-12-22T19:21:21.001+08:00",
        )
        self.last = deepcopy(self.first)
        self.last["checked_at"] = "2026-12-22T19:21:21.101+08:00"

    def test_recorded_archive(self):
        base = ROOT / "docs/mit-standstill-20261222"
        expected = json.loads(base.with_suffix(".json").read_text(encoding="utf-8"))
        self.assertEqual(replay(base.with_suffix(".jsonl.gz")), expected)
        self.http.assert_not_called()

    def test_offline_snapshot(self):
        snapshot = replay(ROOT / "docs/standstill-20261222-2245.jsonl.gz", snapshot=True)
        expected = json.loads((ROOT / "docs/pose-20261222-2245.json").read_text())
        # C FK uses single precision and may vary slightly between platforms.
        for actual, ref in zip(snapshot["tcp"], expected["tcp"], strict=True):
            self.assertAlmostEqual(actual, ref, delta=0.0001)
        self.assertEqual(dict(snapshot, tcp=expected["tcp"]), expected)
        self.assertEqual(snapshot["source"], "offline_snapshot")
        self.assertFalse(snapshot["actuation"])
        self.assertFalse(snapshot["calibrated"])
        self.assertFalse(snapshot["clearance_confirmed"])
        self.assertEqual(snapshot["samples"], 121)
        self.assertAlmostEqual(snapshot["q_deg"][1], -42.31374339)
        self.assertNotIn("zone_revision", snapshot)
        state = Twin(snapshot).command("state")
        for key in ("q_deg", "tcp"):
            for actual, ref in zip(state[key], snapshot[key], strict=True):
                self.assertAlmostEqual(actual, ref, delta=0.0001)
        self.http.assert_not_called()

    def test_snapshot_rejects_unvalidated_data(self):
        for change in (dict(actuation=True), dict(tool_mm=1), dict(estop=False)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                review([self.first, dict(self.last, **change)], snapshot=True)
        with self.assertRaises(ValueError):
            review([self.first], snapshot=True)
        self.http.assert_not_called()

    def test_review(self):
        self.last["axes"][0]["timeout_ticks"] = 0
        self.last["effort_nm"][3] = -0.2
        self.last["velocity_rad_s"][5] = -0.048
        path = self.dir / "review.jsonl"
        path.write_text("".join(json.dumps(r) + "\n" for r in [self.first, self.last]))
        r = replay(path)
        self.http.assert_not_called()
        self.assertEqual(r["samples"], 2)
        self.assertFalse(r["actuation"])
        self.assertEqual(r["axes"][0]["timeout_ticks"], [0, 2000])
        self.assertEqual(r["axes"][3]["peak_effort_nm"], 0.2)
        self.assertEqual(r["axes"][5]["peak_speed_rad_s"], 0.048)
        self.assertEqual(r["tcp"], self.last["tcp"])

    def test_invalid_log(self):
        path = self.dir / "broken.jsonl"
        for text in (
            "",
            "{}",
            '{"ok":true,"ok":false}',
            '{"state":NaN}',
            "null",
            "[1]",
        ):
            with self.subTest(text=text), self.assertRaises(ValueError):
                path.write_text(text)
                replay(path)
        self.http.assert_not_called()

    def test_bad_state(self):
        for changes in (
            dict(drive_state=[False] * 6),
            dict(drive_state=[0, 1, 0, 0, 0, 0]),
            dict(source="mujoco"),
            dict(api=9.0),
            dict(estop=False),
            dict(actuation=True),
            dict(axes=[]),
            dict(axes=[None] * 6),
            dict(q_deg=[False] * 6),
            dict(tool_mm=1),
            dict(tcp=[0] * 6),
            dict(zone_revision="a" * 32),
            dict(checked_at=self.first["checked_at"]),
            dict(checked_at="2026-12-23"),
            dict(velocity_rad_s=[0.7] * 6),
            dict(effort_nm=[float("inf")] * 6),
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                review([self.first, dict(self.last, **changes)])
        for change in (
            dict(ok=False),
            dict(id=1),
            dict(mode_id=2),
            dict(source="loopback"),
            dict(timeout_ticks=True),
            dict(timeout_ticks=-1),
            dict(drive_state=1),
            dict(sign=1),
            dict(xout_rad=0),
        ):
            with (
                self.subTest(change=change),
                patch.dict(self.last["axes"][4], change),
                self.assertRaises(ValueError),
            ):
                review([self.first, self.last])

    def test_sample_fixed_get_only(self):
        conn = self.http.return_value
        response = conn.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps(self.first).encode()
        report = sample(self.dir, count=2)
        self.assertEqual(conn.request.call_args_list, [call("GET", "/state")] * 2)
        self.assertEqual(
            self.http.call_args_list, [call("127.0.0.1", 8766, timeout=2)] * 2
        )
        self.assertEqual(conn.close.call_count, 2)
        self.assertEqual(report, replay(next(self.dir.glob("*.jsonl"))))
        self.assertEqual(report, json.loads(next(self.dir.glob("*.json")).read_text()))

    def test_no_redirect_or_retry(self):
        conn = self.http.return_value
        conn.getresponse.return_value.status = 301
        with self.assertRaises(ValueError):
            read_state()
        conn.request.assert_called_once_with("GET", "/state")
        conn.close.assert_called_once()

    def test_sample_stops_on_first_invalid_read(self):
        response = self.http.return_value.getresponse.return_value
        response.status = 200
        response.read.return_value = b'{"ok":false}'
        with self.assertRaises(ValueError):
            sample(self.dir, count=3)
        self.http.assert_called_once()
        self.assertFalse(list(self.dir.glob("*.json")))
