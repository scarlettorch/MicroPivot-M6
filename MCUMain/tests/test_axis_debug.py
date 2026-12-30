"""Single-axis simulator and telemetry adapter tests. No serial communication."""

from copy import deepcopy
import json
import math
from unittest import TestCase

import numpy as np

from axis_debug import AxisFixture, live_state
from m6 import ROOT
from twin_workspace import strict_loads


class AxisDebugTest(TestCase):
    def setUp(self):
        self.us = 123000
        self.s = json.loads((ROOT / 'docs/upright-20261223.json').read_text())['start']
        self.arm = AxisFixture(self.s, clock=lambda: self.us)

    def command(self, event, axis=1, **data):
        body = dict(action=event, revision=self.arm.session.revision, axis=axis)
        body.update(data)
        return self.arm.request(body)

    def step(self, count):
        for _ in range(count):
            self.us += 5000
            self.arm.tick()

    def test_jog_one_axis_and_stop_here(self):
        for i in range(1, 7):
            for direction in (-1, 1):
                q = self.arm.data.qpos.copy()
                start = math.degrees(q[i-1])
                r = self.command("hold", i)
                self.assertAlmostEqual(start, r["target_deg"], places=4)
                self.assertEqual(self.arm.model.opt.disableactuator, 63 ^ (1 << (i-1)))
                self.assertEqual(self.command("jog", i, direction=direction)["mode"], "jog")
                self.step(71)
                rest = np.arange(1, 7) != i
                self.assertTrue(np.array_equal(self.arm.data.qpos[rest], q[rest]))
                self.assertFalse(self.arm.data.qfrc_actuator[rest].any())
                q_now = math.degrees(self.arm.data.qpos[i-1])
                self.assertGreater(direction * (q_now - start), 0.15)
                held = self.command("stop", i)
                self.assertEqual(held["mode"], "hold")
                self.assertAlmostEqual(held["target_deg"], q_now, places=4)
                self.assertFalse(held["actuation"] or held["motion_permitted"])
                self.step(53)
                off = self.command("disable", i)
                self.assertEqual(off["mode"], "disabled")
                self.assertIsNone(off["target_deg"])
                self.assertFalse(any(a["drive_state"] for a in off["axes"]))
                self.assertFalse(self.arm.data.qfrc_actuator.any())
                self.assertEqual(self.arm.model.opt.disableactuator, 63)

    def test_drift_and_clock(self):
        self.command("hold", 2)
        self.us -= 1
        self.assertEqual(self.arm.snapshot()["reason"], "lease_expired")
        self.command("hold", 2)
        self.arm.data.qpos[1] += math.radians(0.51)
        self.assertEqual(self.arm.snapshot()["reason"], "feedback_fault")
        self.assertEqual(self.arm.model.opt.disableactuator, 63)

    def test_stale_requests_no_takeover(self):
        self.assertEqual(self.command("jog", direction=1)["error"], "hold_required")
        rev = self.arm.session.revision
        self.command("hold")
        self.assertEqual(self.command("jog", direction=1, revision=rev)["error"], "stale_revision")
        self.assertEqual(self.command("hold", 2)["error"], "axis_busy")
        self.assertEqual(self.command("refresh", 2)["error"], "axis_busy")
        self.assertEqual(self.command("jog", 3, direction=-1)["error"], "axis_busy")
        self.us += 799999
        self.assertEqual(self.arm.snapshot()["mode"], "hold")
        self.us += 1
        active_rev = self.arm.session.revision
        self.assertEqual(self.command("refresh", revision=active_rev)["error"], "stale_revision")
        self.assertEqual(self.arm.snapshot()["reason"], "lease_expired")
        self.assertIsNone(self.arm.snapshot()["selected"])
        self.assertEqual(self.arm.model.opt.disableactuator, 63)

    def test_jog_limit_and_expiry(self):
        self.command("hold")
        r = self.command("jog", direction=-1)
        for _ in range(9):
            self.step(40)
            self.assertEqual(self.command("refresh")["revision"], r["revision"])
        self.step(40)
        stopped = self.command("refresh", revision=r["revision"])
        self.assertEqual((stopped["mode"], stopped["reason"]), ("hold", "jog_limit"))
        self.assertAlmostEqual(stopped["target_deg"], r["target_deg"]-2, places=4)
        self.assertEqual(stopped["revision"], r["revision"]+1)
        self.step(120)
        self.assertEqual(self.arm.snapshot()["mode"], "disabled")

    def test_joint_limit(self):
        self.arm.data.qpos[1] = math.radians(74.9)
        self.command("hold", 2)
        self.command("jog", 2, direction=1)
        self.step(25)
        r = self.arm.snapshot()
        self.assertEqual(r["reason"], "joint_limit")
        self.assertEqual(r["target_deg"], 75)
        self.assertEqual(r["mode"], "hold")
        old = r["revision"] - 1
        self.assertEqual(self.command("disable", 2, revision=old)["mode"], "disabled")
        self.command("hold", 2)
        self.assertEqual(self.command("disable", 2, revision=old)["error"], "stale_revision")
        self.assertEqual(self.arm.snapshot()["mode"], "hold")

    def test_validation(self):
        for body in (None, True, "hold", {}, {"action": "stop"}, {"axis": []}):
            self.assertFalse(self.arm.request(body)["ok"])
        for change in (dict(axis=True), dict(axis=0), dict(axis=7), dict(revision=-1),
                       dict(revision=True), dict(revision=2**32), dict(direction=0),
                       dict(mode="raw"), dict(enabled=True)):
            self.assertEqual(self.command("hold", **change)["error"], "invalid_request")
        for direction in (True, 0, 1.0, None, 2, -2, 2**64):
            self.assertEqual(self.command("jog", direction=direction)["error"], "invalid_request")
        with self.assertRaises(ValueError):
            strict_loads('{"axis":1,"axis":2}')
        self.assertEqual(self.arm.snapshot()["mode"], "disabled")

    def test_real_data_has_no_write_or_leases(self):
        r = live_state(self.s, self.arm.model)
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["control"], "readonly")
        self.assertFalse(r["actuation"] or r["motion_permitted"])
        self.assertEqual(r["mode"], "readonly")
        self.assertIsNone(r["selected"])
        self.assertTrue(all(a["current_a"] is None for a in r["axes"]))
        self.assertEqual([a["q_deg"] for a in r["axes"]], self.s["q_deg"])
        for change in (dict(mode="moving"), dict(actuation=True), dict(source="mujoco"),
                       dict(axes=[]), dict(drive_state=[1] * 6), dict(velocity_rad_s=[True]*6)):
            self.assertFalse(live_state(dict(self.s, **change), self.arm.model)["ok"])
        for change in (dict(id=3), dict(drive_state=True), dict(mode_id=False),
                       dict(timeout_ticks=None), dict(mos_c=-1)):
            s = deepcopy(self.s)
            s["axes"][0].update(change)
            self.assertFalse(live_state(s, self.arm.model)["ok"])
