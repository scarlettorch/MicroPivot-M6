"""Temporary local targets only. No serial devices or fixture outputs."""

import json
import math
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import mujoco as mj

from fixture_twin import FixtureTwin, excursion
from m6 import ROOT
from j2_panel import CHECKS, Session
from trace_path import sample_path
from twin_workspace import BARE, Overlay, Workspace


class TestFixtureTwin(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))
        cls.overlay = Overlay(cls.model)

    def setUp(self):
        temp = self.enterContext(tempfile.TemporaryDirectory())
        self.path = Path(temp) / "workcell.json"
        self.job = self.path.with_name("j2-target.json")
        self.ws = Workspace(self.model, self.path)
        self.spec = dict(
            bounds={"min": [-600] * 3, "max": [600] * 3},
            keepouts=[],
            margin_mm=2,
            tool_radius_mm=0,
        )
        self.args = dict(
            mode="fixture", target=[], revision=None, spec=self.spec, request_id=1
        )
        self.q = [10, -25, 35, 10, -30, 15]
        self.pose = sample_path(self.q, BARE, "joint", self.q)["end_tcp"]
        self.state = dict(
            ok=True,
            source="can_readonly",
            api=9,
            mode="readonly",
            drive_state=[0] * 6,
            velocity_rad_s=[0] * 6,
            effort_nm=[0] * 6,
            estop=True,
            q_deg=self.q,
            tcp=self.pose,
            tool=BARE,
            tool_mm=0,
            axes=[
                dict(
                    ok=True,
                    source="can_readonly",
                    pvt_max=[12.5, 10, 28] if i < 3 else [12.5, 30, 10],
                    id=i + 1,
                    sign=-1 if i == 4 else 1,
                    master=0,
                    drive_state=0,
                    mode_id=1,
                    ratio=40 if i < 3 else 10,
                    timeout_ticks=2000,
                    velocity_rad_s=0,
                    effort_nm=0,
                    q_deg=self.q[i],
                    pm_rad=math.radians(self.q[i]),
                    xout_rad=math.radians(self.q[i]) * (-1 if i == 4 else 1),
                    mos_c=28,
                    motor_c=25,
                )
                for i in range(6)
            ],
        )

    def save(self):
        row = self.ws.save(dict(spec=self.spec, revision=self.args["revision"]))
        self.args.update(revision=row["revision"])

    def preview(self):
        return self.ws.preview(self.args, lambda: self.state)

    def stage(self):
        self.save()
        data = dict(handoff=self.preview()["handoff"], confirmed=True)
        self.assertTrue(data["handoff"])
        self.assertEqual(
            self.ws.handoff(data, lambda: self.state), dict(ok=True, actuation=False)
        )
        with self.assertRaises(ValueError):
            self.ws.handoff(data, lambda: self.state)

    def test_empty_and_draft(self):
        with self.assertRaises(ValueError):
            FixtureTwin(self.path)
        self.assertIsNone(self.preview()["handoff"])
        self.save()
        self.spec["margin_mm"] += 1
        self.assertIsNone(self.preview()["handoff"])
        self.assertFalse(self.job.exists())

    def test_low_pose_unlocked_bad_mapping_and_obstacle(self):
        self.save()
        self.state["tcp"] = [10, 20, 11, 0, 0, 0]
        self.assertIsNone(self.preview()["handoff"])
        self.state["tcp"] = self.pose
        self.state["estop"] = False
        self.assertIsNone(self.preview()["handoff"])
        self.state["estop"] = True
        self.state["axes"][1]["timeout_ticks"] = 0
        self.assertIsNone(self.preview()["handoff"])
        self.state["axes"][1]["timeout_ticks"] = 2000
        self.spec["keepouts"] = [dict(name="table", min=[-450] * 3, max=[450] * 3)]
        self.save()
        r = self.preview()
        self.assertFalse(r["check"]["ok"])
        self.assertIsNone(r["handoff"])

    def test_handoff_requires_fresh_matching_pose(self):
        self.save()
        key = self.preview()["handoff"]
        self.assertTrue(key)
        invalid = [
            dict(handoff=key, confirmed=False),
            dict(handoff=key, confirmed=1),
            dict(handoff="other", confirmed=True),
            dict(handoff=key, confirmed=True, cmd=1),
        ]
        for command in invalid:
            with self.assertRaises(ValueError):
                self.ws.handoff(command, lambda: self.state)
        self.state["q_deg"] = [10.13] + self.q[1:]
        with self.assertRaises(ValueError):
            self.ws.handoff(dict(handoff=key, confirmed=True), lambda: self.state)
        self.assertFalse(self.job.exists())

    def test_changed_motor_data_blocks_preview_and_handoff(self):
        self.save()
        for change, hint in (
            ({"timeout_ticks": 0}, "TIMEOUT"),
            ({"velocity_rad_s": 0.06}, "反馈"),
            ({"pm_rad": 12}, "PM"),
            ({"motor_c": 55}, "温度"),
            ({"mos_c": 56}, "温度"),
            ({"effort_nm": -0.36}, "转矩"),
            ({"id": True}, "参数"),
        ):
            with self.subTest(change=change):
                key = self.preview()["handoff"]
                self.assertTrue(key)
                with patch.dict(self.state["axes"][1], change):
                    with self.assertRaisesRegex(ValueError, "fixture_changed"):
                        self.ws.handoff(
                            dict(handoff=key, confirmed=True), lambda: self.state
                        )
                    report = self.preview()
                    self.assertIsNone(report["handoff"])
                    self.assertIn(hint, " ".join(report["fixture_issues"]))
                    self.assertFalse(self.job.exists())

    def test_exact_deadline_with_fractional_timestamp(self):
        created = 2000.000000012  # (created + 900) - created rounds below 900
        with patch("fixture_twin._now", return_value=created):
            self.stage()
            twin = FixtureTwin(self.path)
        deadline = created + 900
        with patch("fixture_twin._now", return_value=math.nextafter(deadline, 0.0)):
            self.assertTrue(twin.unchanged())
        with patch("fixture_twin._now", return_value=deadline):
            self.assertFalse(twin.unchanged())

    def test_target_expiry_change_and_single_use(self):
        self.stage()
        twin = FixtureTwin(self.path)
        with patch("fixture_twin._now", return_value=twin.created + 900):
            self.assertFalse(twin.unchanged())
            with self.assertRaises(ValueError):
                FixtureTwin(self.path)
        self.assertIn("J2", twin.verify(self.q, self.pose))
        self.assertFalse(self.job.exists())
        self.assertTrue(twin.unchanged())
        with self.assertRaises(ValueError):
            twin.verify(self.q, self.pose)
        with self.assertRaises(ValueError):
            FixtureTwin(self.path)
        self.save()
        self.assertFalse(twin.unchanged())

    def test_preflight_rejects_changes(self):
        self.stage()
        twin = FixtureTwin(self.path)
        with self.assertRaises(ValueError):
            twin.verify([12] + self.q[1:], self.pose)
        with self.assertRaises(ValueError):
            twin.verify(self.q, self.pose[:4] + [42, 42])
        self.job.write_text(
            json.dumps(dict(json.loads(self.job.read_text()), profile="bad"))
        )
        self.assertFalse(twin.unchanged())
        with self.assertRaises(ValueError):
            FixtureTwin(self.path)

    def test_return_and_ghost(self):
        trace = excursion(self.q, BARE)
        self.assertEqual(trace["q_deg"][0], self.q)
        self.assertEqual(trace["q_deg"][-1], self.q)
        r = self.preview()
        self.assertEqual(r["end_deg"][1], self.q[1] + 0.15)
        self.assertAlmostEqual(r["duration_s"], 0.8)
        self.assertEqual(r["samples"], 161)
        scene = mj.MjvScene(self.model, maxgeom=256)
        self.overlay.draw(scene, self.ws)
        self.assertGreater(scene.ngeom, 20)
        self.ws.clear()
        scene.ngeom = 0
        self.overlay.draw(scene, self.ws)
        self.assertEqual(scene.ngeom, 0)

    def test_panel_integration_requires_press_and_continuous_validity(self):
        self.stage()
        port = Mock()
        session = Session(port, lambda: 0.0, twin=FixtureTwin(self.path))
        protocol = dict(ok=True, source="j2_fixture", bus_error=0)
        session.reply(dict(protocol, phase="locked", api=1, actuation=True))
        session.prepare([True] * len(CHECKS), "J2")
        session.reply(
            dict(protocol, phase="ready", token=127, q_deg=self.q, tcp=self.pose)
        )
        self.assertEqual(session.state, "ready")
        self.assertEqual(
            [x.args[0] for x in port.send.call_args_list], ["info", "prepare"]
        )
        session.press()
        port.send.assert_called_with("hold 127 1")
        session.reply(dict(protocol, phase="starting", seq=1))
        self.save()
        session.hold()
        self.assertEqual(session.state, "cancelling")
        port.send.assert_called_with("estop")
