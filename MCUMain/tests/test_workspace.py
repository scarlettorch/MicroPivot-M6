"""Offline workcell previews with synthetic v9 telemetry and isolated settings."""

import json
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path
from unittest.mock import Mock, patch

import mujoco as mj
import numpy as np

from m6 import ROOT
from twin_workspace import Workspace


class TestWorkspace(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = mj.MjModel.from_xml_path(str(ROOT / "model/m6.xml"))

    def setUp(self):
        temp = self.enterContext(tempfile.TemporaryDirectory())
        self.path = Path(temp) / "workcell.json"
        self.ws = Workspace(self.model, self.path)
        self.state = dict(
            ok=True,
            mode="readonly",
            source="can_readonly",
            api=9,
            estop=True,
            drive_state=[0] * 6,
            velocity_rad_s=[0] * 6,
            q_deg=[-40, -25, 35, 10, -30, 15],
            tool_mm=50,
            tool={"id": 19, "tcp": [0, 0, 50, 0, 0, 0], "mass_g": None},
        )
        self.spec = dict(
            bounds={"min": [-700] * 3, "max": [700] * 3},
            keepouts=[],
            margin_mm=1,
            tool_radius_mm=4,
        )
        self.data = dict(
            mode="joint",
            target=[40] + self.state["q_deg"][1:],
            spec=self.spec,
            revision=None,
            request_id=11,
        )
        self.read = Mock(side_effect=lambda: deepcopy(self.state))

    def test_wrist_overlay_is_read_only_and_uses_saved_revision(self):
        from planning import rpy
        from twin_workspace import BARE
        s = dict(self.state, firmware="wrist-v13", wrist_phase="locked",
                 tool=BARE, tool_mm=0, q_deg=[-6, -30, -39, 6, 4, -55])
        checker = self.ws.positions
        s["tcp"] = checker.positions(s["q_deg"], BARE)[-1] + list(
            map(float, rpy(checker.data.xmat[checker.flange].reshape(3, 3)))
        )
        preview = self.ws.wrist_preview
        missing = preview(s, self.ws.config())
        self.assertEqual(missing["status"], "no_workcell")
        self.assertNotIn("geometry", missing)
        self.assertFalse(self.path.exists())
        cfg = self.ws.save(dict(spec=self.spec, revision=None))
        result = preview(s, cfg)
        self.assertEqual(result["status"], "model_clear")
        self.assertGreater(result["geometry"]["clearance_mm"], 0)
        self.assertFalse(result["actuation"] or result["motion_permitted"])
        self.assertEqual(self.ws.config(), cfg)
        for change in [dict(estop=False), dict(drive_state=[1]*6), dict(tcp=[]),
                       dict(wrist_phase="active"), dict(tool=self.state["tool"]),
                       dict(q_deg=[0]*6), dict(tcp=[0]*6), dict(firmware="other")]:
            self.assertEqual(preview(dict(s, **change), cfg)["status"], "pose_unavailable")
        self.spec["keepouts"].append(dict(name="工装", min=[-100]*3, max=[100]*3))
        other = self.ws.save(dict(spec=self.spec, revision=cfg["revision"]))
        self.assertEqual(preview(s, cfg)["status"], "workcell_changed")
        blocked = preview(s, other)
        self.assertEqual(blocked["status"], "restricted")
        self.assertEqual(blocked["geometry"]["zone"], "工装")
        self.assertFalse(blocked["motion_permitted"])
        self.path.write_text("invalid")
        self.assertEqual(preview(s, self.ws.config())["status"], "invalid_workcell")

    def test_preview(self):
        reply = self.ws.preview(self.data, self.read)
        self.assertTrue(reply["ok"] and reply["check"]["ok"])
        self.assertFalse(reply["actuation"])
        self.assertFalse(reply["saved"])
        self.assertFalse(self.path.exists())
        self.assertEqual(self.read.call_count, 2)
        self.assertEqual(reply["request_id"], self.data["request_id"])
        self.assertEqual(reply["start_deg"], self.state["q_deg"])
        self.assertEqual(reply["end_deg"], self.data["target"])
        self.assertEqual(reply["path"][0], reply["actual"][-1])
        self.assertEqual(reply["path"][-1], reply["target"][-1])
        np.testing.assert_allclose(
            reply["target"][-1], reply["end_tcp"][:3], atol=0.001
        )
        self.assertGreater(reply["samples"], len(reply["path"]))
        self.assertIsNone(reply["collision"])
        self.assertFalse(self.ws.view["blocked"])
        xyz = reply["actual"][-1].copy()
        xyz[2] -= 10
        line = self.ws.preview(dict(self.data, mode="line", target=xyz), self.read)
        np.testing.assert_allclose(line["target"][-1], xyz, atol=0.011)

    def test_keepout_between_clear_endpoints(self):
        tool = self.state["tool"]
        middle = [0] + self.state["q_deg"][1:]
        tip = np.array(self.ws.positions.positions(middle, tool)[-1])
        self.spec["keepouts"] = [
            {"name": "挡板", "min": (tip - 3).tolist(), "max": (tip + 3).tolist()}
        ]
        for q in (self.state["q_deg"], self.data["target"]):
            self.assertTrue(self.ws.checker.check(self.spec, [q], tool)["ok"])
        result = self.ws.preview(self.data, self.read)
        self.assertTrue(result["ok"])
        self.assertFalse(result["actuation"])
        self.assertFalse(result["check"]["ok"])
        self.assertEqual(result["check"]["zone"], "挡板")
        np.testing.assert_allclose(result["collision"][-1], tip, atol=1)
        self.assertTrue(self.ws.view["blocked"])

    def test_save_and_revision(self):
        self.assertIsNone(self.ws.config()["revision"])
        row = dict(spec=self.spec, revision=None)
        first = self.ws.save(row)
        self.assertTrue(first["ok"])
        self.assertFalse(first["actuation"])
        self.assertEqual(Workspace(self.model, self.path).config(), first)
        self.assertEqual(json.loads(self.path.read_text())["schema"], 1)
        self.assertFalse(self.ws.preview(self.data, self.read)["saved"])
        self.data["revision"] = row["revision"] = first["revision"]
        self.assertTrue(self.ws.preview(self.data, self.read)["saved"])
        self.spec["margin_mm"] = 2
        self.assertFalse(self.ws.preview(self.data, self.read)["saved"])
        updated = self.ws.save(row)
        self.assertIsNone(self.ws.view)
        self.assertNotEqual(first["revision"], updated["revision"])
        with self.assertRaisesRegex(ValueError, "zones_changed"):
            self.ws.save(row)
        self.assertEqual(self.ws.config(), updated)

    def test_failed_save_preserves_original(self):
        first = self.ws.save(dict(spec=self.spec, revision=None))
        row = dict(spec=dict(self.spec, margin_mm=3), revision=first["revision"])
        with patch("twin_workspace.os.replace", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                self.ws.save(row)
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])
        self.assertEqual(self.ws.config(), first)
        with self.assertRaises(ValueError):
            self.ws.save(dict(row, spec=dict(self.spec, margin_mm=-1)))
        self.assertEqual(self.ws.config(), first)
        # A duplicate field cannot silently override the first occurrence.
        bad = '{"schema":2,' + self.path.read_text()[1:]
        self.path.write_text(bad)
        self.assertFalse(self.ws.config()["ok"])
        with self.assertRaises(ValueError):
            self.ws.save(row)
        self.assertEqual(self.path.read_text(), bad)

    def test_reject_bad_request_and_busy(self):
        for change in [
            dict(command="movej"),
            dict(request_id=True),
            dict(request_id=2**53),
        ]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.ws.preview(dict(self.data, **change), self.read)
        with self.ws.guard, self.assertRaisesRegex(ValueError, "busy"):
            self.ws.preview(self.data, self.read)
        self.read.assert_not_called()
        self.ws.preview(self.data, self.read)
        with self.assertRaises(ValueError):
            self.ws.preview(dict(self.data, target=[0, 90, 0, 0, 0, 0]), self.read)
        self.assertIsNone(self.ws.view)
        self.assertFalse(self.ws.guard.locked())

    def test_reject_invalid_feedback(self):
        for change in [
            dict(ok=False),
            dict(mode="idle"),
            dict(source="mujoco"),
            dict(api=8),
            dict(drive_state=[0] * 5 + [1]),
            dict(velocity_rad_s=[-0.051] + [0] * 5),
            dict(tool_mm=0),
            dict(tool_mm=float("nan")),
            dict(drive_state=[False] * 6),
            dict(tool=dict(self.state["tool"], id=-1)),
        ]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.ws.preview(self.data, lambda: dict(self.state, **change))
        self.assertIsNone(self.ws.view)

    def test_changes_during_preview(self):
        for change in [
            dict(q_deg=[-39.79] + self.state["q_deg"][1:]),
            dict(tool=dict(self.state["tool"], id=20)),
        ]:
            read = Mock(side_effect=[self.state, dict(self.state, **change)])
            with (
                self.subTest(change=change),
                self.assertRaisesRegex(ValueError, "feedback_changed"),
            ):
                self.ws.preview(self.data, read)
            self.assertIsNone(self.ws.view)

        # Edit the same temporary file between the two telemetry samples.
        def snapshots():
            yield self.state
            other = Workspace(self.model, self.path)
            other.save(dict(spec=self.spec, revision=None))
            yield self.state

        with self.assertRaisesRegex(ValueError, "zones_changed"):
            self.ws.preview(self.data, Mock(side_effect=snapshots()))
        self.assertIsNone(self.ws.view)

    def test_observe_invalidates_old_view(self):
        for change in [
            dict(q_deg=[-39.79] + self.state["q_deg"][1:]),
            dict(tool=dict(self.state["tool"], id=20)),
            dict(api=8),
            dict(velocity_rad_s=[0.06] * 6),
            dict(drive_state=[1] * 6),
        ]:
            with self.subTest(change=change):
                self.ws.preview(self.data, self.read)
                fresh = dict(self.state, q_deg=[-39.9] + self.state["q_deg"][1:])
                self.ws.observe(fresh)
                self.assertEqual(len(fresh["points_mm"]), 8)
                self.assertIsNotNone(self.ws.view)
                self.ws.observe(dict(self.state, **change))
                self.assertIsNone(self.ws.view)

    def test_scrub_never_changes_reviewed_goal(self):
        r = self.ws.preview(self.data, self.read)
        key = dict(view_id=r["view_id"])
        self.assertEqual(r["frames"][r["frame"]], r["target"])
        self.assertEqual(r["frames"][0], r["actual"])
        self.assertEqual(
            self.ws.scrub(dict(key, frame=0)), dict(ok=True, actuation=False)
        )
        self.assertEqual(self.ws.view["frame"], 0)
        self.assertEqual(self.ws.view["end"], r["end_deg"])
        for frame in [-1, len(r["frames"]), False, 0.0]:
            with self.assertRaises(ValueError):
                self.ws.scrub(dict(key, frame=frame))
        plan = Mock(
            return_value=dict(
                ok=True,
                actuation=False,
                planner="can_readonly",
                input="can_readonly",
                solutions_deg=[r["end_deg"]],
                line=dict(
                    ok=True,
                    segments=[
                        dict(
                            end_deg=r["end_deg"], source="can_readonly", actuation=False
                        )
                    ],
                ),
            )
        )
        check = self.ws.verify(key, self.read, plan)
        self.assertEqual(check["closest_deg"], 0)
        self.assertEqual(check["line_delta_deg"], 0)
        self.assertFalse(check["actuation"])
        plan.assert_called_once_with(
            dict(xyz_mm=r["end_tcp"][:3], rpy_deg=r["end_tcp"][3:])
        )
        plan.return_value["actuation"] = True
        with self.assertRaises(ValueError):
            self.ws.verify(key, self.read, plan)
        self.ws.clear()
        with self.assertRaises(ValueError):
            self.ws.verify(key, self.read, plan)
        with self.assertRaises(ValueError):
            self.ws.scrub(dict(key, frame=0))

    def test_cleared_preview_cannot_reappear(self):
        def snapshots():
            yield self.state
            self.ws.clear()
            yield self.state

        with self.assertRaisesRegex(ValueError, "feedback_changed"):
            self.ws.preview(self.data, Mock(side_effect=snapshots()))
        self.assertIsNone(self.ws.view)
