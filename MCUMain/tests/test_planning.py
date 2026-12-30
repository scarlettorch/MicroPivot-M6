"""Tool exchange, pose selection and non-actuating previews on both transports."""

import json
import math
import unittest
from unittest.mock import patch

import numpy as np

from live import Live
from m6 import ROOT, Twin
from planning import preview, rotation, target, tool_command


class TestPlanning(unittest.TestCase):
    def setUp(self):
        self.snapshot = json.loads((ROOT / "docs/j6-contact-snapshot.json").read_text())
        self.arm = Twin(self.snapshot)
        self.profile = {"id": 63606, "tcp": [6, -3, 25, 20, -14, 5], "mass_g": 61.4}

    def test_profile(self):
        arm = self.arm
        state = arm.command(tool_command(self.profile))
        self.assertTrue(state["ok"], state)
        self.assertAlmostEqual(state["tool_mm"], math.hypot(6, -3, 25), places=4)
        self.assertEqual(state["tool"]["id"], self.profile["id"])
        np.testing.assert_allclose(
            arm.data.site("tcp").xpos * 1000, state["tcp"][:3], atol=0.001
        )
        np.testing.assert_allclose(
            arm.data.site("tcp").xmat.reshape(3, 3),
            rotation(state["tcp"][3:]),
            atol=1e-6,
        )
        for bad in [
            "tool 4 3 2 80 0 0 0",
            "tool 4 0 0 3 190 0 0",
            "tool 4 0 0 3 0 0 0 -1",
        ]:
            self.assertFalse(arm.command(bad)["ok"])
            self.assertEqual(arm.command("state"), state)
        copy = Twin(state)
        self.assertEqual(copy.command("tool-info")["tool"], state["tool"])
        self.assertEqual(
            copy.command("tool 0")["tool"], {"id": 0, "tcp": [0] * 6, "mass_g": None}
        )
        np.testing.assert_allclose(
            copy.data.site("tcp").xpos * 1000, self.snapshot["tcp"][:3], atol=0.001
        )

    def test_invalid_requests(self):
        for spec in [
            {"length_mm": False},
            {"length_mm": 1, "id": 1},
            {"length_mm": 81},
            {"length_mm": "55\nmovej"},
            dict(self.profile, mass_g=math.nan),
            dict(self.profile, id=2.7),
            dict(self.profile, tcp=[0, 0, 81, 0, 0, 0]),
        ]:
            with self.assertRaises(ValueError):
                tool_command(spec)
        for spec in [
            {"xyz_mm": [True, 3, 10]},
            {"xyz_mm": [0, 0, 0], "command": "hold 1"},
            {"xyz_mm": [0, 0, 0], "rpy_deg": [0, 0, 0], "tilt_deg": [0, 0, 0]},
        ]:
            with self.assertRaises(ValueError):
                target(spec, self.snapshot)

    def test_same_position_and_approach(self):
        state = self.arm.command("state")
        for tilt in [0, 20]:
            request = {
                "xyz_mm": [170, 20, 75],
                "tilt_deg": [tilt, 0, 110],
                "approach_mm": 10,
            }
            result = preview(request, state)
            self.assertFalse(result["actuation"])
            self.assertEqual(len(result["solutions_deg"]), 4)
            r = rotation(result["pose"][3:])
            angle = math.radians(tilt)
            np.testing.assert_allclose(
                r[:, 2], [math.sin(angle), 0, -math.cos(angle)], atol=1e-7
            )
            distances = []
            for q in result["solutions_deg"]:
                fk = self.arm.command("fk " + " ".join(map(str, q)))["tcp"]
                np.testing.assert_allclose(fk[:3], request["xyz_mm"], atol=0.011)
                np.testing.assert_allclose(rotation(fk[3:]), r, atol=6e-5)
                distances.append(math.dist(q, state["q_deg"]))
            self.assertEqual(distances, sorted(distances))
            a, b = result["line"]["segments"]
            np.testing.assert_allclose(
                a["end_tcp"][:3], np.array(request["xyz_mm"]) - 10 * r[:, 2], atol=0.011
            )
            np.testing.assert_allclose(b["end_tcp"][:3], request["xyz_mm"], atol=0.011)
        self.assertEqual(self.arm.command("state"), state)

    def test_horizontal_axis(self):
        for az in (-180, 0, 90):
            pose, _ = target(
                {"xyz_mm": [10, 20, 30], "tilt_deg": [90, az, 0]}, self.snapshot
            )
            angle = math.radians(az)
            np.testing.assert_allclose(
                rotation(pose[3:])[:, 2],
                [math.cos(angle), math.sin(angle), 0],
                atol=1e-7,
            )

    def test_live_tool_confirmation(self):
        live = Live("mock")
        self.addCleanup(live.close)
        usb = self.enterContext(patch("live.USB")).return_value
        state = dict(self.snapshot, estop=False)
        with patch.object(live, "snapshot", return_value=state):
            live.usb = usb
            live.api = 9
            ack = {"ok": True, "source": "can_readonly", "tool": self.profile}
            usb.command.side_effect = [ack, ack]
            self.assertTrue(live.set_profile(self.profile)["ok"])
            self.assertEqual(
                [c.args[0] for c in usb.command.call_args_list],
                [tool_command(self.profile), "tool-info"],
            )
            usb.command.side_effect = [ack, dict(ack, tool=dict(self.profile, id=1))]
            self.assertEqual(live.set_profile(self.profile)["error"], "unconfirmed")
            self.assertIsNone(live.usb)
            usb.command.reset_mock()
            live.api = 8
            live.usb = usb
            self.assertEqual(live.set_profile(self.profile)["error"], "requires_v9")
            state["estop"] = True
            self.assertEqual(live.set_profile({"length_mm": 10})["error"], "estop")
            usb.command.assert_not_called()

    def test_live_preview_on_v9(self):
        calls = []

        def read(cmd):
            calls.append(cmd.split()[0])
            reply = self.arm.command(cmd)
            return dict(reply, source="can_readonly")

        state = dict(self.snapshot, api=9)
        request = {"xyz_mm": [170, 20, 75], "tilt_deg": [20, 0, 110], "approach_mm": 10}
        result = preview(request, state, read)
        self.assertTrue(result["line"]["ok"])
        self.assertEqual(calls, ["solutions", "plan-line"])
        self.assertEqual(result["planner"], "can_readonly")
        self.assertEqual(result["line"]["segments"][-1]["source"], "host")
        self.assertFalse(
            preview(request, dict(state, drive_state=[0, 1, 0, 0, 0, 0]), read)["ok"]
        )
        self.assertEqual(len(calls), 2)
