"""Offline checks for approximate site readings and unknown latch orientation."""

import json
from unittest import TestCase
from unittest.mock import patch

import mujoco as mj
import numpy as np

from model.generate_envelopes import mount_boxes, vertices_mm
from tools import field_geometry as fg
from twin_workspace import BARE
from zones import ZoneChecker


class FieldGeometryTest(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.snapshot = json.loads((fg.DOCS / (fg.STEM + ".json")).read_text())
        cls.model = mj.MjModel.from_xml_path(str(fg.ROOT / "model/m6.xml"))
        cls.spec = dict(
            bounds=dict(min=[-500] * 3, max=[500] * 3),
            keepouts=[],
            margin_mm=0,
            tool_radius_mm=0,
        )

    def test_paired_heights(self):
        f = fg.shoulder(self.snapshot, 97, 148)
        self.assertEqual(f, fg.shoulder(self.snapshot, 107, 158))
        self.assertAlmostEqual(f["estimated_j2_deg"], -59.33688, 4)
        self.assertAlmostEqual(f["difference_mm"], -1.19836, 4)
        low, high = f["example_only_j2_range_deg"]
        self.assertLess(low, f["encoder_j2_deg"])
        self.assertGreater(high, f["encoder_j2_deg"])
        for b in (None, True, float("nan"), 199, 108):
            with self.assertRaises(ValueError):
                fg.shoulder(self.snapshot, 97, b)

    def test_observed_side_view_does_not_set_offsets(self):
        with patch.object(
            fg, "load_zones", return_value=dict(revision="other", spec=self.spec)
        ):
            with self.assertRaisesRegex(ValueError, "工作区"):
                fg.build()
        with patch.object(
            fg,
            "load_zones",
            return_value=dict(revision=self.snapshot["zone_revision"], spec=self.spec),
        ):
            report = fg.build()
        self.assertIn("侧视", report["observation"]["view"])
        for key in (
            "applied_offsets_deg",
            "mount_angle_deg",
            "j6_estimate_deg",
            "j3_estimate_deg",
        ):
            self.assertIsNone(report[key])
        self.assertFalse(report["calibrated"])
        self.assertFalse(report["motion_permitted"])
        self.assertFalse(report["actuation"])
        self.assertEqual(len(report["paths"]), 8)
        for path in report["paths"]:
            self.assertTrue(path["workcell"]["ok"])
            self.assertAlmostEqual(
                path["model_delta_xyz_mm"][2], path["target_dz_mm"], delta=0.01
            )
        self.assertAlmostEqual(
            report["paths"][0]["start_z_mm"] - report["paths"][1]["start_z_mm"],
            3.25,
            places=2,
        )

    def test_entire_mount_sweep(self):
        m = self.model
        for name, center, half in mount_boxes(m):
            gid = next(
                i
                for i in range(m.ngeom)
                if m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH
                and m.geom_dataid[i] == m.mesh(name).id
            )
            v = vertices_mm(m, gid)
            self.assertTrue(np.all(center[:2] == 0))
            self.assertTrue(np.all(half[:2] >= np.max(np.hypot(v[:, 0], v[:, 1]))))
            self.assertTrue(np.all(abs(v[:, 2] - center[2]) <= half[2]))
            self.assertLess(float(half[0]), 38)

    def test_obstacle_all_angles_and_tilted_wrist(self):
        checker = ZoneChecker(self.model)
        q = self.snapshot["q_deg"]

        def check(point):
            fixture = dict(
                name="拨片", min=(point - 0.01).tolist(), max=(point + 0.01).tolist()
            )
            return checker.check(dict(self.spec, keepouts=[fixture]), [q], BARE)

        checker.positions(q, BARE)
        body = checker.data.body("link6")
        rot = body.xmat.reshape(3, 3).copy()
        base = body.xpos.copy() * 1000
        for a in np.linspace(0, 2 * np.pi, 36, endpoint=False):
            point = base + rot @ [37 * np.cos(a), 37 * np.sin(a), 4.5]
            result = check(point)
            self.assertFalse(result["ok"])
            self.assertEqual(result["link"], "link6")
        self.assertTrue(check(base + rot @ [-40, 0, 4.5])["ok"])
