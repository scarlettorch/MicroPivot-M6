"""Protocol tool descriptors derived from the updated suction/probe STEP files."""

import hashlib
import json
import math
from pathlib import Path
import unittest

from tool_profiles import (
    catalog_tool,
    effective_radius,
    make_tool,
    normalize_tool,
    same_tool,
)


class ToolProfileTests(unittest.TestCase):
    def test_updated_step_geometry(self):
        suction = catalog_tool("suction")
        self.assertEqual(suction["type"], "suction")
        self.assertAlmostEqual(suction["height_mm"], 79.2)
        self.assertEqual(suction["center_mm"], [-4.5, -7.79423, 79.2])
        self.assertEqual(suction["tcp"], [-4.5, -7.79423, 79.2, 0, 0, 60])
        self.assertGreater(suction["radius_mm"], 28.0)
        self.assertLessEqual(math.hypot(*suction["tcp"][:3]), 80.0)

        probe = catalog_tool("probe")
        self.assertEqual(probe["type"], "probe")
        self.assertEqual(probe["height_mm"], 59.8)
        self.assertEqual(probe["center_mm"], [0, 0, 59.8])
        self.assertEqual(probe["tcp"], [0, 0, 59.8, 0, 0, 60])

    def test_measurement_builder_accepts_height_and_centre(self):
        measured = make_tool(
            "suction",
            height_mm=79.2,
            center_mm=[-4.5, -7.79423],
            mass_g=42.0,
            tool_id=17,
        )
        self.assertEqual(measured["id"], 17)
        self.assertEqual(measured["center_mm"], [-4.5, -7.79423, 79.2])
        self.assertEqual(measured["tcp"], [-4.5, -7.79423, 79.2, 0, 0, 60])
        self.assertEqual(measured["mass_g"], 42.0)
        self.assertTrue(same_tool(measured, dict(measured), position_tol_mm=0))

        three_d = make_tool("probe", center_mm=[0, 0, 59.8])
        self.assertEqual(three_d, catalog_tool("probe"))
        custom = make_tool(
            "custom",
            height_mm=10.0,
            center_mm=[2, -3],
            orientation_deg=[0, 0, -20],
            radius_mm=6,
        )
        self.assertEqual(custom["type"], "custom")

    def test_semantic_rejections(self):
        base = catalog_tool("probe")
        cases = [
            dict(base, height_mm=60.0),
            dict(base, center_mm=[1, 0, 59.8]),
            dict(base, radius_mm=0),
            dict(base, tcp=[0, 0, 59.8, 0, 0, 181]),
            dict(base, type="bad type"),
            dict(base, extra=True),
        ]
        for tool in cases:
            with self.subTest(tool=tool), self.assertRaisesRegex(ValueError, "tool_invalid"):
                normalize_tool(tool)
        with self.assertRaisesRegex(ValueError, "tool_invalid"):
            make_tool("unknown", height_mm=10, center_mm=[0, 0])

    def test_effective_radius_is_never_below_zone_allowance(self):
        spec = {"tool_radius_mm": 5}
        self.assertEqual(effective_radius(spec, catalog_tool("suction")), 28.5)
        self.assertEqual(
            effective_radius({"tool_radius_mm": 35}, catalog_tool("probe")), 35
        )

    def test_protocol_catalog_matches_python_defaults(self):
        path = Path(__file__).resolve().parents[2] / "protocol/tool-catalog.json"
        catalog = json.loads(path.read_text(encoding="utf-8"))
        for row in catalog["tools"]:
            with self.subTest(kind=row["tool"]["type"]):
                self.assertEqual(row["tool"], catalog_tool(row["tool"]["type"]))
                if row["source_step"]:
                    source = (path.parent / row["source_step"]).resolve()
                    self.assertEqual(
                        hashlib.sha256(source.read_bytes()).hexdigest(), row["sha256"]
                    )


if __name__ == "__main__":
    unittest.main()
