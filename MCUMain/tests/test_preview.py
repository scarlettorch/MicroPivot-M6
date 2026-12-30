import json
import unittest
from unittest.mock import patch

import numpy as np

from m6 import ROOT, Twin
from preview import capture, rehearse


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.pose = json.loads((ROOT / "docs/commissioning.json").read_text())["last"]

    def test_preview_at_measured_pose(self):
        r = rehearse(self.pose)
        np.testing.assert_allclose(
            r["samples"][0]["q_deg"], self.pose["q_deg"], atol=0.0001
        )
        self.assertLess(r["max_lateral_mm"], 0.05)
        self.assertLess(r["end_error_mm"], 0.01)
        self.assertAlmostEqual(r["end"][2] - r["start"][2], 5.0, places=2)

    def test_invalid_snapshot(self):
        for q in ([0] * 5, [0, 91, 0, 0, 0, 0], [float("nan")] * 6):
            with self.assertRaises(ValueError):
                Twin(initial=dict(self.pose, q_deg=q))

    @patch("preview.urlopen")
    def test_reject_enabled_drive(self, read):
        self.pose["drive_state"][2] = 1
        read.return_value.__enter__.return_value.read.return_value = json.dumps(
            self.pose
        )
        with self.assertRaises(ValueError):
            capture()
