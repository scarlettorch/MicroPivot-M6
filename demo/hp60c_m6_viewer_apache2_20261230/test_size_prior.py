# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Independent physical-size constraints and strict confidence threshold."""
import unittest
from unittest.mock import patch
import numpy as np
import hp60c_live_view as viewer
from rgb_metrology import RGBMetrology
from size_prior import physical_size_check
from test_rgb_metrology import CONFIG, K, projected


class PriorTests(unittest.TestCase):
    def setUp(self):
        self.m = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)
        self.depth = dict(distance_m=.5, plane_normal=np.array([0., 0., -1.]),
                          plane_rms_mm=1., point_count=100)

    def test_missing_tof_does_not_establish_a_near_prior(self):
        check = physical_size_check(self.m, 'chip2', (100, 100, 500, 400), (480, 640, 3))
        self.assertEqual(check['status'], 'unchecked')
        self.assertFalse(check['trusted'])

    def test_independent_tof_rejects_obviously_oversized_chip_and_board(self):
        for label in ('chip1', 'chip2', 'board1', 'board2'):
            check = physical_size_check(self.m, label, (0, 0, 639, 479), (480, 640, 3), self.depth,
                                        dict(valid=False))
            self.assertEqual(check['status'], 'mismatch', (label, check))
            self.assertTrue(check['trusted'])

    def test_bad_depth_and_conflicting_near_rgb_are_not_trusted(self):
        for bad in (dict(self.depth, plane_rms_mm=20), dict(self.depth, point_count=5)):
            self.assertFalse(physical_size_check(self.m, 'chip2', (100, 100, 500, 400),
                                                (480, 640, 3), bad)['trusted'])
        result = physical_size_check(self.m, 'chip2', (100, 100, 500, 400), (480, 640, 3),
                                    self.depth, dict(valid=True, distance_m=.08))
        self.assertEqual(result['status'], 'mismatch'); self.assertFalse(result['trusted'])

    def test_explicit_working_range_allows_real_views_and_rejects_large_false_chip(self):
        for label in ('board1', 'board2', 'chip1', 'chip2'):
            for z in (100, 150, 200):
                for tilt in (0, 30, 60, 75):
                    image, _, box = projected(label, z, tilt)
                    result = physical_size_check(self.m, label, box, image.shape, working_range=(80, 220))
                    self.assertNotEqual(result['status'], 'mismatch', (label, z, tilt, result))
        result = physical_size_check(self.m, 'chip2', (80, 80, 560, 440), (480, 640, 3), working_range=(80, 200))
        self.assertTrue(result['trusted']); self.assertEqual(result['status'], 'mismatch')

    def test_filter_and_strict_point_nine_are_applied_before_rendering(self):
        args = viewer.parse_args(['--yolo-confidence', '.9', '--physical-size-gate', 'filter'])
        args.rgb_metrology = self.m; args.size_filter = 'off'
        image = np.full((480, 640, 3), 180, np.uint8)
        result = dict(source=image, detections=[(0, 100, 100, 500, 400, c) for c in (.89, .9, .91)])
        with patch.object(self.m, 'estimate', return_value=dict(valid=False, corners=None, reason='test')), \
                patch.object(viewer, 'estimate_outline', return_value=None):
            objects, _, _ = viewer.analyze_rgb(result, ['chip2'], None, args)
        self.assertEqual(len(objects), 1); self.assertAlmostEqual(objects[0]['confidence'], .91)
        args.working_distance_min_mm, args.working_distance_max_mm = 80., 200.
        with patch.object(self.m, 'estimate', return_value=dict(valid=False, corners=None, reason='test')), \
                patch.object(viewer, 'estimate_outline', return_value=None):
            objects, _, _ = viewer.analyze_rgb(result, ['chip2'], None, args)
        self.assertTrue(objects[0]['rejected'])


if __name__ == '__main__': unittest.main()
