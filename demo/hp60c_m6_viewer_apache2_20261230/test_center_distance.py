# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Center depth and conditional PCB support; no physical accuracy claim."""
from types import SimpleNamespace
from unittest.mock import patch
import unittest

import cv2
import numpy as np

import hp60c_live_view as viewer
from center_distance import central_depth
from rgb_metrology import RGBMetrology
from test_rgb_metrology import CONFIG, K, projected


class CenterTests(unittest.TestCase):
    def setUp(self):
        self.m = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)

    def cloud(self, z):
        yy, xx = np.mgrid[200:281, 280:361]
        p = np.c_[xx.ravel(), yy.ravel()].astype(float)
        q = np.c_[np.zeros((len(p), 2)), np.broadcast_to(z, xx.shape).ravel()]
        return p, q

    def board(self, z=150, tilt=30):
        _, corners, box = projected('board1', z, tilt)
        rotation = cv2.Rodrigues(np.array([0., np.radians(tilt), .12]))[0]
        pose = dict(valid=True, corners=corners, rotation=rotation, tvec=np.array([0., 0., z]),
                    distance_m=z/1000, tilt_reliable=True, tilt_deg=tilt, method='edges')
        return dict(label='board1', confidence=.95, pose=pose, depth=None, rejected=False,
                    detection=(0, *box, .95))

    def test_dense_center_robust_to_outliers_and_occlusion_duplicates(self):
        p, q = self.cloud(350.)
        q[::11, 2] = 900
        # Duplicate rear samples must not change the front distance.
        result = central_depth(np.r_[p, p], np.r_[q, q + [0, 0, 500]], (280, 200, 360, 280))
        self.assertIsNotNone(result)
        self.assertEqual(result['distance_m'], .35)
        self.assertIsNone(result['tilt_deg'])
        self.assertEqual(result['method'], 'center-depth')

    def test_ambiguous_center_and_background_ring_are_not_measurements(self):
        p, q = self.cloud(350.)
        q[p[:, 0] > 320, 2] = 900
        self.assertIsNone(central_depth(p, q, (280, 200, 360, 280)))
        p, q = self.cloud(900.)
        ring = np.linalg.norm(p - [320, 240], axis=1) > 15
        self.assertIsNone(central_depth(p[ring], q[ring], (280, 200, 360, 280)))
        self.assertIsNone(central_depth(p, q, (0, 0, 2, 2)))

    def test_dense_retry_recovers_small_target_without_lowering_depth_limit(self):
        args = viewer.parse_args([])
        args.rgb_metrology = None
        values = [595., 595., 320., 240.] * 2 + [1., 0., 0., 0., 1., 0., 0., 0., 1.] + [0.] * 13
        fusion = viewer.DepthFusion(viewer.parse_calibration(viewer.SDK_CALIBRATION.pack(*values)), args)
        image = np.zeros((480, 640, 3), np.uint8)
        depth = np.zeros((480, 640), np.uint16)
        depth[221:230, 301:310] = 350
        box = (301, 221, 309, 229)
        result = dict(source=image, context=depth, detections=[(0, *box, .95)])
        with patch.object(viewer, 'estimate_outline', return_value=None):
            objects, _, _ = viewer.analyze_rgb(result, ['chip1'], fusion, args)
            self.assertEqual(objects[0]['depth']['method'], 'center-depth')
            self.assertAlmostEqual(objects[0]['depth']['distance_m'], .350)
            args.fusion_center_distance = False
            self.assertIsNone(viewer.analyze_rgb(result, ['chip1'], fusion, args)[0][0]['depth'])
            args.fusion_center_distance = True
            for invalid in (0, 150, 6000):
                depth[221:230, 301:310] = invalid
                self.assertIsNone(viewer.analyze_rgb(result, ['chip1'], fusion, args)[0][0]['depth'])

    def test_pcb_intersection_off_axis_tilt_and_height_range(self):
        board = self.board()
        normal = -board['pose']['rotation'][:, 2]
        surface = board['pose']['tvec'] + normal * 2.25
        pixel = cv2.projectPoints(np.array([[12., 8., 0.]]), np.zeros(3), surface,
                                 K, np.zeros(5))[0].reshape(2)
        box = np.r_[pixel - [12, 8], pixel + [12, 8]]
        result = self.m.center_on_pcb('chip1', box, [board], (480, 640, 3), .95)
        self.assertIsNotNone(result)
        ray = np.r_[cv2.undistortPoints(pixel.reshape(1, 1, 2), K, np.zeros(5)).ravel(), 1.]
        expected = float(surface @ normal) / float(ray @ normal)
        self.assertAlmostEqual(result['distance_m'] * 1000, expected)
        self.assertNotAlmostEqual(expected, 150 - 2.25, places=1)
        self.assertIsNone(result['tilt_deg'])
        self.assertEqual(result['source'], 'RGB')
        self.assertLess(result['distance_range_m'][0], result['distance_range_m'][1])

    def test_no_support_for_standalone_outside_conflicting_or_rejected_board(self):
        box = (308, 232, 332, 248)
        board = self.board()
        for boards, confidence, own in (([], .95, None), ([board], .5, None),
                ([board], .95, dict(distance_m=.5)), ([board, self.board(z=300)], .95, None)):
            self.assertIsNone(self.m.center_on_pcb('chip1', box, boards, (480, 640, 3),
                              confidence, own_depth=own))
        self.assertIsNone(self.m.center_on_pcb('chip1', (1, 1, 25, 17), [board], (480, 640, 3), .95))
        board['size_check'] = dict(status='mismatch')
        self.assertIsNone(self.m.center_on_pcb('chip1', box, [board], (480, 640, 3), .95))

    def test_ir_reference_source_is_explicit_and_chip_pose_stays_invalid(self):
        board = self.board()
        board['depth'] = dict(plane_normal=np.array([0., 0., -1.]),
                             plane_center_mm=np.array([0., 0., 150.]), plane_rms_mm=1.)
        support = self.m.center_on_pcb('chip1', (308, 232, 332, 248), [board], (480, 640, 3), .95)
        self.assertEqual(support['source'], 'IR')
        pose = dict(valid=False, reason='body boundary unavailable', corners=None)
        text = viewer.rgb_distance_text(pose, support=support)
        self.assertIn('PCB/IR', text)
        self.assertIn('mount assumed', text)
        self.assertFalse(pose['valid'])
        self.assertEqual(viewer.rgb_distance_text(pose, False, support), 'RGB: disabled')

    def test_partial_board_requires_valid_texture_pose_not_clipped_edges(self):
        board = self.board()
        board['pose'].update(clipped=True, method='features')
        box = (308, 232, 332, 248)
        self.assertIsNotNone(self.m.center_on_pcb('chip1', box, [board], (480, 640, 3), .95))
        board['pose']['method'] = 'edges'
        self.assertIsNone(self.m.center_on_pcb('chip1', box, [board], (480, 640, 3), .95))

    def test_live_path_displays_support_with_no_chip_corners_and_can_disable(self):
        args = viewer.parse_args([])
        args.rgb_metrology, args.size_filter = self.m, 'off'
        board = self.board()
        image = np.full((480, 640, 3), 180, np.uint8)
        chip_pose = dict(valid=False, reason='body boundary unavailable', corners=None)
        result = dict(source=image, context=None, detections=[board['detection'], (1, 308, 232, 332, 248, .95)],
                      inference_ms=1., fps=10.)
        def estimate(*a, **kw):
            return board['pose'] if a[3] == 'board1' else chip_pose
        with patch.object(self.m, 'estimate', side_effect=estimate), \
                patch.object(viewer, 'estimate_outline', return_value=None):
            with patch.object(viewer.cv2, 'putText', wraps=cv2.putText) as draw_text:
                objects = viewer.draw_fused_yolo(image.copy(), result, ['board1', 'chip1'], None, args)
            self.assertTrue(any('RGB 1 IR 0 PCB 1' in c.args[1] for c in draw_text.call_args_list))
            self.assertIsNotNone(objects[1]['center_support'])
            self.assertIs(objects[1]['pose'], chip_pose)
            self.assertFalse(chip_pose['valid'])
            with patch.object(viewer.cv2, 'putText', wraps=cv2.putText) as text:
                viewer.rgb_display_frame(image, objects, args)
            self.assertTrue(any('PCB/RGB Z' in c.args[1] for c in text.call_args_list))
            args.rgb_pcb_center_distance = False
            objects, _, _ = viewer.analyze_rgb(result, ['board1', 'chip1'], None, args)
            self.assertNotIn('center_support', objects[1])
            args.rgb_pcb_center_distance = True
            result['tracking'] = [None, dict(id=1, fresh_detection=False)]
            objects, _, _ = viewer.analyze_rgb(result, ['board1', 'chip1'], None, args)
            self.assertNotIn('center_support', objects[1])


if __name__ == '__main__':
    unittest.main()
