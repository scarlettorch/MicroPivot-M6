# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Known-size box qualification, actual planar flow, expiry and model defaults."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from rgb_distance_fallbacks import box_distance, RGBDistanceTracker
from rgb_metrology import RGBMetrology
from test_rgb_metrology import CONFIG, K, projected


def textured_scene(z=300., shift=0., tilt=0., valid=True, label='board1'):
    rng = np.random.default_rng(17)
    texture = np.full((300, 405, 3), 65, np.uint8)
    for _ in range(230):
        x, y = rng.integers([0, 0], [395, 290])
        color = tuple(int(c) for c in rng.integers(100, 245, 3))
        cv2.rectangle(texture, (x, y), (x + 6, y + 6), color, -1)
    physical = np.array([[-40.5, -30, 0], [40.5, -30, 0], [40.5, 30, 0], [-40.5, 30, 0]])
    rvec = np.array([.03, tilt, .03])
    tvec = np.array([shift, 0., z])
    corners = cv2.projectPoints(physical, rvec, tvec, K, np.zeros(5))[0].reshape(4, 2)
    homography = cv2.getPerspectiveTransform(np.float32([[0, 0], [404, 0], [404, 299], [0, 299]]),
                                            corners.astype(np.float32))
    image = cv2.warpPerspective(texture, homography, (640, 480), borderValue=(180, 180, 180))
    box = (*corners.min(axis=0) - 1, *corners.max(axis=0) + 1)
    pose = (dict(valid=True, corners=corners, rotation=cv2.Rodrigues(rvec)[0], tvec=tvec,
                 distance_m=z / 1000, tilt_reliable=True, method='edges', tilt_deg=0.) if valid
            else dict(valid=False, corners=None, reason='four boundary lines unavailable'))
    obj = dict(label=label, confidence=.95, pose=pose, rejected=False,
               detection=(0, *box, .95), tracking=None)
    return image, obj


class FallbackTests(unittest.TestCase):
    def setUp(self):
        self.m = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)

    def test_box_uses_known_scale_and_exposes_conditional_range(self):
        for label in ('board1', 'chip1', 'chip2'):
            for z in (150, 300):
                image, _, box = projected(label, z, 0)
                result = box_distance(self.m, box, label, image.shape, .95, 'body')
                self.assertIsNotNone(result, (label, z))
                self.assertLess(result['distance_range_m'][0], z / 1000)
                self.assertGreater(result['distance_range_m'][1], z / 1000)
                self.assertEqual(result['quality'], 'rough')
                self.assertIsNone(result['tilt_deg'])
        # Optical size halves at twice the distance.
        _, _, box1 = projected('chip2', 100, 0)
        _, _, box2 = projected('chip2', 200, 0)
        a = box_distance(self.m, box1, 'chip2', (480, 640, 3), .95, 'body')
        b = box_distance(self.m, box2, 'chip2', (480, 640, 3), .95, 'body')
        self.assertAlmostEqual(b['distance_m'] / a['distance_m'], 2., places=6)

    def test_box_body_pin_ambiguity_and_invalid_inputs(self):
        _, _, box = projected('chip2', 150, 0)
        auto = box_distance(self.m, box, 'chip2', (480, 640, 3), .95)
        body = box_distance(self.m, box, 'chip2', (480, 640, 3), .95, 'body')
        self.assertIn('including_pins', auto['reference'])
        self.assertGreater(auto['distance_range_m'][1], body['distance_range_m'][1])
        for bad, label, confidence in (((0, 10, 50, 60), 'chip2', .95),
                ((100, 100, 104, 104), 'chip2', .95), (box, 'unknown', .95),
                (box, 'chip2', .5), ((100, 100, 150, float('nan')), 'chip2', .95),
                ((200, 200, 400, 210), 'chip2', .95)):
            self.assertIsNone(box_distance(self.m, bad, label, (480, 640, 3), confidence))

    def test_real_flow_recomputes_distance_after_scale_and_pose_change(self):
        tracker = RGBDistanceTracker()
        first, obj1 = textured_scene()
        self.assertEqual(tracker.update(first, [obj1], self.m, 1, 10.), [None])
        second, obj2 = textured_scene(285, 1.5, .05, valid=False)
        second = cv2.GaussianBlur(second, (3, 3), .6)
        result = tracker.update(second, [obj2], self.m, 2, 10.1)[0]
        self.assertIsNotNone(result)
        self.assertLess(abs(result['distance_m'] - .285), .006)
        self.assertNotAlmostEqual(result['distance_m'], .300, places=2)
        self.assertAlmostEqual(result['reference_age_s'], .1)
        self.assertGreaterEqual(result['inliers'], 8)
        self.assertFalse(obj2['pose']['valid'])
        self.assertIsNone(result['tilt_deg'])

    def test_duplicate_frame_does_not_age_or_advance_tracking(self):
        tracker = RGBDistanceTracker()
        first, obj1 = textured_scene()
        tracker.update(first, [obj1], self.m, 1, 10.)
        second, obj2 = textured_scene(290, valid=False)
        result = tracker.update(second, [obj2], self.m, 2, 10.1)[0]
        repeat = tracker.update(second, [obj2], self.m, 2, 10.1)[0]
        self.assertAlmostEqual(result['distance_m'], repeat['distance_m'])
        self.assertEqual(result['reference_age_s'], repeat['reference_age_s'])

    def test_reference_expires_and_gaps_missing_times_or_calibration_reset_it(self):
        first, obj1 = textured_scene()
        second, obj2 = textured_scene(295, valid=False)
        for sequence, now, meter in ((2, 11.1, self.m), (1, 10.1, self.m),
                                    (2, None, self.m), (2, 10.1, RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None))):
            tracker = RGBDistanceTracker()
            tracker.update(first, [obj1], self.m, 1, 10.)
            self.assertEqual(tracker.update(second, [obj2], meter, sequence, now), [None])
        tracker = RGBDistanceTracker(max_age=.25, max_gap=.2)
        tracker.update(first, [obj1], self.m, 1, 10.)
        self.assertIsNotNone(tracker.update(second, [obj2], self.m, 2, 10.15)[0])
        self.assertEqual(tracker.update(second.copy(), [obj2], self.m, 3, 10.3), [None])

    def test_lost_yolo_class_changes_duplicate_targets_and_occlusion_cannot_reuse_distance(self):
        first, obj1 = textured_scene()
        second, obj2 = textured_scene(295, valid=False)
        cases = [[dict(obj2, label='board2')], [obj2, dict(obj2)],
                 [dict(obj2, tracking=dict(id=1, fresh_detection=False))]]
        for objects in cases:
            tracker = RGBDistanceTracker()
            tracker.update(first, [obj1], self.m, 1, 10.)
            self.assertEqual(tracker.update(second, objects, self.m, 2, 10.1), [None] * len(objects))
        tracker = RGBDistanceTracker()
        tracker.update(first, [obj1], self.m, 1, 10.)
        tracker.update(second, [], self.m, 2, 10.1)
        self.assertEqual(tracker.update(second.copy(), [obj2], self.m, 3, 10.2), [None])
        tracker.update(first, [obj1], self.m, 4, 10.3)
        self.assertEqual(tracker.update(np.full_like(second, 180), [obj2], self.m, 5, 10.4), [None])

    def test_rough_or_assumed_distance_cannot_seed_tracking(self):
        image, obj = textured_scene(valid=False)
        for extra in (dict(rgb_box=dict(valid=True, distance_m=.3)),
                      dict(center_support=dict(valid=True, distance_m=.3)),
                      dict(depth=dict(distance_m=.3))):
            tracker = RGBDistanceTracker()
            tracker.update(image, [dict(obj, **extra)], self.m, 1, 10.)
            self.assertEqual(tracker.update(image.copy(), [obj], self.m, 2, 10.1), [None])
            self.assertEqual(tracker.tracks, [])

    def test_live_integration_tracks_without_midas_or_tam_and_has_disable_switches(self):
        args = viewer.parse_args([])
        self.assertFalse(args.midas)
        self.assertEqual(args.tracker, 'none')
        args.rgb_metrology, args.size_filter = self.m, 'off'
        first, obj1 = textured_scene()
        second, obj2 = textured_scene(285, 1.5, .05, valid=False)
        with patch.object(self.m, 'estimate', side_effect=[obj1['pose'], obj2['pose']]), \
                patch.object(viewer, 'estimate_outline', return_value=None), \
                patch.object(viewer, 'estimate_tam_rgb', return_value=dict(valid=False)):
            viewer.analyze_rgb(dict(source=first, context=None, sequence=1, captured_at=10.,
                               detections=[obj1['detection']]), ['board1'], None, args)
            objects, _, _ = viewer.analyze_rgb(dict(source=second, context=None, sequence=2, captured_at=10.1,
                               detections=[obj2['detection']]), ['board1'], None, args)
        obj = objects[0]
        self.assertIsNotNone(obj['rgb_temporal'])
        self.assertFalse(obj['pose']['valid'])
        self.assertIn('RGB TRACK', viewer.rgb_distance_text(obj['pose'], temporal=obj['rgb_temporal']))
        args.rgb_temporal_distance = args.rgb_box_distance = False
        with patch.object(self.m, 'estimate', return_value=obj2['pose']), \
                patch.object(viewer, 'estimate_outline', return_value=None):
            obj = viewer.analyze_rgb(dict(source=second, detections=[obj2['detection']]), ['board1'], None, args)[0][0]
        self.assertNotIn('rgb_temporal', obj)
        self.assertNotIn('rgb_box', obj)
        enabled = viewer.parse_args(['--midas', 'on', '--tracker', 'efficienttam'])
        self.assertTrue(enabled.midas)
        self.assertEqual(enabled.tracker, 'efficienttam')

    def test_box_only_rendering_is_qualified_and_does_not_create_pose_or_ir(self):
        args = viewer.parse_args([])
        args.rgb_metrology, args.size_filter = self.m, 'off'
        pose = dict(valid=False, reason='body boundary unavailable', corners=None)
        image = np.full((480, 640, 3), 180, np.uint8)
        result = dict(source=image, context=None, detections=[(0, 280, 200, 340, 260, .9)],
                      sequence=1, captured_at=10., inference_ms=1., fps=10.)
        with patch.object(self.m, 'estimate', return_value=pose), \
                patch.object(viewer, 'estimate_outline', return_value=None):
            objects = viewer.draw_fused_yolo(image.copy(), result, ['chip2'], None, args)
        obj = objects[0]
        self.assertFalse(obj['pose']['valid'])
        self.assertIsNone(obj['depth'])
        self.assertIn('ROUGH', viewer.rgb_distance_text(pose, box_rough=obj['rgb_box']))
        with patch.object(viewer.cv2, 'putText', wraps=cv2.putText) as rendered:
            viewer.rgb_display_frame(image, objects, args)
        text = [c.args[1] for c in rendered.call_args_list]
        self.assertTrue(any('RGB BOX' in t and 'ROUGH' in t for t in text))
        self.assertTrue(any('no valid depth' in t for t in text))


if __name__ == '__main__':
    unittest.main()
