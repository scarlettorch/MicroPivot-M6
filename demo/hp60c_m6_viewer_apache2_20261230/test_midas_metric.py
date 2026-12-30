# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Geometry alignment, blind-zone rejection and auxiliary isolation checks."""
from pathlib import Path
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from midas_metric import align_inverse_depth, stable_hardware_depth, object_distance, distance_text
from midas_inference import MidasProcess


def scene():
    yy, xx = np.mgrid[:480, :640]
    z = .3 + .5*xx/640 + .1*yy/480
    relative = ((1./z-.1)/.002).astype(np.float32)
    v, u = np.mgrid[4:476:4, 4:636:4]
    pixels = np.column_stack((u.ravel(), v.ravel())).astype(np.float32)
    points = np.column_stack((np.zeros(pixels.shape), z[v, u].ravel()*1000)).astype(np.float32)
    return relative, pixels, points, z


class MetricTests(unittest.TestCase):
    def test_robust_scale_and_shift_recovers_metric_depth(self):
        d, p, q, z = scene()
        rng = np.random.default_rng(8)
        noisy = q.copy()
        noisy[:, 2] *= 1+rng.normal(0, .002, len(q))
        indices = rng.choice(len(q), int(len(q)*.15), replace=False)
        noisy[indices, 2] *= 1.5
        alignment = align_inverse_depth(d, p, noisy)
        self.assertTrue(alignment['valid'], alignment)
        recovered = 1/(alignment['a']*d+alignment['b'])
        self.assertLess(float(np.median(abs(recovered-z)/z)), .005)
        result = object_distance(d, alignment, [280, 200, 360, 280])
        self.assertTrue(result['valid'], result)
        self.assertLess(abs(result['distance_m']-np.median(z[220:260,300:340])), .005)

    def test_one_plane_cannot_determine_scale_and_shift(self):
        d, p, q, _ = scene()
        q[:, 2] = 500
        self.assertIn('different depths', align_inverse_depth(d, p, q)['reason'])

    def test_no_stale_scale_when_anchors_disappear(self):
        d, p, q, _ = scene()
        self.assertTrue(align_inverse_depth(d, p, q)['valid'])
        result = align_inverse_depth(d, None, None)
        self.assertFalse(result['valid'])
        self.assertFalse(object_distance(d, result, [280,200,360,280])['valid'])

    def test_wrong_direction_or_unrelated_map_rejected(self):
        d, p, q, _ = scene()
        self.assertFalse(align_inverse_depth(-d, p, q)['valid'])
        yy, xx = np.mgrid[:480, :640]
        wrong = (np.sin(xx/20)+np.cos(yy/30)).astype(np.float32)
        self.assertFalse(align_inverse_depth(wrong, p, q)['valid'])

    def test_bad_spatial_holdout_cannot_be_hidden_by_good_training_fit(self):
        d, p, q, _ = scene()
        held = ((p[:,0]//16).astype(int)+2*(p[:,1]//16).astype(int)) % 5 == 0
        q[held, 2] *= 1.5
        alignment = align_inverse_depth(d, p, q)
        self.assertFalse(alignment['valid'], alignment)
        self.assertIn('holdout', alignment['reason'])

    def test_flat_model_output_and_small_targets_are_rejected(self):
        d, p, q, _ = scene()
        self.assertFalse(align_inverse_depth(np.ones_like(d), p, q)['valid'])
        alignment = align_inverse_depth(d, p, q)
        self.assertFalse(object_distance(d, alignment, [200,200,205,205])['valid'])

    def test_blind_zone_holes_and_depth_edges_not_anchors(self):
        z = np.full((50,60), 400, np.float32)
        z[:10] = 199; z[20:25,20:25] = 0; z[30:,30:] = 900
        z[12,12] = np.nan; z[14,14] = 5000
        stable = stable_hardware_depth(z)
        self.assertTrue(np.all(stable[:12] == 0))
        self.assertEqual(stable[22,22], 0)
        self.assertEqual(stable[30,30], 0)
        self.assertEqual(stable[40,40], 900)
        self.assertTrue(np.isfinite(stable).all())

    def test_extrapolation_is_bounded_and_labelled(self):
        d, p, q, _ = scene()
        alignment = align_inverse_depth(d, p, q)
        near = np.full_like(d, (1/.2-alignment['b'])/alignment['a'])
        estimate = object_distance(near, alignment, [200,200,250,250])
        self.assertTrue(estimate['valid']); self.assertTrue(estimate['extrapolated'])
        self.assertIn('extrap AUX', distance_text(estimate))
        self.assertFalse(object_distance(near, alignment, [200,200,250,250], extrapolation=1)['valid'])
        too_near = np.full_like(d, (1/.06-alignment['b'])/alignment['a'])
        self.assertFalse(object_distance(too_near, alignment, [200,200,250,250])['valid'])

    def test_defaults_do_not_enable_models(self):
        args = viewer.parse_args([])
        self.assertFalse(args.midas)
        self.assertEqual(args.tracker, 'none')

    def test_midas_is_not_used_for_pose_size_or_class_confidence(self):
        d, p, q, _ = scene()
        class Fusion:
            def registered_cloud(self, *_): return p, q
            def measure(self, *_args, **_kwargs): return None
        class Metrology:
            def estimate(self, *_args, **_kwargs):
                return dict(valid=False, reason='body boundary unavailable', corners=None)
            def check_size(self, label, pose, depth, *_args, **_kwargs):
                assert depth is None
                assert not pose['valid'] and 'distance_m' not in pose
                return dict(status='unchecked', trusted=False, source=None, dimensions_mm=None)
        args = SimpleNamespace(midas=True, rgb_metrology=Metrology(), rgb_outline=False,
                               size_filter='filter', depth_fusion=True)
        result = dict(source=np.zeros((480,640,3),np.uint8), relative_depth=d,
                      context=np.full((480,640),500,np.float32), detections=[(0,280,200,360,280,.9)])
        with patch.object(viewer, 'estimate_outline', return_value=None):
            objects, _, _ = viewer.analyze_rgb(result, ['chip2'], Fusion(), args)
        obj = objects[0]
        self.assertTrue(obj['midas']['valid'])
        self.assertFalse(obj['pose']['valid']); self.assertFalse(obj['rejected'])
        self.assertEqual(obj['confidence'], .9)

    def test_panel_displays_auxiliary_distance_without_rgb_boundary(self):
        obj = dict(detection=(0,200,200,250,250,.9),label='chip2',confidence=.9,rejected=False,
                   pose=dict(valid=False, reason='body boundary unavailable'),depth=None,
                   midas=dict(valid=True,distance_m=.15,extrapolated=True))
        args = SimpleNamespace(midas=True,measurement_panel=True,rgb_distance=True)
        texts = []
        original = cv2.putText
        def draw(image, text, *rest, **kwargs):
            texts.append(text); return original(image, text, *rest, **kwargs)
        with patch.object(viewer.cv2, 'putText', side_effect=draw):
            viewer.rgb_display_frame(np.zeros((480,640,3),np.uint8),[obj],args)
        self.assertTrue(any('150 mm' in t and 'AUX' in t for t in texts))
        self.assertTrue(any('body unclear' in t for t in texts))

    def test_process_timeout_and_shutdown_are_bounded(self):
        client = object.__new__(MidasProcess)
        client.cancel = threading.Event(); client.close_lock = threading.Lock()
        client.process = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(5)'],
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os = __import__('os'); os.set_blocking(client.process.stdout.fileno(), False)
        started = time.monotonic()
        try:
            with self.assertRaises(TimeoutError):
                client._read(8,time.monotonic()+.05)
            client.cancel.set()
            with self.assertRaises(RuntimeError):
                client._read(8,time.monotonic()+5)
        finally:
            client.close()
        self.assertLess(time.monotonic()-started, 2)
        self.assertIsNotNone(client.process.poll())


if __name__ == '__main__':
    unittest.main()
