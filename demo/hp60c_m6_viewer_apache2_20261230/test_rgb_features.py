#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Known physical projection tests for PCB texture fallback and wrong matches."""
from pathlib import Path
import unittest

import cv2
import numpy as np

from rgb_metrology import RGBMetrology, load_dimensions

ROOT=Path(__file__).resolve().parent
K=np.array([[595.,0,320],[0,595.,240],[0,0,1.]])


def scene(label,z=100,x=20,tilt=20):
    texture=cv2.imread(str(ROOT/'model/rgb_references'/f'{label}.png'))
    corners=np.array([[-40.5,-30,0],[40.5,-30,0],[40.5,30,0],[-40.5,30,0]],float)
    q=cv2.projectPoints(corners,np.array([.05,np.radians(tilt),.10]),
                        np.array([float(x),0.,float(z)]),K,np.zeros(5))[0].reshape(4,2)
    h,w=texture.shape[:2]
    transform=cv2.getPerspectiveTransform(np.float32([[0,0],[w-1,0],[w-1,h-1],[0,h-1]]),q.astype(np.float32))
    image=cv2.warpPerspective(texture,transform,(640,480),borderValue=(220,220,220))
    image=cv2.GaussianBlur(image,(3,3),.5)
    rng=np.random.default_rng(901)
    image=np.clip(image.astype(float)+rng.normal(0,1.5,image.shape),0,255).astype(np.uint8)
    lo=np.maximum(q.min(0),0);hi=np.minimum(q.max(0),[639,479])
    return image,(*lo,*hi),q


class FeaturesTests(unittest.TestCase):
    def setUp(self):
        cv2.setRNGSeed(9)
        self.m=RGBMetrology(load_dimensions(ROOT/'model/object_dimensions.json'),K,np.zeros(5))

    def test_partial_board_distance_without_four_visible_corners(self):
        for label in ('board1','board2'):
            for z,x,tilt in ((100,25,20),(80,-10,30),(150,0,35)):
                with self.subTest(label=label,z=z,x=x):
                    image,box,q=scene(label,z,x,tilt)
                    # No outline supplied: all pose information must come from texture.
                    pose=self.m.estimate(image,box,None,label)
                    self.assertTrue(pose['valid'],pose)
                    self.assertEqual(pose['method'],'features')
                    self.assertGreaterEqual(pose['feature_inliers'],12)
                    self.assertLess(abs(pose['distance_m']*1000-z)/z,.03)
                    expected_rot=cv2.Rodrigues(np.array([.05,np.radians(tilt),.10]))[0]
                    expected_tilt=np.degrees(np.arccos(abs(expected_rot[2,2])))
                    self.assertAlmostEqual(pose['tilt_deg'],expected_tilt,delta=3)
                    # No automatic size check from unseen corners.
                    if pose['clipped']:
                        self.assertEqual(self.m.check_size(label,pose,None,image.shape)['status'],'unchecked')

    def test_wrong_template_blank_and_unrelated_detector_box(self):
        for actual,wrong in (('board1','board2'),('board2','board1')):
            image,box,_=scene(actual,120,0,20)
            self.assertFalse(self.m.estimate(image,box,None,wrong)['valid'])
        self.assertFalse(self.m.estimate(np.full_like(image,180),box,None,'board1')['valid'])
        self.assertFalse(self.m.estimate(image,(0,0,35,35),None,'board1')['valid'])

    def test_missing_references_and_insufficient_spatial_support(self):
        image,box,_=scene('board1',100,0,20)
        disabled=RGBMetrology(load_dimensions(ROOT/'model/object_dimensions.json'),K,np.zeros(5),reference_dir=None)
        self.assertFalse(disabled.estimate(image,box,None,'board1')['valid'])
        tiny=np.full_like(image,220)
        tiny[210:240,280:330]=image[210:240,280:330]
        self.assertFalse(self.m.estimate(tiny,(0,0,639,479),None,'board1')['valid'])


if __name__=='__main__':
    unittest.main(verbosity=2)
