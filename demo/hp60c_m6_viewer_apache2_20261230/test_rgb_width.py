#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Two-side conditional scale: cut end caps and invalid shapes, without camera/GUI."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from rgb_metrology import RGBMetrology, _chip_body
from rgb_width import opposing_side_distance
from test_rgb_metrology import CONFIG,K,projected


def clipped_package(label,z,scale=1.,distortion=None):
    size=CONFIG['classes'][label]['body']
    length,width=size['length_mm'],size['width_mm']
    obj=np.array([[-width/2,-length/2,0],[width/2,-length/2,0],
                  [width/2,length/2,0],[-width/2,length/2,0]],float)
    k=K.copy();k[:2]*=scale
    d=np.zeros(5) if distortion is None else distortion
    tv=np.array([0.,(465-K[1,2])*z/K[1,1],float(z)])
    q=cv2.projectPoints(obj,np.zeros(3),tv,k,d)[0].reshape(-1,2)
    h,w=round(480*scale),round(640*scale)
    super_resolution=4
    canvas=np.full((h*super_resolution,w*super_resolution,3),235,np.uint8)
    cv2.fillConvexPoly(canvas,np.rint(q*super_resolution).astype(np.int32),(25,25,25))
    image=cv2.resize(canvas,(w,h),interpolation=cv2.INTER_AREA)
    image=cv2.GaussianBlur(image,(3,3),.6)
    box=(*np.maximum(q.min(0)-3,[0,0]),*np.minimum(q.max(0)+3,[w,h]))
    return image,box


class WidthTests(unittest.TestCase):
    def setUp(self):
        self.m=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None)

    def test_cut_end_does_not_require_four_corners(self):
        for label in ('chip1','chip2'):
            for z in (80,120,180):
                image,box=clipped_package(label,z)
                pose=self.m.estimate(image,box,None,label,confidence=.95)
                self.assertFalse(pose['valid']) # Frontal assumption is not a solved pose.
                self.assertIn('width_distance_m',pose,(label,z,pose))
                self.assertLess(abs(pose['width_distance_m']*1000-z)/z,.08)
                self.assertNotIn('rotation',pose)
                self.assertNotIn('tilt_deg',pose)
                self.assertEqual(pose['width_lines'].shape,(2,2,2))

    def test_distortion_and_resolution_use_matching_rgb_calibration(self):
        d=np.array([-.1,.02,.001,-.001,0])
        for scale in (.75,1.):
            image,box=clipped_package('chip2',120,scale,d)
            m=RGBMetrology(CONFIG,K,d,reference_dir=None)
            pose=m.estimate(image,box,None,'chip2',confidence=.95)
            self.assertIn('width_distance_m',pose,pose)
            self.assertLess(abs(pose['width_distance_m']-.120)/.120,.08)

    def test_missing_pair_blank_circles_and_tapered_shapes_are_rejected(self):
        for radius in (12,20,35,60):
            for cy in (240,465):
                image=np.full((480,640,3),235,np.uint8)
                cv2.circle(image,(320,cy),radius,(25,25,25),-1)
                box=(320-radius-3,max(0,cy-radius-3),320+radius+3,min(480,cy+radius+3))
                contour=_chip_body(image,box,allow_partial=True)
                self.assertEqual(opposing_side_distance(image,contour,[10,10],K,np.zeros(5)),{},(radius,cy))
        image=np.full((480,640,3),235,np.uint8)
        cv2.fillConvexPoly(image,np.array([[300,200],[345,265],[305,255]]),(25,25,25))
        contour=_chip_body(image,(295,195,350,270),allow_partial=True)
        self.assertEqual(opposing_side_distance(image,contour,[9,3.5],K,np.zeros(5)),{})
        # The right side is outside the image; the image border must not vote.
        image=np.full((480,640,3),235,np.uint8);image[200:300,610:]=(25,25,25)
        contour=_chip_body(image,(605,195,640,305),allow_partial=True)
        self.assertEqual(opposing_side_distance(image,contour,[9,3.5],K,np.zeros(5)),{})
        self.assertEqual(opposing_side_distance(np.full_like(image,180),contour,[9,3.5],K,np.zeros(5)),{})

    def test_low_confidence_switches_and_pixel_limit(self):
        image,box=clipped_package('chip2',120)
        self.assertNotIn('width_distance_m',self.m.estimate(image,box,None,'chip2',confidence=.4))
        self.m.width_distance=False
        self.assertNotIn('width_distance_m',self.m.estimate(image,box,None,'chip2',confidence=.95))
        self.m.width_distance=True;self.m.rough_distance=False
        self.assertNotIn('width_distance_m',self.m.estimate(image,box,None,'chip2',confidence=.95))
        self.m.rough_distance=True;self.m.min_edge_px=100
        self.assertNotIn('width_distance_m',self.m.estimate(image,box,None,'chip2',confidence=.95))
        pins=RGBMetrology(CONFIG,K,np.zeros(5),reference='including_pins',reference_dir=None)
        self.assertNotIn('width_distance_m',pins.estimate(image,box,None,'chip2',confidence=.95))

    def test_display_and_independent_size_check_without_tof(self):
        image,box=clipped_package('chip2',120)
        args=SimpleNamespace(rgb_metrology=self.m,rgb_distance=True,rgb_outline=True,
                             size_filter='filter',depth_fusion=True,measurement_panel=True)
        result=dict(source=image,detections=[(0,*box,.95)],context=None,inference_ms=10,fps=20)
        rendered=image.copy()
        objects=viewer.draw_fused_yolo(rendered,result,['chip2'],None,args)
        pose=objects[0]['pose']
        self.assertIn('width_distance_m',pose)
        self.assertIn('2 sides/flat',viewer.rgb_distance_text(pose))
        self.assertEqual(objects[0]['size_check']['status'],'unchecked')
        self.assertFalse(objects[0]['rejected'])
        self.assertIsNone(objects[0]['depth'])
        panel=viewer.rgb_display_frame(rendered,objects,args)
        self.assertEqual(panel.shape,(480,1040,3))

    def test_existing_complete_pose_is_not_replaced(self):
        image,_,box=projected('chip2',100,20)
        with patch.object(self.m,'_conditional_distance',side_effect=AssertionError('unexpected fallback')):
            pose=self.m.estimate(image,box,None,'chip2',confidence=.95)
        self.assertTrue(pose['valid'])
        self.assertNotIn('width_distance_m',pose)


if __name__=='__main__':
    unittest.main(verbosity=2)
