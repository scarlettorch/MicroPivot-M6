# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Regression checks for independent per-object RGB/MiDaS/TAM measurements."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from rgb_metrology import RGBMetrology
from tam_distance import estimate_tam_rgb
from test_rgb_metrology import CONFIG, K, projected
from test_midas_metric import scene


class IndependentTests(unittest.TestCase):
    def test_mask_changes_cannot_change_baseline_rgb_midas_or_ir(self):
        relative,pixels,points,_ = scene()
        image=np.zeros((480,640,3),np.uint8)
        box=(240,160,400,320)
        class Meter:
            def estimate(self,*_,**__):
                return dict(valid=False,reason='boundary unclear',corners=None)
        class Fusion:
            def registered_cloud(self,*_):return pixels,points
            def measure(self,p,q,*_,**__):
                if not len(q):return None
                return dict(distance_m=float(np.median(q[:,2]))/1000)
        args=SimpleNamespace(midas=True,tracker='efficienttam',rgb_metrology=Meter(),
                             size_filter='off',rgb_outline=False)
        results=[]
        for left,right in ((240,320),(320,400)):
            mask=np.zeros((480,640),bool);mask[160:320,left:right]=True
            result=dict(source=image,context=np.full((480,640),500,np.float32),
                relative_depth=relative,detections=[(0,*box,.9)],
                tracking=[dict(id=1,mask=mask,fresh_detection=True)])
            with patch.object(viewer,'estimate_outline',return_value=None), \
                 patch.object(viewer,'estimate_tam_rgb',return_value=dict(valid=False,reason='test',corners=None)):
                objects,_,_=viewer.analyze_rgb(result,['chip2'],Fusion(),args)
            results.append(objects[0])
        a,b=results
        self.assertTrue(a['midas']['valid'],a['midas'])
        self.assertEqual(a['pose'],b['pose'])
        self.assertEqual(a['depth'],b['depth'])
        self.assertAlmostEqual(a['midas']['distance_m'],b['midas']['distance_m'])
        self.assertNotEqual(a['tam_depth']['distance_m'],b['tam_depth']['distance_m'])

    def test_mask_supported_chip_pose_uses_current_rgb_and_known_body_size(self):
        image,corners,box=projected('chip2',120,20)
        mask=np.zeros(image.shape[:2],np.uint8)
        cv2.fillConvexPoly(mask,np.rint(corners).astype(np.int32),1)
        meter=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None)
        pose=estimate_tam_rgb(meter,image,box,'chip2',.95,
                              dict(mask=mask,fresh_detection=True))
        value=pose.get('distance_m',pose.get('rough_distance_m'))
        self.assertIsNotNone(value,pose)
        self.assertLess(abs(value-.120)/.120,.10)
        self.assertIn('mask + RGB',pose['source'])

    def test_no_mask_and_missing_current_detection_cannot_reuse_baseline_pose(self):
        image,corners,box=projected('chip2',120,20)
        meter=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None)
        for tracking in (None,dict(mask=None),dict(mask=np.ones(image.shape[:2]),fresh_detection=False)):
            pose=estimate_tam_rgb(meter,image,box,'chip2',.95,tracking)
            self.assertFalse(pose['valid'])
            self.assertNotIn('distance_m',pose)

    def test_partial_mask_cannot_be_treated_as_complete_chip_body(self):
        image,corners,box=projected('chip2',120,20)
        meter=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None)
        mask=np.zeros(image.shape[:2],np.uint8)
        cv2.fillConvexPoly(mask,np.rint(corners).astype(np.int32),1)
        mask[:,:320]=0
        pose=estimate_tam_rgb(meter,image,box,'chip2',.95,dict(mask=mask,fresh_detection=True))
        self.assertFalse(pose['valid'])
        self.assertIn('full body',pose['reason'])

    def test_bad_mask_does_not_borrow_baseline_feature_pose(self):
        image,corners,box=projected('board1',300,20)
        meter=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None)
        mask=np.zeros(image.shape[:2],np.uint8)
        cv2.circle(mask,(320,240),30,1,-1)
        with patch.object(meter,'_feature_pose',side_effect=AssertionError('must not borrow baseline texture')):
            pose=estimate_tam_rgb(meter,image,box,'board1',.95,dict(mask=mask,fresh_detection=True))
        self.assertFalse(pose['valid'])
        self.assertNotIn('distance_m',pose)

    def test_panel_keeps_all_methods_visible_and_distinct(self):
        obj=dict(detection=(0,100,100,150,150,.9),label='chip2',confidence=.9,rejected=False,
                 pose=dict(valid=True,distance_m=.111),depth=dict(distance_m=.444),
                 midas=dict(valid=True,distance_m=.222,extrapolated=False),
                 tam_rgb=dict(valid=True,distance_m=.333),tam_depth=dict(distance_m=.555),
                 tracking=dict(id=1,fresh_detection=True,mask=np.ones((480,640),bool)))
        args=SimpleNamespace(midas=True,tracker='efficienttam',measurement_panel=True,rgb_distance=True)
        original=cv2.putText;texts=[]
        def draw(image,text,point,*rest,**kwargs):
            texts.append((text,point,image.shape));return original(image,text,point,*rest,**kwargs)
        with patch.object(viewer.cv2,'putText',side_effect=draw):
            canvas=viewer.rgb_display_frame(np.zeros((480,640,3),np.uint8),[obj]*10,args)
        values=[line for line,_,_ in texts]
        for marker in ('RGB Z ~ 111','IR Z: 444','MiDaS Z ~ 222',
                       'EfficientTAM mask+RGB Z ~ 333','EfficientTAM mask+IR Z: 555'):
            self.assertEqual(sum(marker in line for line in values),10,marker)
        self.assertTrue(all(0<point[1]<shape[0] for _,point,shape in texts))
        np.testing.assert_array_equal(canvas[:480,:640],np.zeros((480,640,3),np.uint8))
        method_positions=[point[1] for line,point,_ in texts if any(marker in line for marker in
            ('RGB Z ~ 111','IR Z: 444','MiDaS Z ~ 222','EfficientTAM mask+RGB Z ~ 333','EfficientTAM mask+IR Z: 555'))]
        self.assertEqual(len(method_positions),len(set(method_positions)))

    def test_measurements_do_not_cover_objects_when_side_panel_is_enabled(self):
        image,_,box=projected('chip2',120,20)
        args=SimpleNamespace(rgb_metrology=RGBMetrology(CONFIG,K,np.zeros(5),reference_dir=None),
                             rgb_outline=True,rgb_distance=True,size_filter='off',measurement_panel=True)
        result=dict(source=image,detections=[(0,*box,.9)],context=None,inference_ms=10,fps=20)
        original=cv2.putText
        for enabled in (True,False):
            args.measurement_panel=enabled;texts=[]
            def draw(canvas,text,*rest,**kwargs):
                texts.append(text);return original(canvas,text,*rest,**kwargs)
            with patch.object(viewer.cv2,'putText',side_effect=draw):
                objects=viewer.draw_fused_yolo(image.copy(),result,['chip2'],None,args)
            self.assertTrue(objects[0]['pose']['valid'])
            self.assertEqual(any('RGB Z~' in t for t in texts),not enabled)


if __name__=='__main__':
    unittest.main()
