#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Auxiliary policy/measurement/protocol tests; no Torch, camera or GUI needed."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

from efficienttam_stream import TrackingPipeline
import hp60c_live_view as viewer
from tracking_protocol import encode_metadata,decode_metadata


class Backend:
    def __init__(self):
        self.tracks={};self.shape=(64,80);self.removed=[];self.fail=False;self.bad_seed=False
    def reset(self):self.tracks.clear()
    def begin_frame(self,image):self.shape=image.shape[:2]
    def mask(self,box):
        mask=np.zeros(self.shape,bool);l,t,r,b=map(int,box);mask[t:b,l:r]=True;return mask
    def predict(self):return {i:(self.mask(b) if not self.fail else np.zeros(self.shape,bool),5.) for i,b in self.tracks.items()}
    def seed(self,i,box):
        self.tracks[i]=box
        return (np.ones(self.shape,bool) if self.bad_seed else self.mask(box)),5.
    def remove(self,i):self.tracks.pop(i,None);self.removed.append(i)
    def prune(self):pass
    def statistics(self):return dict(images=1,memory_outputs=len(self.tracks))


class AuxiliaryTests(unittest.TestCase):
    def setUp(self):
        self.image=np.full((64,80,3),180,np.uint8)
        self.detection=(0,10,10,30,35,.95)
        self.backend=Backend();self.detector=Mock(return_value=[self.detection])
        self.pipeline=TrackingPipeline(self.detector,self.backend,['chip1','chip2'])
    def initialize(self):
        first=self.pipeline.process(self.image,0.)
        self.assertEqual(first['tracking'][0]['state'],'yolo')
        second=self.pipeline.process(self.image,.1)
        self.assertEqual(second['tracking'][0]['state'],'initialized')
        return second['tracking'][0]['id']

    def test_direct_start_any_scale_and_yolo_every_frame(self):
        identity=self.initialize()
        result=self.pipeline.process(self.image,.2)
        self.assertEqual(self.detector.call_count,3)
        self.assertEqual(result['tracking'][0]['id'],identity)
        self.assertTrue(result['tracking'][0]['fresh_detection'])
        self.assertEqual(result['detections'][0],self.detection)

    def test_auxiliary_cannot_reduce_primary_detection_frequency(self):
        with self.assertRaises(ValueError):
            TrackingPipeline(self.detector,self.backend,['chip1'],detect_every=2)

    def test_current_detection_confidence_and_box_take_priority(self):
        identity=self.initialize()
        current=(0,11,11,31,36,.42);self.detector.return_value=[current]
        result=self.pipeline.process(self.image,.2)
        self.assertEqual(result['detections'][0],current)
        self.assertEqual(result['tracking'][0]['id'],identity)
        self.assertEqual(result['tracking'][0]['last_yolo_confidence'],.42)
        self.assertTrue(result['tracking'][0]['fresh_detection'])

    def test_short_miss_is_auxiliary_and_expires_without_frozen_outputs(self):
        identity=self.initialize();self.detector.return_value=[]
        result=self.pipeline.process(self.image,.2)
        self.assertEqual(result['tracking'][0]['id'],identity)
        self.assertFalse(result['tracking'][0]['fresh_detection'])
        self.assertEqual(result['tracking'][0]['state'],'memory')
        result=self.pipeline.process(self.image,2.2)
        self.assertEqual(result['detections'],[])
        self.assertIn(identity,self.backend.removed)

    def test_slow_cpu_frame_with_current_yolo_does_not_expire_identity(self):
        identity=self.initialize()
        result=self.pipeline.process(self.image,3.0)
        self.assertEqual(result['tracking'][0]['id'],identity)
        self.assertTrue(result['tracking'][0]['fresh_detection'])
        self.assertEqual(result['tracking'][0]['unconfirmed_seconds'],0.)
        self.assertNotIn(identity,self.backend.removed)

    def test_slow_frame_with_different_current_object_cannot_keep_old_memory(self):
        identity=self.initialize()
        self.detector.return_value=[(0,50,10,75,35,.95)]
        result=self.pipeline.process(self.image,3.0)
        self.assertIn(identity,self.backend.removed)
        self.assertIsNone(result['tracking'][0]['id'])

    def test_unknown_new_object_is_not_invented(self):
        self.detector.return_value=[]
        for t in (0.,.1,.2):self.assertEqual(self.pipeline.process(self.image,t)['detections'],[])

    def test_current_class_conflict_retires_old_identity(self):
        identity=self.initialize();current=(1,10,10,30,35,.9)
        self.detector.return_value=[current]
        result=self.pipeline.process(self.image,.2)
        self.assertEqual(result['detections'],[current])
        self.assertIsNone(result['tracking'][0]['id'])
        self.assertIn(identity,self.backend.removed)
        result=self.pipeline.process(self.image,.3)
        self.assertNotEqual(result['tracking'][0]['id'],identity)

    def test_empty_mask_does_not_preserve_old_box_and_reacquire_has_new_id(self):
        identity=self.initialize();self.detector.return_value=[];self.backend.fail=True
        for t in (.2,.3,.4):self.assertEqual(self.pipeline.process(self.image,t)['detections'],[])
        self.backend.fail=False;self.detector.return_value=[self.detection]
        self.pipeline.process(self.image,.5);result=self.pipeline.process(self.image,.6)
        self.assertNotEqual(result['tracking'][0]['id'],identity)

    def test_failed_segmentation_never_blocks_primary_yolo(self):
        self.backend.bad_seed=True;self.pipeline.process(self.image,0.)
        result=self.pipeline.process(self.image,.1)
        self.assertEqual(result['detections'],[self.detection])
        self.assertIsNone(result['tracking'][0]['id'])

    def test_auxiliary_runtime_failure_degrades_to_current_yolo(self):
        self.initialize()
        self.backend.predict=Mock(side_effect=RuntimeError('simulated backend failure'))
        result=self.pipeline.process(self.image,.2)
        self.assertEqual(result['detections'],[self.detection])
        self.assertIsNone(result['tracking'][0]['id'])
        self.assertIn('aux_disabled',result['summary'])
        result=self.pipeline.process(self.image,.3)
        self.assertEqual(result['detections'],[self.detection])
        self.backend.predict.assert_called_once()

    def test_seek_or_long_capture_gap_resets_memory(self):
        identity=self.initialize();result=self.pipeline.process(self.image,10.)
        self.assertIsNone(result['tracking'][0]['id'])
        self.assertIsNotNone(result['summary']['reset'])
        result=self.pipeline.process(self.image,10.1)
        self.assertNotEqual(result['tracking'][0]['id'],identity)

    def test_memory_mask_has_only_separate_current_masked_depth(self):
        meter=Mock();meter.estimate.side_effect=AssertionError('memory-only RGB must not run')
        args=SimpleNamespace(rgb_metrology=meter,rgb_distance=True,rgb_outline=False,size_filter='off',depth_fusion=True)
        mask=np.zeros(self.image.shape[:2],bool);mask[20:40,20:40]=True
        result=dict(source=self.image,context=np.ones((64,80)),detections=[self.detection],
                    tracking=[dict(id=1,mask=mask,state='memory',fresh_detection=False)])
        class Depth:
            def registered_cloud(self,*_):return np.array([[10.,10.],[30.,30.],[50.,50.]]),np.full((3,3),1000.)
            def measure(self,pixels,points,*_,**__):
                np.testing.assert_array_equal(pixels,[[30.,30.]])
                return dict(distance_m=1.)
        objects,_,_=viewer.analyze_rgb(result,['chip1'],Depth(),args)
        self.assertFalse(objects[0]['pose']['valid'])
        self.assertIn('YOLO unconfirmed',viewer.rgb_distance_text(objects[0]['pose']))
        self.assertIsNone(objects[0]['depth'])
        self.assertFalse(objects[0]['tam_rgb']['valid'])
        self.assertEqual(objects[0]['tam_depth']['distance_m'],1.)
        meter.estimate.assert_not_called()

    def test_mask_protocol_preserves_holes_and_rejects_wrong_frame(self):
        mask=np.zeros((64,80),bool);mask[10:30,10:30]=True;mask[15:20,15:20]=False
        encoded=encode_metadata(dict(tracking=[dict(id=1,mask=mask,state='memory')],summary={}))
        decoded=decode_metadata(encoded,80,64,1)
        np.testing.assert_array_equal(decoded['tracks'][0]['mask'],mask)
        with self.assertRaises(ValueError):decode_metadata(encoded,640,480,1)
        with self.assertRaises(ValueError):decode_metadata(encoded,80,64,2)


if __name__=='__main__':unittest.main(verbosity=2)
