#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Distance visibility, missing-depth and explicitly qualified size fallback checks."""
from pathlib import Path
from types import SimpleNamespace
from contextlib import ExitStack, redirect_stdout
import io
import struct
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from rgb_metrology import RGBMetrology, load_dimensions, measurement_boundary
from test_rgb_metrology import projected, K

ROOT=Path(__file__).resolve().parent
DIMENSIONS=load_dimensions(ROOT/'model/object_dimensions.json')


class DisplayTests(unittest.TestCase):
    def setUp(self):
        self.m=RGBMetrology(DIMENSIONS,K,np.zeros(5),reference_dir=None)
        self.args=SimpleNamespace(rgb_metrology=self.m,rgb_distance=True,rgb_outline=True,
                                  size_filter='off',depth_fusion=True,measurement_panel=True)

    def test_rgb_value_is_visible_with_no_tof_and_overlapping_objects(self):
        image=np.zeros((480,640,3),np.uint8)
        objects=[]
        for i in range(8):
            objects.append(dict(detection=(2,200,200,240,240,.9),label='chip1',confidence=.9,
                                pose=dict(valid=True,distance_m=.100+.01*i,tilt_reliable=True),depth=None,rejected=False))
        raw_put_text=cv2.putText
        with patch.object(viewer.cv2,'putText',wraps=raw_put_text) as render:
            out=viewer.rgb_display_frame(image,objects,self.args)
        self.assertEqual(out.shape,(480,1040,3))
        np.testing.assert_array_equal(out[:,:640],image)
        calls=[c.args for c in render.call_args_list]
        rgb=[c for c in calls if c[1].startswith('RGB Z ~')]
        self.assertEqual(len(rgb),8)
        for i,c in enumerate(rgb):
            self.assertIn(f'{100+i*10} mm',c[1])
            self.assertEqual(c[0].shape[1],400) # Drawn outside all source-image labels.
            self.assertTrue(0<c[2][1]<480)
        self.assertEqual(len(set(c[2][1] for c in rgb)),8)
        self.assertEqual(sum('no valid depth' in c[1] for c in calls),8)
        self.args.measurement_panel=False
        self.assertIs(viewer.rgb_display_frame(image,objects,self.args),image)

    def test_missing_calibration_disabled_and_candidate_states(self):
        image=np.zeros((480,640,3),np.uint8)
        self.args.rgb_metrology=None
        obj=dict(detection=(0,10,10,50,50,.9),label='board1',confidence=.9,
                 pose=dict(valid=False,reason='RGB calibration unavailable'),depth=None,rejected=False)
        raw_put_text=cv2.putText
        with patch.object(viewer.cv2,'putText',wraps=raw_put_text) as render:
            viewer.rgb_display_frame(image,[obj],self.args)
        text=[c.args[1] for c in render.call_args_list]
        self.assertTrue(any('NOT READY' in line for line in text))
        self.assertTrue(any('calibration unavailable' in line for line in text))
        self.assertFalse(any('RGB Z ~' in line for line in text))
        self.assertEqual(viewer.rgb_distance_text(obj['pose'],False),'RGB: disabled')
        self.assertIn('80-120 mm',viewer.rgb_distance_text(dict(valid=False,distance_candidates_m=[.08,.12])))

    def test_full_pipeline_shows_rgb_without_paired_depth(self):
        image,q,box=projected('chip2',100,20)
        result=dict(source=image,detections=[(0,*box,.9)],context=None,inference_ms=10,fps=20)
        objects=viewer.draw_fused_yolo(image.copy(),result,['chip2'],None,self.args)
        self.assertTrue(objects[0]['pose']['valid'])
        text=viewer.rgb_distance_text(objects[0]['pose'])
        self.assertIn('mm',text)
        out=viewer.rgb_display_frame(image,objects,self.args)
        self.assertGreater(np.count_nonzero(out[:,640:]),100)

    def test_frontal_body_scale_and_pose_failure_fallback(self):
        for z in (80,150,200):
            image,q,box=projected('chip2',z,0)
            boundary,_=measurement_boundary(image,box,None,'chip2','body')
            rough=self.m._rough_body_distance(image,boundary,'chip2',.9)
            self.assertIn('rough_distance_m',rough)
            self.assertLess(abs(rough['rough_distance_m']*1000-z)/z,.06)
        image,q,box=projected('chip2',100,0)
        with patch.object(self.m,'_fit_pose',return_value=[]):
            pose=self.m.estimate(image,box,None,'chip2',confidence=.9)
            self.assertFalse(pose['valid']) # Does not masquerade as a valid pose.
            self.assertIn('flat assumed',viewer.rgb_distance_text(pose))
            self.assertIsNone(pose.get('rotation'))
            self.m.rough_distance=False
            self.assertNotIn('rough_distance_m',self.m.estimate(image,box,None,'chip2',confidence=.9))

    def test_rough_rejects_low_confidence_clipping_blank_circle_and_wrong_reference(self):
        image,q,box=projected('chip2',100,0)
        boundary,_=measurement_boundary(image,box,None,'chip2','body')
        self.assertEqual(self.m._rough_body_distance(image,boundary,'chip2',.5),{})
        self.assertEqual(self.m._rough_body_distance(image,boundary-400,'chip2',.9),{})
        self.assertEqual(self.m._rough_body_distance(np.full_like(image,180),boundary,'chip2',.9),{})
        self.assertEqual(self.m._rough_body_distance(image,boundary,'chip1',.9),{})
        circle=np.full_like(image,230);cv2.circle(circle,(320,240),35,(25,25,25),-1)
        contour=cv2.findContours(cv2.inRange(circle,(0,0,0),(100,100,100)),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0][0]
        self.assertEqual(self.m._rough_body_distance(circle,contour,'chip2',.9),{})
        pins=RGBMetrology(DIMENSIONS,K,np.zeros(5),reference='including_pins',reference_dir=None)
        self.assertEqual(pins._rough_body_distance(image,boundary,'chip2',.9),{})

    def test_rgb_calibration_survives_invalid_depth_and_extrinsics(self):
        values=[500.,500.,320.,240.,K[0,0],K[1,1],K[0,2],K[1,2]]
        values += [1.,0.,0.,0.,1.,0.,0.,0.,1.] + [0.]*13
        image,_,box=projected('chip2',100,20)
        # RGB-only is valid even when the depth camera or its transform is not.
        for index,value in ((0,0.),(1,float('nan')),(8,float('nan')),
                            (8,0.),(17,float('nan')),(20,float('nan'))):
            packet_values=values.copy();packet_values[index]=value
            packet=struct.pack('<30f',*packet_values)
            k,d=viewer.parse_rgb_calibration(packet)
            meter=RGBMetrology(DIMENSIONS,k,d,reference_dir=None)
            pose=meter.estimate(image,box,None,'chip2',confidence=.9)
            self.assertTrue(pose['valid'],pose)
            self.assertLess(abs(pose['distance_m']-.100),.006)
            self.assertIn('mm',viewer.rgb_distance_text(pose))
            with self.assertRaises(ValueError):
                viewer.parse_calibration(packet)
        # Distortion order is SDK k1,k2,k3,p1,p2 -> OpenCV k1,k2,p1,p2,k3.
        values[25:30]=[.1,.2,.3,.4,.5]
        _,d=viewer.parse_rgb_calibration(struct.pack('<30f',*values))
        np.testing.assert_allclose(d,[.1,.2,.4,.5,.3])
        for index,value in ((4,0.),(5,float('nan')),(6,float('nan')),(29,float('nan'))):
            invalid=values.copy();invalid[index]=value
            with self.assertRaises(ValueError):
                viewer.parse_rgb_calibration(struct.pack('<30f',*invalid))
        with self.assertRaises(ValueError):
            viewer.parse_rgb_calibration(b'')

    def test_main_rgb_only_packet_then_full_calibration_without_camera_or_gui(self):
        with patch('sys.argv',['hp60c_live_view.py']):
            args=viewer.parse_args()
        args.yolo_worker=args.yolo_model=str(Path(__file__).resolve())
        args.rgb_board_features=False
        image,_,box=projected('chip2',100,20)
        values=[500.,500.,320.,240.,K[0,0],K[1,1],K[0,2],K[1,2]]
        values += [1.,0.,0.,0.,1.,0.,0.,0.,1.] + [0.]*13
        partial=values.copy();partial[0]=0.;partial[17]=float('nan')
        packets=[(3,0,0,struct.pack('<30f',*partial)), (4,0,0,b''),
                 (1,640,480,image.tobytes()), (5,0,0,b''),
                 (3,0,0,struct.pack('<30f',*values))]
        process=Mock();process.poll.return_value=None
        process.terminate.side_effect=lambda: setattr(process.poll,'return_value',0)
        worker=Mock();latest=[None]
        def submit(source,context=None):
            latest[0]=dict(source=source,detections=[(3,*box,.9)],context=context,
                           sequence=1,inference_ms=10,fps=20)
        worker.submit.side_effect=submit
        worker.result.side_effect=lambda: (latest[0],None)
        rendered=[];draw=viewer.draw_fused_yolo
        def render(*a):
            objects=draw(*a)
            rendered.append((a[3],objects))
            return objects
        with ExitStack() as stack, redirect_stdout(io.StringIO()) as output:
            stack.enter_context(patch.object(viewer,'parse_args',return_value=args))
            # The public source package omits proprietary SDK binaries. Pretend the
            # two paths exist because start_sdk is mocked in this offline test.
            real_isfile = viewer.os.path.isfile
            stack.enter_context(patch.object(viewer.os.path,'isfile',
                side_effect=lambda path: path in (args.bridge,args.config) or real_isfile(path)))
            stack.enter_context(patch.object(viewer,'AsyncYolo',return_value=worker))
            stack.enter_context(patch.object(viewer,'start_sdk',return_value=(process,None)))
            stack.enter_context(patch.object(viewer,'sdk_stream',return_value=iter(packets)))
            for name in ('namedWindow','imshow','destroyAllWindows'):
                stack.enter_context(patch.object(viewer.cv2,name))
            stack.enter_context(patch.object(viewer.cv2,'waitKey',return_value=-1))
            stack.enter_context(patch.object(viewer,'draw_fused_yolo',side_effect=render))
            viewer.main()
        self.assertIn('RGB intrinsics ready',output.getvalue())
        self.assertIn('depth fusion disabled',output.getvalue())
        self.assertIn('depth-to-RGB calibration ready',output.getvalue())
        self.assertEqual(len(rendered),2) # Late full calibration redraws the same result.
        self.assertIsNone(rendered[0][0])
        self.assertIsInstance(rendered[1][0],viewer.DepthFusion)
        for _,objects in rendered:
            self.assertTrue(objects[0]['pose']['valid'])
            self.assertIn('mm',viewer.rgb_distance_text(objects[0]['pose']))
            self.assertIsNone(objects[0]['depth'])
        self.assertIsNotNone(args.rgb_metrology)
        worker.submit.assert_called_once()
        worker.close.assert_called_once()
        process.terminate.assert_called_once()


if __name__=='__main__':
    unittest.main(verbosity=2)
