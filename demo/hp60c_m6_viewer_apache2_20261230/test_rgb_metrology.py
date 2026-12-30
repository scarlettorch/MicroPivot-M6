#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Geometry and rejection tests; synthetic distances are not camera accuracy claims."""
import json
import struct
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

import hp60c_live_view as viewer
from rgb_metrology import RGBMetrology, load_dimensions, quadrilateral

ROOT = Path(__file__).resolve().parent
CONFIG = load_dimensions(ROOT / 'model/object_dimensions.json')
K = np.array([[595., 0, 320], [0, 595., 240], [0, 0, 1.]])


def projected(label, z, tilt=20, scale=1, distortion=None):
    size = CONFIG['classes'][label]['body']
    l, w = size['length_mm'], size['width_mm']
    obj = np.array([[-l/2,-w/2,0], [l/2,-w/2,0], [l/2,w/2,0], [-l/2,w/2,0]])
    dist = np.zeros(5) if distortion is None else distortion
    k = K.copy(); k[:2] *= scale
    corners = cv2.projectPoints(obj, np.array([0., np.radians(tilt), .12]),
                               np.array([0., 0., float(z)]), k, dist)[0].reshape(4,2)
    im = np.full((round(480*scale), round(640*scale), 3), 235, np.uint8)
    color = (180, 80, 30) if label.startswith('board') else (25, 25, 25)
    cv2.fillConvexPoly(im, np.rint(corners).astype(np.int32), color)
    return im, corners, (*corners.min(0), *corners.max(0))


class MetrologyTests(unittest.TestCase):
    def setUp(self):
        self.m = RGBMetrology(CONFIG, K, np.zeros(5))

    def test_exact_pnp_depth_distortion_and_resize(self):
        dist = np.array([-.1, .02, .001, -.001, 0])
        m = RGBMetrology(CONFIG, K, dist)
        for label, distances in [('board1', (120, 150, 300)), ('chip1', (50,100,150)), ('chip2', (50,100,150))]:
            for z in distances:
                for tilt in (0,20,45):
                    im, q, box = projected(label, z, tilt, .75, dist)
                    with patch('rgb_metrology.quadrilateral', return_value=(q, None)):
                        pose = m.estimate(im, box, None, label)
                    self.assertTrue(pose['valid'], (label,z,tilt,pose))
                    self.assertAlmostEqual(pose['distance_m']*1000, z, delta=.01)
                    expected_rotation=cv2.Rodrigues(np.array([0.,np.radians(tilt),.12]))[0]
                    expected_tilt=np.degrees(np.arccos(abs(expected_rotation[2,2])))
                    self.assertAlmostEqual(pose['tilt_deg'], expected_tilt, delta=.01)

    def test_image_contours_and_low_pixel_rejection(self):
        for label, z in [('board1',150), ('chip1',100), ('chip2',100)]:
            im, q, box = projected(label,z)
            pose = self.m.estimate(im,box,{'contour':np.rint(q).astype(np.int32)},label)
            self.assertTrue(pose['valid'], pose)
            self.assertLess(abs(pose['distance_m']*1000-z)/z,.05)
        im,q,box = projected('chip1',300)
        self.assertFalse(self.m.estimate(im,box,{'contour':q},'chip1')['valid'])

    def test_connected_leads_and_rounded_small_body(self):
        im,q,box=projected('chip1',100,0)
        # Deliberately dark connected leads must not double the package width.
        for x in np.linspace(-3.5,3.5,6):
            for side in (-1,1):
                y0,y1=side*1.75,side*3.5
                pin=np.array([[x-.15,y0,0],[x+.15,y0,0],[x+.15,y1,0],[x-.15,y1,0]])
                points=cv2.projectPoints(pin,np.array([0.,0.,.12]),np.array([0.,0.,100.]),K,np.zeros(5))[0]
                cv2.fillConvexPoly(im,np.rint(points).astype(np.int32),(25,25,25))
        extended=(box[0]-3,box[1]-12,box[2]+3,box[3]+12)
        pose=self.m.estimate(im,extended,None,'chip1')
        self.assertTrue(pose['valid'],pose)
        self.assertLess(abs(pose['distance_m']-.1),.008)
        # A 3.5 mm body at this distance has ~10 pixels across its narrow side.
        im,q,box=projected('chip1',200,20)
        pose=self.m.estimate(im,box,None,'chip1')
        if pose['valid']:
            self.assertFalse(pose['tilt_reliable'])
            self.assertLess(abs(pose['distance_m']-.2),.025)
        else:
            # Geometry may have two fits; retain the candidate span without
            # presenting a single arbitrary distance or a unique plane normal.
            self.assertEqual(pose['reason'],'ambiguous distance')
            self.assertLess(pose['distance_candidates_m'][0],pose['distance_candidates_m'][1])

    def test_blank_clipped_and_missing_body(self):
        blank = np.full((480,640,3),180,np.uint8)
        self.assertIsNone(quadrilateral(blank,(200,200,260,230),
                                       {'contour':np.array([[200,200],[260,200],[260,230],[200,230]])},
                                       'board1','body',12)[0])
        im,q,box = projected('board1',50)
        self.assertEqual(self.m.estimate(im,box,{'contour':q},'board1')['reason'],'object clipped')
        # Do not silently use an arbitrary lead-tip polygon as the body.
        self.assertFalse(self.m.estimate(blank,(200,200,260,230),{'contour':q},'chip1')['valid'])

    def test_rounded_short_caps_with_known_projected_scale(self):
        # Physical 9 x 3.5 mm body with 1.2 mm corner radii: the end caps
        # really exist, but their straight portion is much shorter than 45%.
        contour=[]
        radius=1.2
        for cx,cy,start in ((4.5-radius,1.75-radius,0),(-4.5+radius,1.75-radius,90),
                            (-4.5+radius,-1.75+radius,180),(4.5-radius,-1.75+radius,270)):
            for angle in np.linspace(start,start+90,20):
                contour.append([cx+radius*np.cos(np.radians(angle)),
                                cy+radius*np.sin(np.radians(angle)),0.])
        points=cv2.projectPoints(np.asarray(contour),np.array([0.,np.radians(30),1.1]),
                                 np.array([0.,0.,160.]),K,np.zeros(5))[0].reshape(-1,2)
        image=np.full((480,640,3),235,np.uint8)
        cv2.fillConvexPoly(image,np.rint(points).astype(np.int32),(25,25,25))
        image=cv2.GaussianBlur(image,(3,3),.7)
        box=(*points.min(0)-4,*points.max(0)+4)
        pose=self.m.estimate(image,box,None,'chip1',confidence=.95)
        self.assertTrue(pose['valid'],pose)
        self.assertLess(abs(pose['distance_m']-.160)/.160,.08)
        self.assertFalse(pose['tilt_reliable'])

    def test_curved_and_missing_sides_do_not_become_rectangle_poses(self):
        for radius in (12,20,35,60):
            for label in ('chip1','chip2'):
                image=np.full((480,640,3),235,np.uint8)
                cv2.circle(image,(320,240),radius,(25,25,25),-1)
                box=(320-radius-3,240-radius-3,320+radius+3,240+radius+3)
                pose=self.m.estimate(image,box,None,label,confidence=.95)
                self.assertFalse(pose['valid'],(radius,label,pose))
                self.assertNotIn('rough_distance_m',pose)
        # A tapered wedge has straight edges but no fourth physical side.
        image=np.full((480,640,3),235,np.uint8)
        cv2.fillConvexPoly(image,np.array([[300,200],[345,265],[305,255]]),(25,25,25))
        pose=self.m.estimate(image,(295,195,350,270),None,'chip1',confidence=.95)
        self.assertFalse(pose['valid'],pose)
        self.assertNotIn('rough_distance_m',pose)

    def test_no_circular_self_validation(self):
        im,q,box=projected('chip2',100)
        pose=self.m.estimate(im,box,None,'chip2')
        self.assertTrue(pose['valid'])
        check=self.m.check_size('chip2',pose,None,im.shape)
        self.assertEqual(check['status'],'unchecked')
        self.assertFalse(check['trusted'])

    def test_independent_tof_plane_check(self):
        im,q,_=projected('board1',300,0)
        pose={'valid':False,'corners':q} # Independent size does not require own PnP success.
        depth={'plane_normal':np.array([0,0,-1.]), 'plane_center_mm':np.array([0,0,300.]), 'plane_rms_mm':1}
        check=self.m.check_size('board1',pose,depth,im.shape)
        self.assertEqual(check['status'],'consistent'); self.assertTrue(check['trusted'])
        depth['plane_center_mm'][2]=600
        check=self.m.check_size('board1',pose,depth,im.shape)
        self.assertEqual(check['status'],'mismatch')
        depth['plane_rms_mm']=8
        self.assertEqual(self.m.check_size('board1',pose,depth,im.shape)['status'],'unchecked')

    def test_mounted_and_independent_chip_pcb_assumption(self):
        im,bq,box=projected('board1',150,0)
        with patch('rgb_metrology.quadrilateral',return_value=(bq,None)):
            board_pose=self.m.estimate(im,box,None,'board1')
        boards=[dict(pose=board_pose,confidence=.9,rejected=False)]
        _,cq,_=projected('chip2',148.75,0)
        check=self.m.check_size('chip2',{'corners':cq},None,im.shape,boards=boards)
        self.assertEqual(check['status'],'consistent'); self.assertFalse(check['trusted'])
        # An independent chip can project inside the PCB silhouette: never trust that assumption.
        _,cq,_=projected('chip2',65,0)
        check=self.m.check_size('chip2',{'corners':cq},None,im.shape,boards=boards)
        self.assertEqual(check['status'],'mismatch'); self.assertFalse(check['trusted'])
        check=self.m.check_size('chip2',{'corners':cq+[250,0]},None,im.shape,boards=boards)
        self.assertEqual(check['status'],'unchecked')

    def test_runtime_no_depth_and_filter(self):
        im,q,box=projected('board1',300,0)
        result=dict(source=im,context=None,detections=[(0,*box,.9)],inference_ms=20,fps=5)
        args=SimpleNamespace(rgb_metrology=self.m,rgb_distance=True,rgb_outline=True,
                             size_filter='filter',depth_fusion=False)
        objs,_,_=viewer.analyze_rgb(result,['board1'],None,args)
        self.assertFalse(objs[0]['rejected'])
        self.assertTrue(objs[0]['pose']['valid'])
        output=im.copy();viewer.draw_yolo(output,result,['board1'],'RGB',args)
        self.assertTrue(np.any(output!=im))
        measurement={'plane_normal':np.array([0,0,-1.]),'plane_center_mm':np.array([0,0,700.]),'plane_rms_mm':1}
        class FakeDepth:
            def registered_cloud(self,*_): return np.zeros((1,2)),np.zeros((1,3))
            def measure(self,*_,**__):return measurement
        result['context']=np.ones((480,640))
        objs,_,_=viewer.analyze_rgb(result,['board1'],FakeDepth(),args)
        self.assertTrue(objs[0]['rejected'])
        args.size_filter='warn'
        objs,_,_=viewer.analyze_rgb(result,['board1'],FakeDepth(),args)
        self.assertFalse(objs[0]['rejected'])

    def test_dimension_reference_and_thickness(self):
        self.assertEqual(self.m.expected_size('chip1')[0].tolist(),[9.,3.5])
        pins=RGBMetrology(CONFIG,K,np.zeros(5),reference='including_pins')
        self.assertEqual(pins.expected_size('chip1')[0].tolist(),[9.,7.])
        self.assertEqual(pins.expected_size('board1')[1],'body')
        im,q,box=projected('chip2',100)
        self.assertEqual(pins.estimate(im,box,{'contour':q},'chip2')['reason'],
                         'lead-tip boundary unavailable')
        self.assertEqual(CONFIG['classes']['board1']['thickness_mm'],dict(min=1.,max=1.))
        self.assertEqual(CONFIG['classes']['chip1']['thickness_mm'],dict(min=1.,max=1.5))
        # Thickness must not shift standalone top-surface Z.
        im,q,box=projected('chip2',100,20)
        with patch('rgb_metrology.quadrilateral',return_value=(q,None)):
            self.assertAlmostEqual(self.m.estimate(im,box,None,'chip2')['distance_m'],.1,places=5)
        # Invalid depth extrinsics must not prevent use of valid RGB intrinsics.
        values=[500,500,320,240,595,595,320,240]+[0]*22
        payload=struct.pack('<30f',*values)
        with self.assertRaises(ValueError): viewer.parse_calibration(payload)
        cal=viewer.parse_calibration(payload,validate_extrinsics=False)
        RGBMetrology(CONFIG,cal['rgb_k'],cal['rgb_distortion'])


if __name__=='__main__':
    unittest.main(verbosity=2)
