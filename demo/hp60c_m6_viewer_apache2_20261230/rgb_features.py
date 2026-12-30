# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Known-PCB planar feature correspondences, including partially visible boards.

References are physical board textures, not training labels or detector boxes.
A returned homography is only a proposal; calibrated multi-point PnP must also fit.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np


class BoardFeatures:
    def __init__(self, directory):
        self.directory = Path(directory)
        self.sift = None
        self.references = {}
        self.frame = None
        self.points = None
        self.descriptors = None
        self.loaded = False
        self.fast = False
        self.indices = {}

    def _load(self):
        self.loaded = True
        manifest_path = self.directory / 'manifest.json'
        if not manifest_path.is_file() or not hasattr(cv2, 'SIFT_create'):
            return
        manifest = json.loads(manifest_path.read_text())
        self.sift = cv2.SIFT_create(nfeatures=3500, contrastThreshold=.015, edgeThreshold=12)
        for label, item in manifest['references'].items():
            path = self.directory / item['file']
            if hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
                raise ValueError(f'RGB reference checksum mismatch: {path}')
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            locations, descriptors = [], []
            # A blurred video frame does not preserve all fine still-photo
            # features. A reference pyramid keeps coarser patterns available.
            for scale in ((.5, .3) if self.fast else (1., .5)):
                view = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                keypoints, desc = self.sift.detectAndCompute(view, None)
                if desc is None:
                    continue
                xy = np.asarray([p.pt for p in keypoints], np.float32)
                xy /= [view.shape[1]-1, view.shape[0]-1]
                locations.append(xy); descriptors.append(desc)
            if descriptors:
                self.references[label] = (np.vstack(locations), np.vstack(descriptors))
        if self.fast:
            for label, (_, desc) in self.references.items():
                if len(desc) < 2:
                    continue
                # Index fixed board descriptors once. In live mode the query
                # points belong to the frame, opposite to the offline matcher.
                index = cv2.FlannBasedMatcher(dict(algorithm=1, trees=4), dict(checks=48))
                index.add([desc])
                index.train()
                self.indices[label] = index
            self.sift = cv2.SIFT_create(nfeatures=650, contrastThreshold=.015, edgeThreshold=12)
        else:
            self.matcher = cv2.BFMatcher(cv2.NORM_L2)

    def match(self, image, box, label, physical_size, k, distortion):
        if not self.loaded:
            self._load()
        if label not in self.references:
            return None
        if image is not self.frame:
            self.frame = image
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            if self.fast:
                gray = cv2.resize(gray, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
            keypoints, self.descriptors = self.sift.detectAndCompute(gray, None)
            self.points = np.asarray([p.pt for p in keypoints], np.float32).reshape(-1, 2)
            if self.fast:
                self.points = (self.points + .5) * (np.array(image.shape[1::-1]) / gray.shape[1::-1]) - .5
        if self.descriptors is None:
            return None
        left, top, right, bottom = box
        ids = np.flatnonzero((self.points[:, 0] >= left-8) & (self.points[:, 0] <= right+8)
                             & (self.points[:, 1] >= top-8) & (self.points[:, 1] <= bottom+8))
        if len(ids) < 12:
            return None
        ref_xy, ref_descriptors = self.references[label]
        target = self.descriptors[ids]
        if self.fast:
            if label not in self.indices:
                return None
            pairs = self.indices[label].knnMatch(target, k=2)
        else:
            pairs = self.matcher.knnMatch(ref_descriptors, target, k=2)
        matches = [a for pair in pairs if len(pair)==2 for a,b in [pair]
                   if a.distance < .76*b.distance]
        # SIFT can attach two orientations to one point; count physical locations once.
        unique = {}
        seen_ref = set()
        for m in sorted(matches, key=lambda m:m.distance):
            frame_id, ref_id = (m.queryIdx, m.trainIdx) if self.fast else (m.trainIdx, m.queryIdx)
            key = tuple(np.rint(self.points[ids[frame_id]]*2).astype(int))
            if key in unique or (self.fast and ref_id in seen_ref):
                continue
            unique[key] = (frame_id, ref_id)
            seen_ref.add(ref_id)
        matches = list(unique.values())
        if len(matches) < 12:
            return None
        frame_ids, ref_ids = np.asarray(matches).T
        xy = (ref_xy[ref_ids]-.5)*physical_size
        pixels = self.points[ids[frame_ids]].astype(float)
        corrected = cv2.undistortPoints(pixels.reshape(-1,1,2), k, distortion, P=k).reshape(-1,2)
        homography, mask = cv2.findHomography(xy, corrected, cv2.RANSAC, 2., maxIters=2500, confidence=.995)
        if homography is None or mask is None:
            return None
        inliers = mask.ravel()!=0
        if inliers.sum()<12 or inliers.mean()<.30:
            return None
        src, dst = xy[inliers], pixels[inliers]
        coverage = cv2.contourArea(cv2.convexHull(src.astype(np.float32))) / np.prod(physical_size)
        if coverage<.08 or np.any(np.ptp(src,axis=0)<physical_size*.30):
            return None
        length, width = physical_size
        corners = np.array([[-length/2,-width/2],[length/2,-width/2],
                            [length/2,width/2],[-length/2,width/2]], np.float32)
        proposed = cv2.perspectiveTransform(corners[:,None,:], homography).reshape(4,2)
        if not np.isfinite(proposed).all() or not cv2.isContourConvex(proposed):
            return None
        h,w = image.shape[:2]
        area = cv2.contourArea(proposed)
        visible, polygon = cv2.intersectConvexConvex(proposed, np.float32([[0,0],[w-1,0],[w-1,h-1],[0,h-1]]))
        if area<400 or visible/area<.20 or polygon is None:
            return None
        # A good match to another same-class object outside this detector is not usable.
        px,py,pw,ph = cv2.boundingRect(polygon)
        intersection=max(0,min(px+pw,right)-max(px,left))*max(0,min(py+ph,bottom)-max(py,top))
        if intersection/max(1,pw*ph+(right-left)*(bottom-top)-intersection)<.50:
            return None
        return dict(object_points=np.column_stack((src,np.zeros(len(src)))),
                    image_points=dst, homography_corners=proposed, inliers=int(inliers.sum()),
                    feature_coverage=float(coverage))
