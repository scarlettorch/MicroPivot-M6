# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Qualified box scale and short-lived, RGB-only planar feature tracking.

No neural model or sensor is opened here. Neither estimator is a direct ToF
measurement. Box estimates are conditional on a near-frontal, complete target;
temporal estimates require current YOLO confirmation and a recent RGB pose.
"""
import cv2
import numpy as np


def box_distance(metrology, box, label, shape, confidence, reference='auto'):
    entry = metrology.dimensions.get(label)
    box = np.asarray(box, float)
    height, width = shape[:2]
    if (entry is None or confidence < .70 or box.shape != (4,) or not np.isfinite(box).all()
            or min(box[2:] - box[:2]) < 6 or min(box[:2]) < 3
            or box[2] >= width - 3 or box[3] >= height - 3):
        return None
    corners = np.array([[box[0], box[1]], [box[2], box[1]],
                        [box[2], box[3]], [box[0], box[3]]], float)
    corrected = cv2.undistortPoints(corners[:, None, :], metrology.camera_matrix(shape),
                                    metrology.distortion).reshape(-1, 2)
    spans = np.ptp(corrected, axis=0)
    if not np.isfinite(spans).all() or min(spans) <= 0:
        return None
    references = ['body', 'including_pins'] if reference == 'auto' else [reference]
    if reference == 'including_pins' and reference not in entry:
        references = ['body']  # PCB dimensions do not include a lead-tip entry.
    theta = np.linspace(0, np.pi / 2, 181)
    candidates, used = [], []
    for name in references:
        size = entry.get(name)
        if size is None:
            continue
        length, short = size['length_mm'], size['width_mm']
        # A detector AABB changes with in-plane rotation even for a square.
        # Retain all plausible rotations instead of silently assuming angle=0.
        model = np.c_[length * np.cos(theta) + short * np.sin(theta),
                      length * np.sin(theta) + short * np.cos(theta)]
        errors = np.abs(np.log((model[:, 0] / model[:, 1]) / (spans[0] / spans[1])))
        if errors.min() > .30:
            continue
        select = errors <= errors.min() + .06
        predicted = model[select]
        z = np.sum(predicted * predicted, axis=1) / (predicted @ spans)
        candidates.extend(z[(z >= 20) & (z <= 5000)].tolist())
        if len(z):
            used.append(name)
    if not candidates:
        return None
    z = float(np.median(candidates))
    # A conditional envelope for <=35-degree tilt and +/-2-pixel localization.
    # This is NOT a calibrated confidence interval or an error guarantee.
    short_px = float(min(box[2:] - box[:2]))
    low = min(candidates) * np.cos(np.radians(35)) * short_px / (short_px + 4)
    high = max(candidates) * short_px / max(2., short_px - 4)
    return dict(valid=True, distance_m=z / 1000, distance_range_m=[low / 1000, high / 1000],
                method='detector-box', quality='rough', reference='/'.join(used),
                assumption='complete target, near-frontal <=35deg, detector extent matches reference',
                center_pixel=(box[:2] + box[2:]) / 2, tilt_deg=None)


def _fresh(obj):
    tracking = obj.get('tracking')
    return (not obj.get('rejected') and obj.get('confidence', 0) >= .65
            and (tracking is None or tracking.get('fresh_detection', True)))


def _iou(a, b):
    a, b = np.asarray(a), np.asarray(b)
    intersection = float(np.prod(np.maximum(0., np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2]))))
    return intersection / max(1., float(np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2])) - intersection)


class RGBDistanceTracker:
    """LK forward/backward + homography/RANSAC + calibrated planar PnP.

    A coarse box, PCB assumption, MiDaS or TAM result never seeds metric scale.
    References expire by CAPTURE time. Lost detections/ambiguous associations
    drop their tracks; no frozen old distance is ever emitted.
    """
    def __init__(self, max_age=2., max_gap=1.):
        self.max_age, self.max_gap = max_age, max_gap
        self.clear()

    def clear(self):
        self.gray = self.meter = self.timestamp = self.sequence = self.source = None
        self.signature = None
        self.tracks, self.cached = [], []

    @staticmethod
    def _unproject(pixels, metrology, shape, rotation, translation):
        rays_xy = cv2.undistortPoints(np.asarray(pixels, float).reshape(-1, 1, 2),
                      metrology.camera_matrix(shape), metrology.distortion).reshape(-1, 2)
        rays = np.c_[rays_xy, np.ones(len(rays_xy))]
        normal = rotation[:, 2]
        denominator = rays @ normal
        if min(np.abs(denominator)) < .20:
            return None
        z = float(translation @ normal) / denominator
        if not np.isfinite(z).all() or min(z) <= 10:
            return None
        points = (rays * z[:, None] - translation) @ rotation
        points[:, 2] = 0.
        return points

    def _seed(self, gray, obj, metrology, now):
        pose = obj['pose']
        if (not _fresh(obj) or obj['confidence'] < .75 or not pose.get('valid')
                or not pose.get('tilt_reliable', False) or pose.get('method') not in ('edges', 'features')
                or pose.get('rotation') is None or pose.get('tvec') is None or pose.get('corners') is None):
            return None
        # Harris/Shi-Tomasi support and suppression only need a small
        # margin around this polygon. Return full-frame pixel coordinates.
        corners = np.rint(pose['corners']).astype(np.int32).reshape(-1, 2)
        x0, y0 = np.maximum(0, corners.min(0)-5)
        x1, y1 = np.minimum(gray.shape[::-1], corners.max(0)+6)
        if x1 <= x0 or y1 <= y0:
            return None
        crop = gray[y0:y1, x0:x1]
        mask = np.zeros_like(crop)
        cv2.fillConvexPoly(mask, corners - np.array([x0,y0], np.int32), 255)
        mask = cv2.erode(mask, np.ones((3, 3), np.uint8))
        pixels = cv2.goodFeaturesToTrack(crop, maxCorners=100, qualityLevel=.015,
                                         minDistance=3, mask=mask, blockSize=3)
        if pixels is None or len(pixels) < 8:
            return None
        pixels = pixels.reshape(-1, 2) + np.array([x0,y0], np.float32)
        rotation, translation = np.asarray(pose['rotation']), np.asarray(pose['tvec']).reshape(3)
        physical = self._unproject(pixels, metrology, gray.shape, rotation, translation)
        if physical is None:
            return None
        area = float(cv2.contourArea(cv2.convexHull(physical[:, :2].astype(np.float32))))
        size, _ = metrology.expected_size(obj['label'])
        if size is None or area < float(np.prod(size)) * .08:
            return None
        left, top, right, bottom = obj['detection'][1:5]
        box = np.array([[left, top], [right, top], [right, bottom], [left, bottom]], float)
        box3d = self._unproject(box, metrology, gray.shape, rotation, translation)
        if box3d is None:
            return None
        return dict(label=obj['label'], pixels=pixels, physical=physical, area=area,
                    box3d=box3d, seeded_at=now, seed_method=pose['method'],
                    last_z=float(pose['distance_m']))

    def _advance(self, gray, state, metrology, now):
        if now - state['seeded_at'] > self.max_age:
            return None
        before = state['pixels'].astype(np.float32).reshape(-1, 1, 2)
        options = dict(winSize=(21, 21), maxLevel=3,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
        after, forward, error = cv2.calcOpticalFlowPyrLK(self.gray, gray, before, None, **options)
        if after is None:
            return None
        back, backward, _ = cv2.calcOpticalFlowPyrLK(gray, self.gray, after, None, **options)
        if back is None:
            return None
        xy = after.reshape(-1, 2)
        valid = (forward.ravel().astype(bool) & backward.ravel().astype(bool)
                 & np.isfinite(xy).all(axis=1) & (error.ravel() < 35)
                 & (np.linalg.norm(back.reshape(-1, 2) - before.reshape(-1, 2), axis=1) < 1.0)
                 & (xy[:, 0] >= 0) & (xy[:, 0] < gray.shape[1])
                 & (xy[:, 1] >= 0) & (xy[:, 1] < gray.shape[0]))
        if valid.sum() < 8 or valid.mean() < .5:
            return None
        physical, pixels = state['physical'][valid], xy[valid]
        corrected = cv2.undistortPoints(pixels[:, None, :], metrology.camera_matrix(gray.shape),
                                        metrology.distortion, P=metrology.camera_matrix(gray.shape)).reshape(-1, 2)
        homography, inliers = cv2.findHomography(physical[:, :2], corrected, cv2.RANSAC, 2.)
        if homography is None or inliers is None:
            return None
        inliers = inliers.ravel().astype(bool)
        if inliers.sum() < 8 or inliers.mean() < .70:
            return None
        physical, pixels = physical[inliers], pixels[inliers]
        area = cv2.contourArea(cv2.convexHull(physical[:, :2].astype(np.float32)))
        if area < state['area'] * .40:
            return None
        poses = metrology._fit_pose(physical.astype(float), pixels.astype(float), gray.shape)
        if not poses:
            return None
        best = min(poses, key=lambda p: p['reprojection_px'])
        if (not .55 < best['distance_m'] / state['last_z'] < 1.8
                or any(p['reprojection_px'] <= best['reprojection_px'] + .25
                       and abs(p['distance_m'] / best['distance_m'] - 1) > .10 for p in poses)):
            return None
        projected = cv2.projectPoints(state['box3d'], best['rvec'], best['tvec'],
                     metrology.camera_matrix(gray.shape), metrology.distortion)[0].reshape(-1, 2)
        box = np.r_[projected.min(axis=0), projected.max(axis=0)]
        box[[0, 2]] = np.clip(box[[0, 2]], 0, gray.shape[1] - 1)
        box[[1, 3]] = np.clip(box[[1, 3]], 0, gray.shape[0] - 1)
        center = cv2.projectPoints(np.zeros((1, 3)), best['rvec'], best['tvec'],
                    metrology.camera_matrix(gray.shape), metrology.distortion)[0].reshape(2)
        next_state = dict(state, pixels=pixels, physical=physical, last_z=best['distance_m'])
        support = dict(valid=True, distance_m=best['distance_m'], method='rgb-temporal',
            quality='tracked', seed_method=state['seed_method'], reference_age_s=now - state['seeded_at'],
            inliers=len(pixels), reprojection_px=best['reprojection_px'],
            center_pixel=center, tilt_deg=None)
        return dict(state=next_state, box=box, support=support)

    def update(self, image, objects, metrology, sequence, captured_at):
        empty = [None] * len(objects)
        if sequence is None or captured_at is None or not np.isfinite(captured_at):
            self.clear()
            return empty
        now = float(captured_at)
        signature = tuple((o['label'], tuple(o['detection']), bool(o['pose'].get('valid')),
                           bool(o.get('rejected')), _fresh(o)) for o in objects)
        if (self.meter is metrology and sequence == self.sequence and now == self.timestamp
                and image is self.source and signature == self.signature):
            return list(self.cached)
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if (self.meter is not metrology or self.gray is None or self.gray.shape != gray.shape
                or now <= self.timestamp or now - self.timestamp > self.max_gap
                or sequence <= self.sequence):
            self.tracks = []
        seeds = [self._seed(gray, obj, metrology, now) for obj in objects]
        # A new seed supersedes any old track. Keep all same-class
        # proposals when even one instance needs association.
        need = {obj['label'] for obj, seed in zip(objects, seeds) if seed is None and _fresh(obj)}
        predictions = []
        if self.tracks:
            for state in self.tracks:
                if state['label'] not in need:
                    continue
                proposal = self._advance(gray, state, metrology, now)
                if proposal is not None:
                    predictions.append(proposal)
        scores = np.zeros((len(objects), len(predictions)))
        for i, obj in enumerate(objects):
            if _fresh(obj):
                for j, prediction in enumerate(predictions):
                    if obj['label'] == prediction['state']['label']:
                        scores[i, j] = _iou(obj['detection'][1:5], prediction['box'])
        matches = {}
        for i in range(len(objects)):
            if not len(predictions):
                break
            j = int(np.argmax(scores[i]))
            score = scores[i, j]
            if score < .25:
                continue
            row, col = np.sort(scores[i]), np.sort(scores[:, j])
            if ((len(row) > 1 and score - row[-2] < .08)
                    or (len(col) > 1 and score - col[-2] < .08)
                    or int(np.argmax(scores[:, j])) != i):
                continue  # Same-class association is ambiguous: do not guess.
            matches[i] = predictions[j]
        tracks, outputs = [], []
        for i, obj in enumerate(objects):
            seed = seeds[i]
            matched = matches.get(i)
            # Do not retain feature points which are now outside this target.
            if matched is not None:
                pixels = matched['state']['pixels']
                left, top, right, bottom = obj['detection'][1:5]
                inside = ((pixels[:, 0] >= left - 2) & (pixels[:, 0] <= right + 2)
                          & (pixels[:, 1] >= top - 2) & (pixels[:, 1] <= bottom + 2))
                if inside.mean() < .80:
                    matched = None
            outputs.append(matched['support'] if matched is not None and not obj['pose'].get('valid') else None)
            if seed is not None:
                tracks.append(seed)
            elif matched is not None:
                tracks.append(matched['state'])
        self.gray, self.meter, self.timestamp, self.sequence, self.source = gray, metrology, now, sequence, image
        self.signature = signature
        self.tracks, self.cached = tracks[:16], outputs
        return list(outputs)
