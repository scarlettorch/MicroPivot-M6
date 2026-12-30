# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Conditional frontal scale from two observed package sides, never a full pose.

A dark body mask seeds the search. Actual image intensity transitions must
support both sides across a substantial span. Image/crop borders cannot vote.
"""
import cv2
import numpy as np


def opposing_side_distance(image, boundary, physical_size, k, distortion,min_width_px=8):
    if boundary is None:
        return {}
    points = np.asarray(boundary, np.float32).reshape(-1, 2)
    if len(points) < 4:
        return {}
    rect = cv2.minAreaRect(points)
    if min(rect[1]) < 8:
        return {}
    area = cv2.contourArea(points)
    if area / np.prod(rect[1]) < .82:
        return {}
    h, w = image.shape[:2]
    clipped = (points.min() < 3 or points[:, 0].max() >= w-3 or points[:, 1].max() >= h-3)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).astype(np.float32)
    corners = cv2.boxPoints(rect)
    center = np.asarray(rect[0])
    expected_length, expected_width = sorted(physical_size, reverse=True)
    candidates = []
    for axis in (corners[1]-corners[0], corners[2]-corners[1]):
        axis = axis / np.linalg.norm(axis)
        normal = np.array([-axis[1], axis[0]])
        along = (points-center)@axis
        across = (points-center)@normal
        length = np.ptp(along)
        width = np.ptp(across)
        if length < 12 or width < 8:
            continue
        observed_ratio = length/width
        expected_ratio = expected_length/expected_width
        if not (.45 if clipped else .72)*expected_ratio <= observed_ratio <= 1.30*expected_ratio:
            continue
        margin = max(5., width*.25)
        coordinates = np.arange(across.min()-margin, across.max()+margin+.25, .5)
        positions = np.linspace(along.min()+length*.10, along.max()-length*.10, 40)
        grid = center + positions[:, None, None]*axis + coordinates[None, :, None]*normal
        profiles = cv2.remap(gray, grid[:, :, 0].astype(np.float32),
                             grid[:, :, 1].astype(np.float32), cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=255)
        gradients = profiles[:, 2:]-profiles[:, :-2]
        gradient_positions = coordinates[1:-1]
        radius = max(2.5, min(5., width*.10))
        left_ids = np.flatnonzero(np.abs(gradient_positions-across.min()) <= radius)
        right_ids = np.flatnonzero(np.abs(gradient_positions-across.max()) <= radius)
        if not len(left_ids) or not len(right_ids):
            continue
        left_peak = left_ids[np.argmin(gradients[:, left_ids], axis=1)]
        right_peak = right_ids[np.argmax(gradients[:, right_ids], axis=1)]
        rows = np.arange(len(positions))
        left_coord = gradient_positions[left_peak]
        right_coord = gradient_positions[right_peak]
        good = (-gradients[rows, left_peak] >= 8) & (gradients[rows, right_peak] >= 8)
        # Require real pixels both inside and outside each transition. A zero
        # padded/remapped image edge can never stand in for a package edge.
        for offsets in (left_coord-3, left_coord+3, right_coord-3, right_coord+3):
            sample = center + positions[:, None]*axis + offsets[:, None]*normal
            good &= (sample[:, 0] >= 1) & (sample[:, 0] < w-2) & (sample[:, 1] >= 1) & (sample[:, 1] < h-2)
        inside = profiles[rows, np.searchsorted(coordinates, (left_coord+right_coord)*.5).clip(0,len(coordinates)-1)]
        for offsets in (left_coord-3, right_coord+3):
            outside = profiles[rows, np.searchsorted(coordinates, offsets).clip(0,len(coordinates)-1)]
            good &= outside-inside >= 18
        if good.sum() < 20 or good.mean() < .65 or np.ptp(positions[good]) < max(10., width*.45):
            continue
        span = np.ptp(positions[good])
        widths = (right_coord-left_coord)[good]
        median_width = np.median(widths)
        if median_width < max(8,min_width_px):
            continue
        # A few profiles can cross rounded end caps, leads or printing. Keep
        # a majority of consistent pairs, rather than letting one end cap
        # veto otherwise observed parallel sides.
        consistent = np.abs(widths-median_width) <= max(.8,median_width*.06)
        good[np.flatnonzero(good)[~consistent]] = False
        if good.sum() < 20 or good.mean() < .65 or np.ptp(positions[good]) < max(10.,width*.45):
            continue
        span = np.ptp(positions[good])
        median_width = np.median((right_coord-left_coord)[good])
        sides = []
        residuals = []
        for offsets in (left_coord[good],right_coord[good]):
            pixels = center+positions[good,None]*axis+offsets[:,None]*normal
            vx,vy,x,y = cv2.fitLine(pixels.astype(np.float32),cv2.DIST_HUBER,0,.01,.01).ravel()
            direction = np.array([vx,vy])
            if direction@axis < 0:
                direction = -direction
            n = np.array([-direction[1],direction[0]])
            residual = np.abs((pixels-[x,y])@n)
            if np.sqrt(np.mean(residual**2)) > .8 or np.mean(residual <= 1.) < .85:
                break
            sides.append((np.array([x,y]),direction));residuals.append(float(np.mean(residual)))
        if len(sides) != 2 or abs(sides[0][1]@sides[1][1]) < np.cos(np.radians(3.)):
            continue
        # Contrast profiles independently locate the two physical sides. No
        # box/minAreaRect dimension enters the final metric calculation.
        paired = np.stack([center+positions[good,None]*axis+offsets[good,None]*normal
                           for offsets in (left_coord,right_coord)],axis=1)
        normalized = cv2.undistortPoints(paired.reshape(-1,1,2).astype(float),k,distortion).reshape(-1,2,2)
        normalized_widths = np.linalg.norm(normalized[:,1]-normalized[:,0],axis=1)
        z = expected_width / np.median(normalized_widths)
        if not 20 <= z <= 5000:
            continue
        line_ends = np.array([center+t*axis+np.median(offsets[good])*normal
                              for offsets in (left_coord,right_coord)
                              for t in (positions[good].min(),positions[good].max())]).reshape(2,2,2)
        candidates.append(dict(width_distance_m=float(z/1000),width_assumption="near-frontal body",
                               width_px=float(median_width),width_span_px=float(span),
                               width_samples=int(good.sum()),width_lines=line_ends,
                               width_residual_px=float(np.mean(residuals))))
    if not candidates:
        return {}
    if max(c['width_distance_m'] for c in candidates)/min(c['width_distance_m'] for c in candidates) > 1.12:
        return {}
    return min(candidates,key=lambda c:c['width_residual_px'])
