# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Conservative physical extent gates using independent depth or a configured Z range.

Missing ToF alone never establishes a near-range prior. A detector box cannot
validate its own size-derived RGB distance.
"""
import cv2
import numpy as np


def physical_size_check(metrology, label, box, shape, depth=None, pose=None,
                        working_range=None, tolerance=.4):
    unknown = dict(status='unchecked', trusted=False, source=None, reason='independent scale unavailable')
    entry = metrology.dimensions.get(label)
    if entry is None:
        return unknown
    box = np.array(box, dtype=float, copy=True)
    if box.shape != (4,) or not np.isfinite(box).all() or min(box[2:]-box[:2]) <= 0:
        return unknown
    sizes = [entry[r] for r in ('body', 'including_pins') if r in entry]
    thickness = entry.get('thickness_mm', {}).get('max', 1.5)
    diameter = max(np.sqrt(s['length_mm']**2+s['width_mm']**2+thickness**2) for s in sizes)
    radius = diameter / 2
    if working_range is not None:
        near, far = map(float, working_range)
        source, minimum_z = 'configured working range', near - radius
    elif (depth is not None and depth.get('plane_normal') is not None
          and depth.get('plane_rms_mm', 99) <= 5 and depth.get('point_count', 0) >= 20):
        center_z = float(depth['distance_m']) * 1000
        # The measured surface need not be the object's center. Allow another
        # radius and depth noise before forming any maximum pixel extent.
        noise = max(5., float(depth['plane_rms_mm']) * 3)
        near, far = center_z-radius-noise, center_z+radius+noise
        source, minimum_z = 'ToF plane', near-radius
    else:
        return unknown
    if minimum_z <= 1:
        return dict(unknown, source=source, reason='too close for a finite conservative upper bound')
    height, width = shape[:2]
    complete = min(box[:2]) >= 3 and box[2] < width-3 and box[3] < height-3
    box[[0, 2]] = np.clip(box[[0, 2]], 0, width-1)
    box[[1, 3]] = np.clip(box[[1, 3]], 0, height-1)
    corners = np.array([[box[0], box[1]], [box[2], box[1]], [box[2], box[3]], [box[0], box[3]]])
    k = metrology.camera_matrix(shape)
    corrected = cv2.undistortPoints(corners[:, None, :], k, metrology.distortion).reshape(-1, 2)
    if not np.isfinite(corrected).all():
        return unknown
    extent = np.ptp(corrected, axis=0)
    maximum_ray = np.max(np.abs(corrected), axis=0)
    # Any orientation is enclosed by a sphere. Off-axis perspective and
    # detector localization margins are included; no frontal assumption.
    upper = diameter * np.sqrt(1+maximum_ray**2) / minimum_z
    allowed = upper * (1+tolerance) + 4 / np.array([k[0, 0], k[1, 1]])
    oversized = bool(np.any(extent > allowed))
    shortest_body = min(entry['body']['length_mm'], entry['body']['width_mm'])
    # A planar rectangle contains a disk of diameter equal to its short side.
    # Under any orientation at least one projected span survives; use a loose
    # bound and never apply it to a clipped object.
    lower = max(0., shortest_body/(np.sqrt(2)*far)*max(0.,1-tolerance) - 4/min(k[0,0],k[1,1]))
    undersized = bool(complete and max(extent) < lower)
    mismatch = oversized or undersized
    trusted = True
    if (mismatch and source == 'ToF plane' and pose is not None and pose.get('valid')
            and pose.get('distance_m', 99) < .2):
        # A genuine sub-20cm RGB object may occlude an unmeasurable ToF region
        # and borrow background depth after registration. Keep this ambiguous.
        trusted = False
    return dict(status='mismatch' if mismatch else 'consistent', trusted=trusted,
        source=source, reason=('projected extent exceeds known dimensions' if oversized else
            'projected extent too small for known dimensions' if undersized else 'within conservative size bound'),
        observed_axis_px=(extent*np.array([k[0,0],k[1,1]])).tolist(),
        maximum_axis_px=(allowed*np.array([k[0,0],k[1,1]])).tolist(),
        minimum_max_side_px=lower*min(k[0,0],k[1,1]),
        reference_z_mm=[near, far], missing_depth_is_not_near=True)
