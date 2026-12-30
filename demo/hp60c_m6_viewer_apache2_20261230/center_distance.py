# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Distance-only helpers; a detector box/centroid is never a metric scale."""
import cv2
import numpy as np


def target_center(box, contour=None):
    left, top, right, bottom = map(float, box)
    center = np.array([(left + right) / 2, (top + bottom) / 2])
    if contour is not None:
        polygon = np.asarray(contour, np.float32).reshape(-1, 1, 2)
        if len(polygon) >= 3 and np.isfinite(polygon).all():
            moments = cv2.moments(polygon)
            if moments['m00'] > 1:
                candidate = np.array([moments['m10'], moments['m01']]) / moments['m00']
                if left <= candidate[0] <= right and top <= candidate[1] <= bottom:
                    center = candidate
    return center


def central_depth(pixels, points, box, min_points=5, contour=None):
    """Use dense registered *current-frame* samples near the target center.

    Require central spatial support, coverage and a dominant compact Z cluster.
    Do not fill holes, extrapolate depth below the sensor limit, or fit a pose.
    Inputs must already have passed the sensor's physical depth limits.
    """
    pixels, points = np.asarray(pixels), np.asarray(points)
    box = np.asarray(box, float)
    if (box.shape != (4,) or not np.isfinite(box).all()
            or min(box[2:] - box[:2]) < 3 or len(points) < min_points):
        return None
    center = target_center(box, contour)
    size = box[2:] - box[:2]
    # First discard everything outside the largest central window.
    keep = (np.isfinite(points).all(axis=1) & np.isfinite(pixels).all(axis=1)
            & (points[:, 2] > 0)
            & np.all(np.abs(pixels - center) <= size * .275, axis=1))
    p, q = pixels[keep], points[keep]
    if len(q) < min_points:
        return None
    if contour is not None:
        polygon = np.asarray(contour, np.float32).reshape(-1, 2)
        if len(polygon) < 3 or not np.isfinite(polygon).all():
            return None
        origin = np.floor(p.min(axis=0)).astype(int) - 1
        extent = np.ceil(p.max(axis=0)).astype(int) - origin + 2
        mask = np.zeros((extent[1], extent[0]), np.uint8)
        cv2.fillPoly(mask, [np.rint(polygon - origin).astype(np.int32)], 1)
        xy = np.rint(p - origin).astype(int)
        selected = mask[xy[:, 1], xy[:, 0]] != 0
        p, q = p[selected], q[selected]
    if len(q) < min_points:
        return None
    # A background point projected onto the same RGB pixel must not outvote
    # the front surface. Count unique pixels, not repeated projected samples.
    order = np.argsort(q[:, 2])
    _, unique = np.unique(np.rint(p[order]).astype(int), axis=0, return_index=True)
    selected = order[unique]
    p, q = p[selected], q[selected]
    # Narrower windows can rescue a target from unrelated bbox background.
    # Once a dense but ambiguous center is found, never choose its far mode.
    for scale in (.55, .35, .20):
        local = np.all(np.abs(p - center) <= size * scale / 2, axis=1)
        lp, lq = p[local], q[local]
        area = max(1., float(np.prod(size * scale)))
        if len(lq) < min_points or len(lq) / area < .20:
            continue
        order = np.argsort(lq[:, 2])
        z = lq[order, 2]
        gap = max(8., float(np.median(z)) * .015)
        clusters = np.split(order, np.flatnonzero(np.diff(z) > gap) + 1)
        cluster = max(clusters, key=len)
        if len(cluster) < min_points or len(cluster) < .70 * len(lq):
            continue
        cp, cq = lp[cluster], lq[cluster]
        # A ring of valid background around an invalid target is not a target
        # measurement: require observations within its inner center disk.
        radius = max(1.5, float(min(size)) * .12)
        if np.count_nonzero(np.linalg.norm(cp - center, axis=1) <= radius) < 3:
            continue
        depth = float(np.median(cq[:, 2]))
        mad = float(np.median(np.abs(cq[:, 2] - depth)))
        if (1.4826 * mad > max(4., depth * .02)
                or np.ptp(np.quantile(cq[:, 2], [.1, .9])) > max(15., depth * .05)):
            continue
        return dict(distance_m=depth / 1000, method='center-depth',
                    center_pixel=center, point_count=len(cq),
                    spread_mm=1.4826 * mad, coverage=len(cq) / area,
                    tilt_deg=None, heading_deg=None, direction=None, oriented_box=None)
    return None
