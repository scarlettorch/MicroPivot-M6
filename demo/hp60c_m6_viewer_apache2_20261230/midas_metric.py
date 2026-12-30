# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Per-frame metric alignment of MiDaS inverse depth. No cached metric scale."""
import cv2
import numpy as np


def stable_hardware_depth(depth):
    """Exclude the HP60C blind zone, holes and local depth discontinuities."""
    z = np.asarray(depth, np.float32)
    valid = np.isfinite(z) & (z >= 200) & (z <= 4000)
    clean = np.where(valid, z, 0).astype(np.float32)
    kernel = np.ones((5, 5), np.uint8)
    inside = cv2.erode(valid.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT,
                       borderValue=0).astype(bool)
    low = cv2.erode(clean, kernel)
    high = cv2.dilate(clean, kernel)
    inside &= high - low <= np.maximum(8., .04 * clean)
    return np.where(inside, clean, 0).astype(np.float32)


def invalid(reason, **details):
    return dict(valid=False, reason=reason, **details)


def align_inverse_depth(relative, pixels, points, max_error=.10):
    """Robustly fit 1/Z=a*d+b using independent spatial train/holdout cells.

    All inputs must belong to ONE paired RGB/depth frame. Returned Z is RGB
    camera optical-axis depth in meters, not range from the enclosure.
    """
    relative = np.asarray(relative, np.float32)
    if relative.ndim != 2 or not np.isfinite(relative).all():
        return invalid('invalid relative depth')
    if pixels is None or points is None or len(points) < 96:
        return invalid('insufficient IR anchors')
    p = np.asarray(pixels, np.float32)
    z = np.asarray(points, np.float64)[:, 2] / 1000.
    h, w = relative.shape
    good = (np.isfinite(p).all(1) & np.isfinite(z) & (z > .02) &
            (p[:, 0] >= 2) & (p[:, 0] < w-2) & (p[:, 1] >= 2) & (p[:, 1] < h-2))
    p, z = p[good], z[good]
    if len(z) < 96:
        return invalid('insufficient IR anchors')
    # Nearest RGB pixel z-buffer: avoid treating multiple projected samples
    # as independent anchors, and prefer the visible surface on collisions.
    ij = np.rint(p).astype(int)
    order = np.argsort(z)
    _, first = np.unique((ij[:, 1]*w+ij[:, 0])[order], return_index=True)
    selected = order[first]
    p, z = p[selected], z[selected]
    d = cv2.remap(relative, p[:, 0].reshape(-1, 1), p[:, 1].reshape(-1, 1),
                  cv2.INTER_LINEAR).ravel().astype(np.float64)
    # Each 16x16 cell contributes one median pair. Dense areas cannot dominate.
    cell_x, cell_y = (p[:, 0]//16).astype(int), (p[:, 1]//16).astype(int)
    keys = cell_y * ((w+15)//16) + cell_x
    rows = []
    for key in np.unique(keys):
        mask = keys == key
        if mask.sum() < 3:
            continue
        zz, dd = z[mask], d[mask]
        if np.ptp(np.quantile(zz, [.1, .9])) > .08 * np.median(zz):
            continue
        rows.append((np.median(dd), np.median(zz), cell_x[mask][0], cell_y[mask][0]))
    if len(rows) < 32:
        return invalid('insufficient IR anchor cells', cells=len(rows))
    rows = np.asarray(rows)
    d, z = rows[:, 0], rows[:, 1]
    lo, hi = np.quantile(z, [.05, .95])
    if hi/lo < 1.15 or len(np.unique(np.floor(np.log(z)/np.log(1.08)))) < 3:
        return invalid('IR anchors need different depths', cells=len(rows))
    center, scale = np.median(d), np.std(d)
    if scale < max(1e-6, abs(center)*1e-5):
        return invalid('relative depth has no variation')
    x, y = (d-center)/scale, 1./z
    holdout = ((rows[:, 2].astype(int) + 2*rows[:, 3].astype(int)) % 5) == 0
    train = ~holdout
    if train.sum() < 24 or holdout.sum() < 6:
        return invalid('insufficient independent holdout cells')
    # Deterministic two-point RANSAC in inverse depth, then robust refit.
    rng = np.random.default_rng(173)
    indices = np.flatnonzero(train)
    best = np.zeros(len(x), bool)
    for _ in range(256):
        i, j = rng.choice(indices, 2, replace=False)
        if abs(x[i]-x[j]) < .1:
            continue
        a = (y[i]-y[j])/(x[i]-x[j]); b = y[i]-a*x[i]
        if a <= 0:
            continue
        keep = train & (np.abs(a*x+b-y)/y < max_error)
        if keep.sum() > best.sum():
            best = keep
    if best.sum() < max(24, int(train.sum()*.70)):
        return invalid('IR/MiDaS disagreement')
    design = np.column_stack((x, np.ones_like(x)))
    for _ in range(3):
        # Relative inverse-depth error weighting, not YOLO confidence.
        coef = np.linalg.lstsq(design[best]/y[best, None], np.ones(best.sum()), rcond=None)[0]
        prediction = design @ coef
        best = train & (np.abs(prediction-y)/y < max_error)
        if best.sum() < max(24, int(train.sum()*.70)):
            return invalid('IR/MiDaS unstable fit')
    if coef[0] <= 0:
        return invalid('inverse depth direction mismatch')
    prediction = design @ coef
    error = np.abs(1./np.maximum(prediction, 1e-12)-z)/z
    held = error[holdout]
    p75 = float(np.quantile(held, .75))
    if p75 > max_error or np.mean(held <= max_error) < .70:
        return invalid('IR holdout error too large', holdout_p75=p75)
    inliers = best | (holdout & (error <= max_error))
    lo, hi = np.quantile(z[inliers], [.05, .95])
    if hi/lo < 1.15 or len(np.unique(np.floor(np.log(z[inliers])/np.log(1.08)))) < 3:
        return invalid('accepted anchors need different depths')
    # Convert coefficients back to the raw model output coordinate system.
    a = float(coef[0]/scale); b = float(coef[1]-coef[0]*center/scale)
    return dict(valid=True, reason='current-frame IR aligned', a=a, b=b,
                anchor_min_m=float(lo), anchor_max_m=float(hi),
                anchor_cells=int(inliers.sum()), holdout_p75=p75)


def object_distance(relative, alignment, box, contour=None, mask=None, extrapolation=2.):
    """Auxiliary ROI depth; never claims body pose, size validation or precision."""
    if not alignment.get('valid'):
        return invalid(alignment['reason'])
    h, w = relative.shape
    left, top, right, bottom = np.asarray(box, float)
    if right-left < 8 or bottom-top < 8:
        return invalid('target too small for MiDaS')
    roi = np.zeros((h, w), np.uint8)
    if contour is not None:
        cv2.fillPoly(roi, [np.rint(contour).astype(np.int32).reshape(-1, 2)], 1)
    else:
        cx, cy = (left+right)/2, (top+bottom)/2
        dx, dy = (right-left)*.25, (bottom-top)*.25
        x0, x1 = max(0, int(cx-dx)), min(w, int(cx+dx))
        y0, y1 = max(0, int(cy-dy)), min(h, int(cy+dy))
        roi[y0:y1, x0:x1] = 1
    # A contour supplied by a detector/segmenter must remain inside its box.
    boxmask = np.zeros_like(roi)
    boxmask[max(0,int(top)):min(h,int(bottom)), max(0,int(left)):min(w,int(right))] = 1
    roi &= boxmask
    if mask is not None:
        roi &= np.asarray(mask != 0, np.uint8)
    roi = cv2.erode(roi, np.ones((3, 3), np.uint8))
    inv = alignment['a'] * relative[roi != 0] + alignment['b']
    if len(inv) < 9 or not np.isfinite(inv).all() or np.any(inv <= 0):
        return invalid('invalid target inverse depth')
    z = 1./inv
    value = float(np.median(z))
    if np.ptp(np.quantile(z, [.1, .9]))/value > .35:
        return invalid('mixed target/background depth')
    low, high = alignment['anchor_min_m'], alignment['anchor_max_m']
    if value < max(.04, low/extrapolation) or value > min(4., high*extrapolation):
        return invalid('target beyond calibration support')
    return dict(valid=True, distance_m=value, extrapolated=bool(value < low or value > high),
                holdout_p75=alignment['holdout_p75'], anchor_cells=alignment['anchor_cells'],
                reason='IR calibrated MiDaS auxiliary; not accuracy verified')


def distance_text(measurement):
    if not measurement or not measurement.get('valid'):
        return 'MiDaS: -- (' + (measurement or {}).get('reason', 'waiting') + ')'
    suffix = 'extrap AUX' if measurement['extrapolated'] else 'AUX'
    if measurement.get('geometry_conflict'):
        suffix += '/RGB conflict'
    if measurement.get('ir_conflict'):
        suffix += '/IR conflict'
    return f"MiDaS Z ~ {measurement['distance_m']*1000:.0f} mm [{suffix}]"
