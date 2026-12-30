# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Current-mask-assisted RGB metrology; EfficientTAM itself predicts no depth."""
import cv2
import numpy as np

from rgb_metrology import measurement_boundary


def estimate_tam_rgb(metrology, image, box, label, confidence, tracking):
    invalid = dict(valid=False, reason='mask unavailable', corners=None)
    if not tracking or tracking.get('mask') is None:
        return invalid
    if not tracking.get('fresh_detection', False):
        return dict(invalid, reason='current YOLO confirmation unavailable')
    if metrology is None:
        return dict(invalid, reason='RGB calibration unavailable')
    mask = np.asarray(tracking['mask'] != 0, np.uint8)
    if mask.shape != image.shape[:2] or np.count_nonzero(mask) < 16:
        return dict(invalid, reason='invalid current mask')
    _, reference = metrology.expected_size(label)
    if reference != 'body':
        return dict(invalid, reason='mask body reference required')
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return invalid
    contour = max(contours, key=cv2.contourArea)
    component = np.zeros_like(mask)
    cv2.drawContours(component, [contour], -1, 1, -1)
    if np.count_nonzero(mask & component)/max(1, np.count_nonzero(mask)) < .85:
        return dict(invalid, reason='fragmented current mask')
    # Reject partial chip masks and lead-tip masks as a source of body scale.
    # The image must still independently support the package body boundary.
    if label.startswith('chip'):
        body, reason = measurement_boundary(image, box, None, label, reference)
        if body is None:
            return dict(invalid, reason=reason)
        body_mask = np.zeros_like(mask)
        cv2.fillPoly(body_mask, [np.rint(body).astype(np.int32)], 1)
        if np.count_nonzero(mask & body_mask)/max(1,np.count_nonzero(body_mask)) < .95:
            return dict(invalid, reason='mask does not contain full body')
        contours, _ = cv2.findContours(mask & body_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contour = max(contours, key=cv2.contourArea)
    # mask_only forbids a failure from quietly borrowing the baseline PCB
    # texture / two-side result; image edge and pose checks remain mandatory.
    pose = metrology.estimate(image, box, None, label, confidence=confidence,
                             boundary=contour, mask_only=True)
    pose['source'] = 'EfficientTAM mask + RGB known dimensions'
    return pose


def masked_cloud(pixels, points, mask, shape):
    if pixels is None or points is None or mask is None:
        return None, None
    indices = np.rint(pixels).astype(int)
    inside = ((indices[:, 0] >= 0) & (indices[:, 0] < shape[1]) &
              (indices[:, 1] >= 0) & (indices[:, 1] < shape[0]))
    selected = np.flatnonzero(inside)
    selected = selected[np.asarray(mask)[indices[selected, 1], indices[selected, 0]] != 0]
    return pixels[selected], points[selected]
