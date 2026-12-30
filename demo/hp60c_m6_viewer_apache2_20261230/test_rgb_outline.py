#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Geometric regression checks for image-derived contours."""
import cv2
import numpy as np

from rgb_outline import estimate_outline


def mask(shape, contour):
    result = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(result, [contour], 1)
    return result


def main():
    image = np.full((300, 400, 3), 240, np.uint8)
    corners = cv2.boxPoints(((205, 145), (160, 90), 27)).astype(np.int32)
    cv2.fillConvexPoly(image, corners, (140, 70, 20))
    for x in range(155, 255, 15):
        cv2.line(image, (x, 120), (x+20, 160), (170, 200, 180), 2)
    x, y, w, h = cv2.boundingRect(corners)
    for method in ("auto", "edges", "grabcut"):
        outline = estimate_outline(image, (x-3, y-3, x+w+3, y+h+3), method,
                                   object_label="board1")
        assert outline is not None, method
        actual, expected = mask(image.shape, outline["contour"]), mask(image.shape, corners)
        iou = np.count_nonzero(actual & expected) / np.count_nonzero(actual | expected)
        assert iou > .85, (method, iou)
    # Uniform regions and undersized detections must not fabricate rectangles.
    assert estimate_outline(np.full_like(image, 240), (100, 80, 300, 220)) is None
    assert estimate_outline(image, (200, 140, 204, 144)) is None
    # Visible edge objects remain in bounds, including boxes extending outside.
    cv2.rectangle(image, (0, 200), (75, 285), (20, 20, 20), -1)
    outline = estimate_outline(image, (-10, 195, 80, 310))
    assert outline is not None
    assert np.min(outline["contour"]) >= 0
    assert np.max(outline["contour"][:, 0, 0]) < image.shape[1]
    assert np.max(outline["contour"][:, 0, 1]) < image.shape[0]
    print("RGB outlines: rotated target, color prior, blank rejection, tiny target, border clipping PASS")


if __name__ == "__main__":
    main()
