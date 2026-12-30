# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Estimate visible RGB object boundaries inside detector boxes.

These are image-derived contours, not semantic segmentation masks. Uncertain
regions return None instead of falling back to a detector rectangle.
"""
import cv2
import numpy as np


def estimate_outline(image, box, method="auto", max_size=256, object_label=None, *, allow_auto_grabcut=True):
    height, width = image.shape[:2]
    left, top, right, bottom = np.rint(box).astype(int)
    left, top = max(0, left), max(0, top)
    right, bottom = min(width, right), min(height, bottom)
    if right-left < 8 or bottom-top < 8:
        return None
    pad = max(4, int(max(right-left, bottom-top)*.08))
    x0, y0 = max(0, left-pad), max(0, top-pad)
    x1, y1 = min(width, right+pad), min(height, bottom+pad)
    crop = image[y0:y1, x0:x1]
    scale = min(1.0, max_size / max(crop.shape[:2]))
    if scale < 1:
        crop = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    sx, sy = crop.shape[1]/(x1-x0), crop.shape[0]/(y1-y0)
    target = np.array([(left-x0)*sx, (top-y0)*sy,
                       (right-x0)*sx, (bottom-y0)*sy], dtype=float)
    target_area = (target[2]-target[0])*(target[3]-target[1])
    if min(target[2]-target[0], target[3]-target[1]) < 6:
        return None
    blurred = cv2.GaussianBlur(crop, (3, 3), 0)
    edges = cv2.Canny(blurred, 45, 110)
    distance = cv2.distanceTransform(255-edges, cv2.DIST_L2, 3)
    kernel = np.ones((3, 3), np.uint8)

    def choose(mask, source, convex=False):
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            if convex:
                # Current board classes are rectangular PCBs. Fill notches
                # caused by glare/white traces; do not apply this to chips.
                contour = cv2.convexHull(contour)
            area = cv2.contourArea(contour)
            if area < max(16, target_area*.12) or area > target_area*1.25:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            intersection = max(0, min(x+w, target[2])-max(x, target[0])) * max(0, min(y+h, target[3])-max(y, target[1]))
            box_iou = intersection/max(1, w*h+target_area-intersection)
            if box_iou < .5:
                continue
            center = tuple(((target[:2]+target[2:])*.5).tolist())
            if cv2.pointPolygonTest(contour, center, True) < -min(w, h)*.12:
                continue
            # Sample the full perimeter, including long straight segments.
            filled = np.zeros(crop.shape[:2], np.uint8)
            cv2.drawContours(filled, [contour], -1, 255, 1)
            support = float(np.mean(distance[filled != 0] <= 2.0))
            if support < .5:
                continue
            score = .65*box_iou + .35*support
            if best is None or score > best[0]:
                best = (score, contour, source, support)
        return best

    candidate = None
    # The current model's board1/board2 classes are specifically blue/green
    # PCBs. Color separates touching boards that a closed edge map can merge.
    if method == "auto" and object_label in ("board1", "board2"):
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        low, high = ((90, 40, 20), (140, 255, 255)) if object_label == "board1" else ((32, 35, 20), (89, 255, 255))
        colored = cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
        colored = cv2.morphologyEx(colored, cv2.MORPH_CLOSE, kernel)
        candidate = choose(colored, "pcb-color-hull", convex=True)
        if candidate is not None and candidate[0] >= .65:
            return _map_contour(candidate, sx, sy, x0, y0, width, height)
    if method in ("auto", "edges"):
        closed = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, kernel)
        edge_candidate = choose(closed, "edges")
        if edge_candidate is not None and (candidate is None or edge_candidate[0] > candidate[0]):
            candidate = edge_candidate
    if method == "grabcut" or (allow_auto_grabcut and method == "auto" and (candidate is None or candidate[0] < .78)):
        # Background is learned from the margin outside the YOLO box.
        mask = np.zeros(crop.shape[:2], np.uint8)
        l, t = np.floor(target[:2]).astype(int)
        r, b = np.ceil(target[2:]).astype(int)
        mask[t:b, l:r] = cv2.GC_PR_FGD
        if np.count_nonzero(mask == cv2.GC_BGD) >= 20:
            try:
                cv2.grabCut(crop, mask, None, np.zeros((1, 65), np.float64),
                            np.zeros((1, 65), np.float64), 2, cv2.GC_INIT_WITH_MASK)
                foreground = ((mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD)).astype(np.uint8)*255
                segmented = choose(cv2.morphologyEx(foreground, cv2.MORPH_CLOSE, kernel), "grabcut")
                if segmented is not None and (candidate is None or segmented[0] > candidate[0]):
                    candidate = segmented
            except cv2.error:
                pass
    if candidate is None:
        return None
    return _map_contour(candidate, sx, sy, x0, y0, width, height)


def _map_contour(candidate, sx, sy, x0, y0, width, height):
    quality, contour, source, support = candidate
    contour = cv2.approxPolyDP(contour, max(.6, cv2.arcLength(contour, True)*.002), True)
    if len(contour) < 3:
        return None
    contour = contour.astype(np.float64)
    contour[:, 0, 0] = contour[:, 0, 0]/sx+x0
    contour[:, 0, 1] = contour[:, 0, 1]/sy+y0
    contour = np.rint(contour).astype(np.int32)
    contour[:, 0, 0] = np.clip(contour[:, 0, 0], 0, width-1)
    contour[:, 0, 1] = np.clip(contour[:, 0, 1], 0, height-1)
    return dict(contour=contour, method=source, quality=quality, edge_support=support)
