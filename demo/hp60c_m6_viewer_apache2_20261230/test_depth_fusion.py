#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Synthetic geometry check for HP60C RGB/depth fusion."""

import importlib.util
import math
import os
import struct
from types import SimpleNamespace

import numpy as np


os.environ["PYTHONNOUSERSITE"] = "1"
MODULE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hp60c_live_view.py")
SPEC = importlib.util.spec_from_file_location("hp60c_live_view", MODULE_PATH)
VIEWER = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(VIEWER)


def main():
    values = [500, 500, 320, 240, 500, 500, 320, 240]
    values += [1, 0, 0, 0, 1, 0, 0, 0, 1]
    values += [0, 0, 0]
    values += [0] * 10
    calibration = VIEWER.parse_calibration(struct.pack("<30f", *values))
    args = SimpleNamespace(
        extrinsics_direction="depth-to-rgb",
        fusion_sample_step=4,
        depth_min=200,
        depth_max=5000,
        fusion_min_points=60,
        fusion_distance_min_points=5,
        fusion_roi_scale=0.65,
        fusion_depth_band_mm=250.0,
        fusion_plane_error_mm=5.0,
        fusion_debug_overlay=True,
    )
    fusion = VIEWER.DepthFusion(calibration, args)

    expected_tilt = 20.0
    angle = math.radians(expected_tilt)
    normal = np.array([math.sin(angle), 0.0, -math.cos(angle)])
    yy, xx = np.mgrid[0:480, 0:640]
    rays = np.stack(
        ((xx - 320.0) / 500.0, (yy - 240.0) / 500.0, np.ones_like(xx)),
        axis=-1,
    )
    plane_offset = math.cos(angle) * 1000.0
    depth = -plane_offset / np.einsum("ijk,k->ij", rays, normal)
    pixels, points = fusion.registered_cloud(depth.astype(np.float32), (480, 640, 3))
    measurement = fusion.measure(pixels, points, (100, 80, 540, 400))

    assert measurement is not None
    assert abs(measurement["distance_m"] - 1.0) < 0.03, measurement
    assert abs(measurement["tilt_deg"] - expected_tilt) < 0.2, measurement
    assert measurement["point_count"] >= args.fusion_min_points

    image = np.zeros((480, 640, 3), dtype=np.uint8)
    result = {
        "detections": [(0, 100, 80, 540, 400, 0.9)],
        "inference_ms": 40.0,
        "fps": 20.0,
        "context": depth.astype(np.float32),
    }
    VIEWER.draw_fused_yolo(image, result, ["pcb"], fusion, args)
    assert np.count_nonzero(image) > 0
    # Small chips may support distance, but not a stable plane/tilt estimate.
    flat = np.full((480, 640), 1000.0, np.float32)
    small_pixels, small_points = fusion.registered_cloud(flat, image.shape)
    small = fusion.measure(small_pixels, small_points, (300, 220, 320, 240))
    assert small is not None and abs(small["distance_m"] - 1.0) < 1e-6
    assert small["tilt_deg"] is None and small["oriented_box"] is None
    # Optional RGB boundary must prevent outer bbox/background from entering
    # the plane; legacy callers without a boundary retain their behavior.
    boundary = np.array([[220,160],[420,160],[420,320],[220,320]], np.float32)
    bounded = fusion.measure(small_pixels, small_points, (100,80,540,400), contour=boundary)
    assert bounded is not None and bounded["plane_rms_mm"] < 1e-5
    assert bounded["point_count"] < measurement["point_count"]
    assert np.all(np.asarray(bounded["oriented_box"])[:,0] > 220)
    assert fusion.measure(small_pixels, small_points, (300, 220, 304, 224)) is None
    for invalid in (0.0, 150.0, 6000.0, float("nan")):
        bad = np.full_like(flat, invalid)
        bad_pixels, bad_points = fusion.registered_cloud(bad, image.shape)
        assert fusion.measure(bad_pixels, bad_points, (100, 80, 540, 400)) is None
    # A curved surface must not become a plane through an expanding error limit.
    curved = 900.0 + ((xx - 320.0) / 10.0) ** 2 + ((yy - 240.0) / 10.0) ** 2
    cp, cq = fusion.registered_cloud(curved.astype(np.float32), image.shape)
    curved_measure = fusion.measure(cp, cq, (200, 140, 440, 340))
    assert curved_measure is not None and curved_measure["tilt_deg"] is None
    # A one-dimensional set cannot determine a unique plane normal.
    line = np.column_stack((np.arange(100), np.zeros(100), np.full(100, 1000.0)))
    assert fusion._fit_plane(line, 5.0) is None
    pairer = VIEWER.SDKFramePairer()
    pairer.push(4)
    pairer.push(1, image)
    pairer.push(2, flat)
    paired = pairer.push(5)
    assert paired[0] is image and paired[1] is flat
    pairer.push(4)
    pairer.push(2, flat)  # No RGB in this callback: do not reuse the prior RGB.
    assert pairer.push(5) is None
    pairer.push(4)
    pairer.push(1, image)  # No depth: retain RGB-only detection.
    paired = pairer.push(5)
    assert paired[0] is image and paired[1] is None
    pairer.push(1, image)  # A legacy/unframed stream must not silently fuse.
    pairer.push(2, flat)
    assert pairer.push(5) is None
    # Projection < width can round up to width; overlay must remain in bounds.
    class BorderFusion:
        def registered_cloud(self, *_):
            return np.array([[639.9, 479.9]], np.float32), np.array([[0, 0, 1000]], np.float32)
    VIEWER.draw_fused_yolo(image, dict(result, detections=[]), ["pcb"], BorderFusion(), args)
    print("synthetic RGB/depth fusion: PASS")
    print("small targets, invalid depth, nonplanar surfaces, callback pairing, border overlay: PASS")


if __name__ == "__main__":
    main()
