#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Fixed-input old/new depth preview benchmark, verifying pixel equivalence."""
import argparse
import json
from pathlib import Path
import sys
import time
import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from hp60c_live_view import colorize_depth_array


def legacy(depth):
    depth = depth.astype(np.float32)
    valid = (depth >= 200) & (depth <= 4000)
    scaled = np.zeros(depth.shape, np.uint8)
    scaled[valid] = np.clip((depth[valid].astype(np.float32)-200)*255.0/3800, 0, 255).astype(np.uint8)
    result = cv2.applyColorMap(255-scaled, cv2.COLORMAP_TURBO); result[~valid] = 0
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('--output', type=Path, required=True)
    args = p.parse_args(); rng = np.random.default_rng(45); results = []
    for name, frame in [('mixed', rng.integers(0, 5000, (480, 640), dtype=np.uint16)),
                         ('invalid', np.zeros((480, 640), np.uint16))]:
        np.testing.assert_array_equal(legacy(frame), colorize_depth_array(frame, 200, 4000))
        timings = {}
        for label, func in [('before', legacy), ('after', lambda d:colorize_depth_array(d, 200, 4000))]:
            for _ in range(3): func(frame)
            samples = []
            for _ in range(40):
                start = time.perf_counter(); func(frame); samples.append((time.perf_counter()-start)*1000)
            timings[label] = dict(median_ms=float(np.median(samples)), p95_ms=float(np.quantile(samples, .95)))
        results.append(dict(scene=name, timings=timings, pixel_equivalent=True))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(dict(component='depth preview only; not full inference FPS', results=results), indent=2)+'\n')
    print(json.dumps(results, indent=2))


if __name__ == '__main__': main()
