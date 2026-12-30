# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Optimization equivalence and owned-process discovery without reading all /proc."""
import os
from pathlib import Path
import subprocess
import sys
import unittest
import cv2
import numpy as np

import hp60c_live_view as viewer
from m6_app import process_tree


def reference_color(depth, minimum, maximum):
    valid = (depth >= minimum) & (depth <= maximum)
    scaled = np.zeros(depth.shape, np.uint8)
    scaled[valid] = np.clip((depth[valid].astype(np.float32) - minimum)*255.0/(maximum-minimum), 0, 255).astype(np.uint8)
    result = cv2.applyColorMap(255-scaled, cv2.COLORMAP_TURBO); result[~valid] = 0
    return result


class PreviewTests(unittest.TestCase):
    def test_uint16_color_lookup_is_exact_for_entire_sensor_value_domain(self):
        values = np.arange(65536, dtype=np.uint16).reshape(256, 256)
        for limits in ((200, 4000), (0, 65535), (200.5, 1234.5)):
            np.testing.assert_array_equal(viewer.colorize_depth_array(values, *limits), reference_color(values, *limits))

    def test_float_depth_invalid_and_fractional_values_preserve_existing_colors(self):
        values = np.array([[0, 199.9, 200.1, 2100.4, 4000, 5000, np.nan, np.inf]], np.float32)
        np.testing.assert_array_equal(viewer.colorize_depth_array(values, 200, 4000), reference_color(values, 200, 4000))

    def test_sdk_uint16_payload_keeps_exact_depth_and_owns_immutable_buffer(self):
        data = np.array([[0, 200], [1234, 65535]], dtype='<u2')
        depth = viewer.depth_to_array(data.tobytes(), 2, 2)
        self.assertEqual(depth.dtype, np.uint16)
        np.testing.assert_array_equal(depth, data)
        self.assertFalse(depth.flags.writeable)

    def test_process_tree_only_returns_actual_owned_descendants(self):
        child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(5)'])
        try:
            descendants = process_tree(os.getpid())
            self.assertIn(child.pid, descendants)
            self.assertNotIn(os.getpid(), descendants)
            self.assertNotIn(1, descendants)
        finally:
            child.terminate(); child.wait(timeout=2)


if __name__ == '__main__':
    unittest.main()
