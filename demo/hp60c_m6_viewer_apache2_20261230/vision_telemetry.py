# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Atomic, bounded-rate headless preview and chip observations for the M6 app."""
import json
import os
from pathlib import Path
import time
import uuid
import cv2
from m6_geometry import camera_observation


def atomic_json(path, value):
    path = Path(path); path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.new')
    temporary.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n')
    os.replace(temporary, path)


class VisionTelemetry:
    def __init__(self, directory, max_fps=12., position_source='tof_then_rgb'):
        self.directory = Path(directory); self.directory.mkdir(parents=True, exist_ok=True)
        self.interval = 1 / max_fps; self.last = {}
        self.session = uuid.uuid4().hex
        self.position_source = position_source
        self.frame_counts = {'HP60C RGB': 0, 'HP60C Depth': 0}

    def image(self, name, image):
        now = time.monotonic()
        if now - self.last.get(name, -1e9) < self.interval:
            return
        ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 82])
        if ok:
            target = self.directory / ('rgb.jpg' if name == 'HP60C RGB' else 'depth.jpg')
            temporary = target.with_name(target.name + '.new')
            temporary.write_bytes(encoded.tobytes()); os.replace(temporary, target)
            self.last[name] = now
            self.frame_counts[name] += 1

    def observations(self, result, objects, metrology):
        chips = []
        for obj in objects or []:
            point = camera_observation(obj, metrology, result['source'].shape)
            if point is not None:
                rgb = camera_observation(dict(obj, depth=None), metrology, result['source'].shape)
                point['rgb_camera_xyz_mm'] = rgb['camera_xyz_mm']
                point['position_source'] = 'ToF' if point['quality'] == 'tof' else 'RGB'
                conflict = 'conflict' in (point.get('reason') or '')
                if (self.position_source == 'rgb' and rgb['camera_xyz_mm'] is not None and not conflict):
                    point['camera_xyz_mm'] = rgb['camera_xyz_mm']
                    point['quality'] = rgb['quality']
                    point['reason'] = rgb['reason']
                    point['position_source'] = 'RGB'
                elif (self.position_source == 'tof' and point['quality'] != 'tof'
                      and rgb['camera_xyz_mm'] is not None and not conflict):
                    point['camera_xyz_mm'] = None
                    point['quality'] = 'unavailable'
                    point['reason'] = 'valid ToF required by configuration'
                    point['position_source'] = 'ToF'
                point['id'] = len(chips); chips.append(point)
        atomic_json(self.directory / 'vision.json', dict(session=self.session, sequence=result['sequence'],
            captured_at_monotonic=result.get('captured_at'), published_at_monotonic=time.monotonic(),
            wall_time=time.time(), chips=chips, classes=['chip1', 'chip2'],
            inference_ms=result.get('inference_ms'), inference_fps=result.get('fps'),
            geometry_ms=result.get('geometry_ms'), preview_frames=self.frame_counts['HP60C RGB'],
            depth_frames=self.frame_counts['HP60C Depth'], preview_only=bool(result.get('preview_only'))))
