# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Real PTY framing, missing-device recovery, calibrated geometry and stale targets."""
from concurrent.futures import Future
import copy
import json
import os
from pathlib import Path
import pty
import select
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
import cv2
import numpy as np

from m6_serial import SerialRPC, M6Link, ProtocolError, Rejected, parse_reply
from m6_geometry import pose_matrix, checked_transform, base_target, camera_observation
from m6_app import Application
from vision_telemetry import VisionTelemetry, atomic_json
from test_rgb_metrology import CONFIG, K
from rgb_metrology import RGBMetrology
import hp60c_live_view as viewer

HERE = Path(__file__).resolve().parent
FIXTURES = json.loads((HERE / 'robot/m6_v9_fixtures.json').read_text())['cases']
INFO = next(r['reply'] for r in FIXTURES if r['request'] == 'm6 info\r')
STATE = next(r['reply'] for r in FIXTURES if r['request'] == 'm6 state\r')
SOLUTION = next(r for r in FIXTURES if r['request'].startswith('m6 solutions '))


class PtyPeer:
    def __init__(self, bad_info=False):
        self.master, slave = pty.openpty(); self.path = os.ttyname(slave); os.close(slave)
        self.stop = threading.Event(); self.requests = []; self.bad_info = bad_info
        self.thread = threading.Thread(target=self.run, daemon=True); self.thread.start()

    def run(self):
        buffer = b''
        while not self.stop.is_set():
            try:
                if not select.select([self.master], [], [], .05)[0]: continue
                data = os.read(self.master, 4096)
            except OSError:
                self.stop.wait(.02); continue
            buffer += data
            while b'\r' in buffer:
                line, _, buffer = buffer.partition(b'\r'); line = line.decode(); self.requests.append(line)
                op = line.split()[1]
                if op == 'info': reply = dict(INFO, api=8 if self.bad_info else 9)
                elif op == 'state': reply = STATE
                elif op == 'tool-info': reply = dict(ok=True, source='can_readonly', tool=STATE['tool'], tool_um=0)
                elif op == 'solutions': reply = SOLUTION['reply']
                else: reply = dict(ok=False, error='unsupported')
                payload = (json.dumps(reply) + '\r\n').encode()
                # Exercise split packets and leading blank lines.
                for chunk in (b'\r\n', payload[:7], payload[7:]):
                    try: os.write(self.master, chunk)
                    except OSError: break

    def close(self):
        self.stop.set(); self.thread.join(1); os.close(self.master)


class M6Tests(unittest.TestCase):
    def test_inline_uses_range_max_but_side_panel_keeps_range(self):
        args = viewer.parse_args(['--rgb-distance-on-image', 'on'])
        pose = dict(valid=False, reason='boundary unclear', corners=None)
        box = dict(valid=True, distance_m=.1, distance_range_m=[.08, .13])
        obj = dict(label='chip1', confidence=.9, detection=(0, 200, 200, 240, 240, .9),
                   pose=pose, depth=None, rejected=False, rgb_box=box)
        lines = viewer.image_label_lines(['chip1 .90'], obj, args)
        self.assertIn('130 mm (max)', lines[-1])
        self.assertNotIn('80-', lines[-1])
        with patch.object(viewer.cv2, 'putText', wraps=cv2.putText) as render:
            viewer.rgb_display_frame(np.zeros((480, 640, 3), np.uint8), [obj], args)
        self.assertTrue(any('80-130 mm' in c.args[1] for c in render.call_args_list))

    def test_pose_convention_and_tool_offset_removed_once(self):
        state = dict(tcp=[100, 200, 380, 0, 0, 90], tool=dict(tcp=[0, 0, 80, 0, 0, 60]))
        handeye = pose_matrix([20, 0, 0, 0, 0, 90])
        target = base_target([10, 0, 100], state, dict(T_flange_camera_mm=handeye.tolist()))
        np.testing.assert_allclose(target['base_xyz_mm'], [112.320508, 218.660254, 400], atol=1e-5)
        np.testing.assert_allclose(target['pose_mm_deg'][3:], [0, 0, 90])
        self.assertFalse(target['actuation'])

    def test_unconfigured_invalid_matrix_and_rough_targets_are_rejected(self):
        with self.assertRaises(ValueError): checked_transform(None)
        bad = np.eye(4); bad[0, 0] = 2
        with self.assertRaises(ValueError): checked_transform(bad)
        with self.assertRaises(ValueError):
            base_target([0, 0, 300], STATE, dict(T_flange_camera_mm=np.eye(4).tolist()), quality='rough')
        result = base_target([0, 0, 300], STATE, dict(T_flange_camera_mm=np.eye(4).tolist()), quality='rough', allow_rough=True)
        self.assertEqual(result['quality'], 'rough')

    def test_chip_positions_keep_quality_and_do_not_include_boards(self):
        meter = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)
        obj = dict(label='chip1', confidence=.9, detection=(0, 312, 234, 328, 246, .9),
                   pose=dict(valid=False, reason='boundary unclear'), depth=dict(distance_m=.350))
        observation = camera_observation(obj, meter, (480, 640, 3))
        np.testing.assert_allclose(observation['camera_xyz_mm'], [0, 0, 350])
        self.assertEqual(observation['quality'], 'tof')
        obj['depth'] = None; obj['rgb_box'] = dict(distance_m=.1, distance_range_m=[.08, .15])
        self.assertEqual(camera_observation(obj, meter, (480, 640, 3))['quality'], 'rough')
        obj['label'] = 'board1'
        self.assertIsNone(camera_observation(obj, meter, (480, 640, 3)))

    def test_background_depth_and_low_confidence_are_not_robot_targets(self):
        meter = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)
        obj = dict(label='chip2', confidence=.9, detection=(0, 490, 240, 512, 264, .9),
                   pose=dict(valid=False, reason='boundary unclear'), depth=dict(distance_m=2.35))
        observation = camera_observation(obj, meter, (480, 640, 3))
        self.assertIsNone(observation['camera_xyz_mm'])
        self.assertIn('conflict', observation['reason'])
        obj['depth'] = None; obj['confidence'] = .4
        self.assertIsNone(camera_observation(obj, meter, (480, 640, 3))['camera_xyz_mm'])

    def test_actual_serial_pty_requests_are_ascii_cr_and_responses_fragmented_json(self):
        peer = PtyPeer()
        rpc = SerialRPC(peer.path, test_pty=True)
        try:
            self.assertEqual(rpc.request('info')['api'], 9)
            self.assertEqual(rpc.request('state')['tcp'], STATE['tcp'])
            pose = [float(v) for v in SOLUTION['request'].split()[2:]]
            self.assertFalse(rpc.request('solutions', pose)['actuation'])
            self.assertTrue(all(r.startswith('m6 ') and ',' not in r for r in peer.requests))
            with self.assertRaises(ValueError): rpc.request('movep', pose)
            with self.assertRaises(Rejected): rpc.request('plan-line', pose)
        finally:
            rpc.close(); peer.close()

    def test_invalid_protocol_duplicate_fields_and_wrong_identity(self):
        for reply in (b'{"ok":true,"ok":false}', b'{"ok":true,"source":"loopback"}', b'{}',
                      b'{"ok":true,"source":"can_readonly","tcp":[NaN]}'):
            with self.assertRaises(ProtocolError): parse_reply(reply)
        peer = PtyPeer(bad_info=True); rpc = SerialRPC(peer.path, test_pty=True)
        try:
            with self.assertRaises(ProtocolError): rpc.request('info')
        finally: rpc.close(); peer.close()

    def test_missing_serial_waits_then_connects_and_previews_same_protocol(self):
        ports = []; peer = PtyPeer()
        link = M6Link(dict(poll_seconds=.05), port_finder=lambda *_: list(ports),
                      rpc_factory=lambda p: SerialRPC(p, test_pty=True)).start()
        try:
            time.sleep(.05); self.assertTrue(link.thread.is_alive()); self.assertFalse(link.snapshot()['connected'])
            with self.assertRaises(ConnectionError): link.preview('solutions', [0]*6)
            ports.append(peer.path); deadline = time.monotonic() + 3
            while not link.snapshot()['connected'] and time.monotonic() < deadline: time.sleep(.02)
            self.assertTrue(link.snapshot()['connected'])
            pose = [float(v) for v in SOLUTION['request'].split()[2:]]
            self.assertFalse(link.preview('solutions', pose).result(2)['actuation'])
        finally: link.close(); peer.close()

    def test_headless_chip_telemetry_and_missing_camera_keep_application_alive(self):
        directory = HERE / '.work/test_m6'; directory.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=directory) as temp:
            config = json.loads((HERE / 'config/m6_app.json').read_text())
            factory = Mock(side_effect=AssertionError('no camera must not start capture'))
            app = Application(config, temp, vision_factory=factory, camera_probe=lambda: False)
            app.tick(); app.tick()
            snapshot = app.snapshot()
            self.assertFalse(snapshot['camera_present']); self.assertFalse(snapshot['calibration']['configured'])
            self.assertEqual(snapshot['vision']['chips'], []); factory.assert_not_called()
            publisher = VisionTelemetry(Path(temp) / 'vision')
            image = np.zeros((480, 640, 3), np.uint8)
            publisher.image('HP60C RGB', image)
            self.assertTrue((Path(temp) / 'vision/rgb.jpg').is_file())
            publisher.observations(dict(source=image, sequence=1, captured_at=time.monotonic()), [], None)
            self.assertIn('session', json.loads((Path(temp) / 'vision/vision.json').read_text()))

    def test_telemetry_rgb_preference_keeps_independent_tof_value(self):
        directory = HERE / '.work/test_m6'; directory.mkdir(parents=True, exist_ok=True)
        meter = RGBMetrology(CONFIG, K, np.zeros(5), reference_dir=None)
        image = np.zeros((480, 640, 3), np.uint8)
        obj = dict(label='chip1', confidence=.9, detection=(0, 312, 234, 328, 246, .9),
            pose=dict(valid=True, distance_m=.340, tvec=np.array([0., 0., 340.]), tilt_reliable=True),
            depth=dict(distance_m=.350))
        with tempfile.TemporaryDirectory(dir=directory) as temp:
            for source, expected in [('rgb', 340.), ('tof', 350.)]:
                publisher = VisionTelemetry(Path(temp)/source, position_source=source)
                publisher.observations(dict(source=image, sequence=1, captured_at=time.monotonic()), [obj], meter)
                chip = json.loads((Path(temp)/source/'vision.json').read_text())['chips'][0]
                self.assertAlmostEqual(chip['camera_xyz_mm'][2], expected)
                self.assertEqual(chip['rgb_distance_mm'], 340.)
                self.assertEqual(chip['tof_distance_mm'], 350.)

    def test_camera_target_requires_calibration_and_rejects_old_session_or_reconnection(self):
        directory = HERE / '.work/test_m6'; directory.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=directory) as temp:
            config = json.loads((HERE / 'config/m6_app.json').read_text())
            config['calibration']['T_flange_camera_mm'] = np.eye(4).tolist()
            app = Application(config, temp, camera_probe=lambda: True)
            robot = dict(connected=True, state=copy.deepcopy(STATE), state_at=time.monotonic(), generation=2)
            robot['state']['velocity_rad_s'] = [0]*6
            app.link.snapshot = lambda: copy.deepcopy(robot)
            future = Future(); future.set_result(SOLUTION['reply']); app.link.preview = Mock(return_value=future)
            chip = dict(id=0, label='chip1', camera_xyz_mm=[0, 0, 100], quality='tof')
            atomic_json(Path(temp) / 'vision/vision.json', dict(session='s1', sequence=5,
                captured_at_monotonic=time.monotonic(), chips=[chip]))
            app.snapshot()
            request = dict(operation='solutions', chip_id=0, sequence=5, vision_session='s1', robot_generation=2)
            self.assertFalse(app.command(request)['reply']['actuation'])
            with self.assertRaises(ValueError): app.command(dict(request, vision_session='old'))
            with self.assertRaises(ValueError): app.command(dict(request, robot_generation=1))
            config['calibration']['T_flange_camera_mm'] = None
            with self.assertRaises(ValueError): app.command(request)


if __name__ == '__main__':
    unittest.main()
