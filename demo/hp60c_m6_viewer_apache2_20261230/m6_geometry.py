# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Camera-to-flange hand-eye geometry and base-frame TCP preview targets, mm/deg."""
import math
import numpy as np
import cv2
from center_distance import target_center
from rgb_distance_fallbacks import box_distance


def pose_matrix(pose):
    p = np.asarray(pose, float)
    if p.shape != (6,) or not np.isfinite(p).all():
        raise ValueError('pose must contain six finite mm/degree values')
    rx, ry, rz = np.radians(p[3:])
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    rxm = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    rym = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rzm = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    out = np.eye(4); out[:3, :3] = rzm @ rym @ rxm; out[:3, 3] = p[:3]
    return out


def checked_transform(value):
    if value is None:
        raise ValueError('hand-eye calibration pending: T_flange_camera_mm is not configured')
    t = np.asarray(value, float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-4)
            or abs(np.linalg.det(t[:3, :3]) - 1) > 1e-4):
        raise ValueError('hand-eye matrix must be a rigid 4x4 transform; translations in mm')
    return t


def base_target(camera_xyz_mm, robot_state, calibration, *, allow_rough=False, quality='tof'):
    """Return target TCP, retaining current tool orientation until explicitly configured.

    The camera is mounted on the flange, not on the active TCP. Remove the
    configured tool offset once before applying the calibrated camera offset.
    """
    point = np.asarray(camera_xyz_mm, float)
    if point.shape != (3,) or not np.isfinite(point).all() or point[2] <= 0:
        raise ValueError('no valid positive-Z camera point')
    if quality not in ('tof', 'rgb_pose', 'rgb_tracked', 'rgb_approx', 'rough', 'pcb_assumed'):
        raise ValueError('target measurement quality unavailable')
    if quality in ('rough', 'rgb_approx', 'pcb_assumed') and not allow_rough:
        raise ValueError('conditional/rough target requires explicit preview permission')
    if calibration.get('mode', 'eye_in_hand') != 'eye_in_hand':
        raise ValueError('this installation requires eye_in_hand calibration')
    handeye = checked_transform(calibration.get('T_flange_camera_mm'))
    state = robot_state
    tcp = np.asarray(state['tcp'], float)
    tool = pose_matrix(state['tool']['tcp'])
    base_flange = pose_matrix(tcp) @ np.linalg.inv(tool)
    base_camera = base_flange @ handeye
    xyz = (base_camera @ np.r_[point, 1.])[:3]
    offset = np.asarray(calibration.get('target_offset_base_mm', [0, 0, 0]), float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('target_offset_base_mm must contain three finite values')
    orientation = calibration.get('target_rpy_deg')
    rpy = tcp[3:] if orientation is None else np.asarray(orientation, float)
    if np.asarray(rpy).shape != (3,) or not np.isfinite(rpy).all():
        raise ValueError('target_rpy_deg must be null or three finite values')
    pose = np.r_[xyz + offset, rpy]
    if np.any(np.abs(pose[:3]) > 10000) or np.any(np.abs(pose[3:]) > 360):
        raise ValueError('target exceeds M6 v9 input range')
    return dict(pose_mm_deg=pose.tolist(), base_xyz_mm=xyz.tolist(), quality=quality,
                orientation_source='current TCP' if orientation is None else 'configured absolute RPY',
                frame='robot_base', reference='active tool TCP', actuation=False)


def camera_observation(obj, metrology, shape):
    """Serialize chip center position, independently retaining measurement quality."""
    if obj['label'] not in ('chip1', 'chip2') or obj.get('rejected'):
        return None
    tracking = obj.get('tracking')
    if tracking is not None and not tracking.get('fresh_detection', True):
        return None
    pose = obj['pose']; box = obj['detection'][1:5]
    out = dict(label=obj['label'], confidence=float(obj['confidence']), bbox=list(map(float, box)),
               camera_xyz_mm=None, quality='unavailable', reason=pose.get('reason'),
               rgb_distance_mm=None, rgb_distance_range_mm=None, rgb_method=None,
               tof_distance_mm=obj['depth']['distance_m']*1000 if obj.get('depth') is not None else None)
    support = obj.get('center_support'); temporal = obj.get('rgb_temporal'); box_rough = obj.get('rgb_box')
    if pose.get('valid'):
        out.update(rgb_distance_mm=pose['distance_m']*1000, rgb_method=pose.get('method', 'RGB geometry'))
    elif support is not None and support.get('source') == 'RGB':
        out.update(rgb_distance_mm=support['distance_m']*1000, rgb_method='PCB mounted assumed')
        if support.get('distance_range_m') is not None:
            out['rgb_distance_range_mm'] = [v*1000 for v in support['distance_range_m']]
    elif temporal is not None and temporal.get('valid'):
        out.update(rgb_distance_mm=temporal['distance_m']*1000, rgb_method='RGB tracking')
    elif pose.get('distance_candidates_m') is not None:
        out.update(rgb_distance_range_mm=[v*1000 for v in pose['distance_candidates_m']], rgb_method='ambiguous geometry')
    elif pose.get('rough_distance_m') is not None or pose.get('width_distance_m') is not None:
        out.update(rgb_distance_mm=pose.get('rough_distance_m',pose.get('width_distance_m'))*1000, rgb_method='rough / flat assumed')
    elif box_rough is not None:
        out.update(rgb_distance_mm=box_rough['distance_m']*1000,
                   rgb_distance_range_mm=[v*1000 for v in box_rough['distance_range_m']],rgb_method='BOX ROUGH / flat')
    if metrology is None:
        out['reason'] = 'RGB calibration unavailable'; return out
    height, width = shape[:2]
    if obj['confidence'] < .70:
        out['reason'] = 'detection confidence below target threshold'; return out
    if min(box[:2]) < 3 or box[2] >= width - 3 or box[3] >= height - 3:
        out['reason'] = 'chip clipped; center position uncertain'; return out
    size_check = obj.get('size_check', {})
    if size_check.get('trusted') and size_check.get('status') == 'mismatch':
        out['reason'] = 'known dimensions conflict with depth'; return out
    pixel = target_center(box, pose.get('measurement_contour'))
    ray = np.r_[cv2.undistortPoints(pixel.reshape(1, 1, 2), metrology.camera_matrix(shape),
                                   metrology.distortion).ravel(), 1.]
    depth = obj.get('depth'); support = obj.get('center_support'); temporal = obj.get('rgb_temporal')
    point = None
    if depth is not None:
        z = depth['distance_m'] * 1000
        scale = box_distance(metrology, box, obj['label'], shape, obj['confidence'])
        if scale is not None:
            lo, hi = scale['distance_range_m']
            if not lo * .5 <= z / 1000 <= hi * 1.8:
                out['reason'] = 'depth / known-size conflict; verify detection and registration'; return out
        if depth.get('plane_normal') is not None:
            normal = np.asarray(depth['plane_normal'])
            denominator = float(ray @ normal)
            if abs(denominator) >= .2:
                z = float(np.asarray(depth['plane_center_mm']) @ normal) / denominator
        point, out['quality'] = ray * z, 'tof'
    elif pose.get('valid') and pose.get('tvec') is not None:
        point = np.asarray(pose['tvec']).reshape(3)
        out['quality'] = 'rgb_pose' if pose.get('tilt_reliable', False) else 'rgb_approx'
    elif support is not None and support.get('valid'):
        point, out['quality'] = np.asarray(support['point_mm']), 'pcb_assumed'
    elif temporal is not None and temporal.get('valid'):
        pixel = np.asarray(temporal['center_pixel'])
        ray = np.r_[cv2.undistortPoints(pixel.reshape(1, 1, 2), metrology.camera_matrix(shape),
                                      metrology.distortion).ravel(), 1.]
        point, out['quality'] = ray * temporal['distance_m'] * 1000, 'rgb_tracked'
    else:
        z = pose.get('rough_distance_m', pose.get('width_distance_m'))
        if z is None and obj.get('rgb_box') is not None:
            z = obj['rgb_box']['distance_m']
            out['distance_range_m'] = obj['rgb_box']['distance_range_m']
        if z is not None:
            point, out['quality'] = ray * z * 1000, 'rough'
    if point is not None and np.isfinite(point).all() and point[2] > 0:
        out.update(camera_xyz_mm=np.asarray(point).tolist(), pixel=pixel.tolist(), reason=None)
    return out
