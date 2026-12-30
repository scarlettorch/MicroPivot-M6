#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Compare distance fallbacks on recorded RGB/NPY pairs, without opening a camera."""
import argparse
from collections import Counter
import csv
import json
import os
from pathlib import Path
import sys
import time

if os.environ.get('PYTHONNOUSERSITE') != '1':
    env = os.environ.copy()
    env['PYTHONNOUSERSITE'] = '1'
    os.execve(sys.executable, [sys.executable, *sys.argv], env)

import cv2
import numpy as np
import hp60c_live_view as viewer

HERE = Path(__file__).resolve().parent


def measurement_record(obj):
    depth = obj.get('depth')
    support = obj.get('center_support')
    return dict(label=obj['label'], confidence=obj['confidence'], box=list(obj['detection'][1:5]),
        rgb_pose_valid=obj['pose'].get('valid'), rgb_reason=obj['pose'].get('reason'),
        distance_text=viewer.rgb_distance_text(obj['pose'], support=support,
                       temporal=obj.get('rgb_temporal'), box_rough=obj.get('rgb_box')),
        ir_distance_m=depth['distance_m'] if depth is not None else None,
        ir_method=depth.get('method', 'original-roi') if depth is not None else None,
        center_support=support, rgb_temporal=obj.get('rgb_temporal'), rgb_box=obj.get('rgb_box'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--video', type=Path, action='append', required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--max-frames', type=int, default=12, help='per video')
    parser.add_argument('--start-frame', type=int, default=0)
    parser.add_argument('--frame-step', type=int, default=150)
    parser.add_argument('--rgb-only', action='store_true', help='ignore NPY depth to exercise RGB PCB support')
    parser.add_argument('--compare', choices=('center', 'box-temporal'), default='center',
                        help='center compares old center switches; box-temporal compares V8 against V9')
    parser.add_argument('--yolo-model', default=str(HERE.parent / 'yolo11_pcb_train/artifacts/four_parts_v3_20261221/model_rkopt.onnx'))
    parser.add_argument('--labels', default=str(HERE.parent / 'yolo11_pcb_train/artifacts/four_parts_v3_20261221/classes.txt'))
    cli = parser.parse_args()
    if cli.max_frames < 1 or cli.frame_step < 1 or cli.start_frame < 0:
        parser.error('invalid frame selection')
    for video in cli.video:
        if not video.is_file() or not video.with_name(video.stem + '_calibration.bin').is_file():
            parser.error(f'missing video or sibling calibration: {video}')
    cli.output_dir.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(4)
    args = viewer.parse_args([])
    # Center-only comparisons retain the original V8 semantics.
    args.rgb_box_distance = args.rgb_temporal_distance = False
    labels = viewer.load_labels(cli.labels)
    args.yolo_model, args.yolo_labels = cli.yolo_model, cli.labels
    worker = viewer.AsyncYolo('center replay', 1, str(HERE / 'yolo11_onnx_cpu_worker'),
        cli.yolo_model, args.yolo_confidence, args.yolo_nms, len(labels))
    records, counts = [], Counter()
    sequence = 0
    try:
        for video in cli.video:
            payload = video.with_name(video.stem + '_calibration.bin').read_bytes()
            k, distortion = viewer.parse_rgb_calibration(payload)
            args.rgb_metrology = viewer.RGBMetrology(viewer.load_dimensions(args.object_dimensions), k, distortion)
            fusion = viewer.DepthFusion(viewer.parse_calibration(payload), args)
            capture = cv2.VideoCapture(str(video))
            timestamps = {}
            csv_path = video.with_suffix('.csv')
            if csv_path.is_file():
                with csv_path.open(newline='') as stream:
                    timestamps = {int(row['frame_index']): float(row['unix_time']) for row in csv.DictReader(stream)}
            try:
                if not capture.isOpened():
                    raise RuntimeError(f'cannot decode {video}')
                fps = capture.get(cv2.CAP_PROP_FPS)
                if not np.isfinite(fps) or fps <= 0:
                    raise RuntimeError('invalid recorded frame rate')
                for i in range(cli.max_frames):
                    frame = cli.start_frame + i * cli.frame_step
                    capture.set(cv2.CAP_PROP_POS_FRAMES, frame)
                    ok, image = capture.read()
                    if not ok:
                        break
                    raw = video.with_name(video.stem + '_depth_raw') / f'depth_{frame:06d}.npy'
                    depth = np.load(raw, allow_pickle=False) if raw.is_file() and not cli.rgb_only else None
                    sequence += 1
                    capture_time = timestamps.get(frame, frame / fps)
                    worker.submit(image, depth, captured_at=capture_time)
                    deadline = time.monotonic() + 60
                    while True:
                        result, error = worker.result()
                        if error:
                            raise RuntimeError(error)
                        if result is not None and result['sequence'] == sequence:
                            break
                        if time.monotonic() > deadline:
                            raise TimeoutError('YOLO replay timeout')
                        time.sleep(.005)
                    views, outcomes = [], []
                    for enabled in (False, True):
                        if cli.compare == 'center':
                            args.fusion_center_distance = args.rgb_pcb_center_distance = enabled
                        else:
                            args.fusion_center_distance = args.rgb_pcb_center_distance = True
                            args.rgb_box_distance = args.rgb_temporal_distance = enabled
                        cv2.setRNGSeed(0)
                        canvas = image.copy()
                        objects = viewer.draw_fused_yolo(canvas, result, labels, fusion, args)
                        canvas = viewer.rgb_display_frame(canvas, objects, args)
                        title = ('AFTER: box + geometry tracking ON' if enabled else 'BEFORE: V8 distances') if cli.compare == 'box-temporal' else (
                            'AFTER: center fallback ON' if enabled else 'BEFORE: center fallback OFF')
                        viewer.draw_status(canvas, title, 27)
                        views.append(canvas)
                        outcomes.append([measurement_record(obj) for obj in objects])
                    recovered = False
                    for before, after in zip(*outcomes):
                        counts['detections'] += 1
                        before_missing = before['distance_text'].startswith('RGB Z: --') and before['ir_distance_m'] is None
                        after_missing = after['distance_text'].startswith('RGB Z: --') and after['ir_distance_m'] is None
                        counts['before_no_distance'] += int(before_missing)
                        if before_missing and not after_missing:
                            counts['new_displayed_distance'] += 1
                            recovered = True
                        if before['ir_distance_m'] is None and after['ir_distance_m'] is not None:
                            counts['recovered_center_depth'] += 1
                            recovered = True
                        if after['center_support'] is not None:
                            counts['conditional_pcb_support'] += 1
                            counts['pcb_source_' + after['center_support']['source']] += 1
                            recovered = True
                        if after['distance_text'].startswith('RGB BOX'):
                            counts['displayed_box_rough'] += 1
                        if after['distance_text'].startswith('RGB TRACK'):
                            counts['displayed_temporal'] += 1
                        if after_missing:
                            counts['still_no_distance'] += 1
                    preview = None
                    if recovered or i < 2:
                        preview = f'{video.stem}_f{frame:06d}.jpg'
                        if not cv2.imwrite(str(cli.output_dir / preview), np.hstack(views)):
                            raise RuntimeError('cannot save replay preview')
                    records.append(dict(video=str(video.resolve()), frame_index=frame,
                        captured_at=capture_time, capture_time_source='recorder CSV' if frame in timestamps else 'MP4 fps (approximate)',
                        raw_depth=str(raw.resolve()) if depth is not None else None,
                        before=outcomes[0], after=outcomes[1], preview=preview))
                    print(f'{video.stem} frame {frame}: {len(outcomes[1])} detections; {dict(counts)}', flush=True)
            finally:
                capture.release()
    finally:
        worker.close()
    report = dict(hardware_opened=False, metric_accuracy_verified=False,
        note='Same YOLO result for before/after; MP4 and NPY indexed by recorder frame. No measured distance ground truth.',
        rgb_only=cli.rgb_only, compare=cli.compare, midas_enabled=args.midas,
        efficienttam_enabled=args.tracker != 'none',
        model=str(Path(cli.yolo_model).resolve()), counts=dict(counts), records=records)
    def plain(value):
        return value.tolist() if isinstance(value, np.ndarray) else value.item()
    (cli.output_dir / 'report.json').write_text(json.dumps(report, indent=2, default=plain) + '\n')
    print(json.dumps(dict(frames=len(records), **dict(counts)), indent=2))


if __name__ == '__main__':
    main()
