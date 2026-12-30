#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Offline exercise of the SAME async MiDaS/YOLO and measurement path as live."""
import argparse
import os
import sys
from collections import Counter
import json
from pathlib import Path
import time

# Direct invocation must have the same dependency isolation as run_pc.sh.
# Otherwise a user-site NumPy 2.x can be loaded before Ubuntu's OpenCV,
# producing ``numpy.core.multiarray failed to import``.
if os.environ.get("PYTHONNOUSERSITE") != "1":
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)

import cv2
import numpy as np
import hp60c_live_view as viewer

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--fixtures', type=Path, help='paired frame_NNNN_rgb.jpg / depth.npy with calibration.bin')
    inputs.add_argument('--video', type=Path)
    parser.add_argument('--raw-depth-dir', type=Path)
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--output-dir', type=Path, required=True, help='must not already exist')
    parser.add_argument('--max-frames', type=int, default=12)
    parser.add_argument('--start-frame', type=int, default=0)
    parser.add_argument('--frame-step', type=int, default=30)
    parser.add_argument('--midas-extrapolation', type=float, default=2.)
    parser.add_argument('--tracker', choices=('none','efficienttam'), default='none')
    parser.add_argument('--yolo-model')
    parser.add_argument('--yolo-worker')
    parser.add_argument('--midas-model')
    parser.add_argument('--track-encoder-rknn',default='')
    cli = parser.parse_args()
    if cli.max_frames < 1 or cli.frame_step < 1 or cli.start_frame < 0 or not 1 <= cli.midas_extrapolation <= 3:
        parser.error('invalid frame/extrapolation settings')
    cli.output_dir.mkdir(parents=True, exist_ok=False)
    args = viewer.parse_args(['--midas', 'on', '--tracker', cli.tracker])
    args.midas_extrapolation = cli.midas_extrapolation
    import platform
    if platform.machine()!='aarch64':
        args.yolo_worker = str(ROOT/'yolo11_onnx_cpu_worker')
        args.yolo_model = str(ROOT/'../yolo11_pcb_train/artifacts/four_parts_v2_20261101/pcb_yolo11n_rkopt.onnx')
    if cli.yolo_model:args.yolo_model=cli.yolo_model
    if cli.yolo_worker:args.yolo_worker=cli.yolo_worker
    if cli.midas_model:args.midas_model=cli.midas_model
    args.rgb_metrology = None
    path = cli.calibration or (cli.fixtures/'calibration.bin' if cli.fixtures else None)
    fusion = None
    if path:
        cal = viewer.parse_calibration(path.read_bytes())
        fusion = viewer.DepthFusion(cal, args)
        args.rgb_metrology = viewer.RGBMetrology(viewer.load_dimensions(args.object_dimensions),
            cal['rgb_k'], cal['rgb_distortion'], reference_dir=args.rgb_reference_dir,
            rough_distance=args.rgb_rough_distance, width_distance=args.rgb_width_distance)
    labels = viewer.load_labels(args.yolo_labels)
    capture = None
    if cli.fixtures:
        samples = sorted(cli.fixtures.glob('frame_*_rgb.jpg'))[:cli.max_frames]
        def frames():
            for p in samples:
                yield p.stem, cv2.imread(str(p)), np.load(p.with_name(p.name.replace('_rgb.jpg', '_depth.npy')), allow_pickle=False),None
    else:
        if cli.raw_depth_dir and not path:
            parser.error('--raw-depth-dir requires --calibration')
        capture = cv2.VideoCapture(str(cli.video))
        if not capture.isOpened():
            raise RuntimeError('cannot open RGB video')
        source_fps=capture.get(cv2.CAP_PROP_FPS)
        if not np.isfinite(source_fps) or source_fps<=0:
            raise RuntimeError('invalid source video frame rate')
        print('NOTE: legacy MP4/NPY pairing is approximate; not an accuracy benchmark.', flush=True)
        def frames():
            for i in range(cli.max_frames):
                index = cli.start_frame + i*cli.frame_step
                capture.set(cv2.CAP_PROP_POS_FRAMES, index)
                ok, image = capture.read()
                if not ok:
                    return
                depth = None
                if cli.raw_depth_dir:
                    p = cli.raw_depth_dir/f'depth_{index:06d}.npy'
                    if p.exists():
                        depth = np.load(p, allow_pickle=False)
                yield f'video_{index:06d}', image, depth,index/source_fps
    tracking_options = None
    if cli.tracker == 'efficienttam':
        tracking_options = dict(python=args.tracking_python,labels=args.yolo_labels,
            repository=args.track_repository,checkpoint=args.track_checkpoint,
            **{'encoder-rknn':cli.track_encoder_rknn},
            **{'seed-confidence':args.track_seed_confidence,'max-objects':args.track_max_objects,
               'max-unconfirmed':args.track_max_unconfirmed,'max-gap':args.track_max_gap,
               'threads':args.track_threads,'classes':args.track_classes})
    worker = viewer.AsyncYolo('RGB replay', 1, args.yolo_worker, args.yolo_model,
        args.yolo_confidence, args.yolo_nms, len(labels),
        tracking_options=tracking_options,
        midas_options=dict(python=args.midas_python, model=args.midas_model, threads=args.midas_threads))
    records = []
    started = time.monotonic()
    try:
        for name, image, depth, captured_at in frames():
            if image is None:
                raise RuntimeError(f'cannot decode {name}')
            began = time.monotonic()
            worker.submit(image, depth,captured_at=captured_at)
            deadline = time.monotonic()+60
            while True:
                result, error = worker.result()
                if error:
                    raise RuntimeError(error)
                if result and result['sequence'] == len(records)+1:
                    break
                if time.monotonic() > deadline:
                    raise TimeoutError('offline worker timeout')
                time.sleep(.01)
            rendered = image.copy()
            objects = viewer.draw_fused_yolo(rendered, result, labels, fusion, args)
            rendered = viewer.rgb_display_frame(rendered, objects, args)
            cv2.imwrite(str(cli.output_dir/(name+'.jpg')), rendered)
            items = []
            for obj in objects:
                items.append(dict(label=obj['label'], confidence=obj['confidence'],
                    box=list(obj['detection'][1:5]), geometry_text=viewer.rgb_distance_text(obj['pose']),
                    geometry_valid=obj['pose'].get('valid'),
                    ir_distance_m=obj['depth']['distance_m'] if obj['depth'] else None,
                    midas=obj.get('midas'), tam_rgb_text=viewer.tam_distance_lines(obj)[0],
                    tam_rgb_valid=obj['tam_rgb']['valid'],
                    tam_rgb_distance_m=obj['tam_rgb'].get('distance_m'),
                    tam_ir_distance_m=obj['tam_depth']['distance_m'] if obj['tam_depth'] else None,
                    track_id=(obj.get('tracking') or {}).get('id'),
                    fresh_detection=(obj.get('tracking') or {}).get('fresh_detection',True)))
            records.append(dict(frame=name, midas_ms=result['midas_ms'],
                yolo_ms=result['inference_ms'], full_ms=(time.monotonic()-began)*1000,
                alignment_status=args.midas_status, tracking_summary=result.get('tracking_summary'),objects=items))
            print(f"{name}: MiDaS {result['midas_ms']} ms; {args.midas_status}; objects {len(items)}", flush=True)
    finally:
        worker.close()
        if capture:
            capture.release()
    elapsed = time.monotonic()-started
    valid = [o for r in records for o in r['objects'] if (o.get('midas') or {}).get('valid')]
    report = dict(hardware_opened=False, metric_accuracy_verified=False,
        input=str(cli.fixtures or cli.video), legacy_video_pairing=cli.video is not None,
        elapsed_s=elapsed, processing_fps=len(records)/max(elapsed,1e-6),
        frames=len(records), auxiliary_values=len(valid),
        tracker=cli.tracker,
        alignment_states=dict(Counter(r['alignment_status'] for r in records)), records=records)
    (cli.output_dir/'report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps({k:v for k,v in report.items() if k != 'records'}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
