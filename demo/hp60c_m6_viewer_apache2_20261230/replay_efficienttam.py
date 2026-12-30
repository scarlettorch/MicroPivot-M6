#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Replay saved video with auxiliary EfficientTAM; save MP4/JSON, no camera/GUI."""
import argparse
import os
import sys
from collections import Counter
from datetime import datetime
import json
from pathlib import Path
import time
from types import SimpleNamespace

if os.environ.get("PYTHONNOUSERSITE") != "1":
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)

import cv2
import numpy as np

from hp60c_efficienttam_worker import add_pipeline_arguments,make_pipeline
import hp60c_live_view as viewer


def main():
    parser=argparse.ArgumentParser(description=__doc__);add_pipeline_arguments(parser)
    parser.add_argument('--video',required=True)
    parser.add_argument('--output-dir')
    parser.add_argument('--start-frame',type=int,default=0)
    parser.add_argument('--frame-step',type=int,default=1)
    parser.add_argument('--max-frames',type=int,default=60)
    parser.add_argument('--calibration',help='saved HP60C 120-byte packet or RGB calibration JSON')
    parser.add_argument('--simulate-miss-start',type=int,default=-1)
    parser.add_argument('--simulate-miss-end',type=int,default=-1)
    args=parser.parse_args()
    if args.start_frame<0 or args.frame_step<1 or args.max_frames<1:parser.error('invalid frame range')
    out=Path(args.output_dir or Path(__file__).parent/'.work/replays'/
             (datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+str(time.time_ns()%1000000)))
    out.mkdir(parents=True,exist_ok=True)
    if (out/'report.json').exists() or (out/'preview.mp4').exists():
        raise SystemExit('output already contains a replay; choose a new output directory')
    capture=cv2.VideoCapture(args.video)
    if not capture.isOpened():raise SystemExit('cannot open video')
    fps=capture.get(cv2.CAP_PROP_FPS)
    if not np.isfinite(fps) or fps<=0:raise SystemExit('invalid source video fps')
    capture.set(cv2.CAP_PROP_POS_FRAMES,args.start_frame)
    pipeline=make_pipeline(args);raw_detector=pipeline.detector;current=[0]
    def detector(image):
        detections=raw_detector(image)
        if args.simulate_miss_start<=current[0]<args.simulate_miss_end:return []
        return detections
    pipeline.detector=detector
    display=SimpleNamespace(rgb_metrology=None,rgb_distance=True,rgb_outline=True,depth_fusion=True,
                            measurement_panel=True,size_filter='warn',fusion_debug_overlay=False,
                            tracker='efficienttam')
    if args.calibration:
        packet=Path(args.calibration).read_bytes()
        calibration=(viewer.parse_rgb_calibration(packet)+((640,480),) if len(packet)==120
                     else viewer.load_rgb_calibration(args.calibration))
        k,d,image_size=calibration
        display.rgb_metrology=viewer.RGBMetrology(
            viewer.load_dimensions(Path(__file__).parent/'model/object_dimensions.json'),k,d,image_size)
    labels=viewer.load_labels(args.labels);records=[];writer=None;started=time.monotonic()
    try:
        for i in range(args.max_frames):
            ok,image=capture.read()
            if not ok:break
            current[0]=i;source_frame=args.start_frame+i*args.frame_step
            result=pipeline.process(image,source_frame/fps)
            result.update(source=image,context=None,sequence=i,fps=1000/max(.001,result['inference_ms']),
                          tracking_summary=result['summary'])
            rendered=image.copy()
            objects=viewer.draw_fused_yolo(rendered,result,labels,None,display)
            rendered=viewer.rgb_display_frame(rendered,objects,display)
            # Fixed movie canvas even when the measurement panel expands for
            # a different number of detections. Do not silently drop frames.
            movie=np.zeros((max(480,60+10*110+24),rendered.shape[1],3),np.uint8)
            movie[:rendered.shape[0],:rendered.shape[1]]=rendered
            if writer is None:
                writer=cv2.VideoWriter(str(out/'preview.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),
                                       fps/args.frame_step,(movie.shape[1],movie.shape[0]))
                if not writer.isOpened():raise RuntimeError('MP4 writer unavailable')
            writer.write(movie);cv2.imwrite(str(out/f'frame_{i:03d}.jpg'),rendered)
            items=[]
            for obj in objects:
                t=obj.get('tracking') or {};p=obj['pose']
                if t.get('id') is not None and not t.get('fresh_detection'):
                    assert not p.get('valid') and not any(p.get(key) is not None for key in
                        ('distance_m','rough_distance_m','width_distance_m','distance_candidates_m'))
                items.append(dict(label=obj['label'],box=list(obj['detection'][1:5]),confidence=obj['confidence'],
                                  id=t.get('id'),state=t.get('state'),fresh=t.get('fresh_detection'),
                                  mask_area=int(np.count_nonzero(t['mask'])) if t.get('mask') is not None else None,
                                  unconfirmed_seconds=t.get('unconfirmed_seconds'),
                                  rgb_text=viewer.rgb_distance_text(p),rgb_valid=p['valid'],
                                  tam_rgb_text=viewer.tam_distance_lines(obj)[0],
                                  tam_rgb_valid=obj['tam_rgb']['valid'],
                                  tam_ir_distance_m=obj['tam_depth']['distance_m'] if obj['tam_depth'] else None))
            records.append(dict(frame=i,source_frame=source_frame,capture_seconds=source_frame/fps,
                                inference_ms=result['inference_ms'],summary=result['summary'],objects=items))
            print(f"frame {i}: {result['inference_ms']:.0f} ms, tracked {result['summary']['visible']}, "
                  f"aux {sum(t.get('state')=='memory' for t in result['tracking'])}",flush=True)
            for _ in range(args.frame_step-1):
                if not capture.grab():break
    finally:
        capture.release()
        if writer is not None:writer.release()
    summary=dict(frames=len(records),source_video=str(Path(args.video).resolve()),source_fps=fps,
                 start_frame=args.start_frame,frame_step=args.frame_step,
                 simulated_miss=[args.simulate_miss_start,args.simulate_miss_end],
                 processing_fps=len(records)/max(.001,time.monotonic()-started),
                 median_pipeline_ms=float(np.median([r['inference_ms'] for r in records])) if records else None,
                 states=dict(Counter(o['state'] for r in records for o in r['objects'])),
                 track_ids=sorted({o['id'] for r in records for o in r['objects'] if o['id'] is not None}),
                 max_cached_images=max((r['summary']['images'] for r in records),default=0),
                 max_memory_outputs=max((r['summary']['memory_outputs'] for r in records),default=0),
                 note='YOLO primary; auxiliary-only RGB metrology suppressed. No camera/GUI/ToF. No independent tracking or distance truth.')
    (out/'report.json').write_text(json.dumps(dict(summary=summary,frames=records),indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
