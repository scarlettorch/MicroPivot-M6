#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Bounded live-camera acceptance of the production viewer without a display."""
import argparse,json,os,signal,sys,threading,time
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import hp60c_live_view as v
p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=35);p.add_argument('--output',type=Path,required=True);p.add_argument('--show-live',action='store_true');p.add_argument('viewer_args',nargs=argparse.REMAINDER)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
counts=Counter();records=[];loads=[];latest={};last_result={};start=time.monotonic();stream=v.sdk_stream;draw=v.draw_fused_yolo;imshow=cv2.imshow

def packets(pipe):
    for packet in stream(pipe):
        counts[str(packet[0])]+=1
        if packet[0]==3:(a.output/'calibration.bin').write_bytes(packet[3])
        yield packet

def analyze(frame,result,labels,fusion,args):
    objects=draw(frame,result,labels,fusion,args)
    last_result.update(result)
    records.append(dict(sequence=result['sequence'],inference_ms=result['inference_ms'],midas_ms=result.get('midas_ms'),
        tracking_summary=result.get('tracking_summary'),midas_status=getattr(args,'midas_status',None),
        objects=[dict(label=o['label'],confidence=o['confidence'],rgb=v.rgb_distance_text(o['pose']),
            ir_m=o['depth']['distance_m'] if o['depth'] else None,midas=o.get('midas'),
            tam_rgb=v.tam_distance_lines(o)[0],tam_ir_m=o['tam_depth']['distance_m'] if o['tam_depth'] else None,
            ir_tilt_deg=o['depth'].get('tilt_deg') if o['depth'] else None,
            rgb_details={k:o['pose'].get(k) for k in ('valid','distance_m','tilt_deg','source','reason','feature_inliers','reprojection_error')},
            track_id=(o.get('tracking') or {}).get('id')) for o in objects]))
    if len(records)<=4:
        cv2.imwrite(str(a.output/f'frame_{len(records):04d}_rgb.jpg'),result['source'])
        if result.get('context') is not None:np.save(a.output/f'frame_{len(records):04d}_depth.npy',result['context'])
    return objects

def show(name,image):
    latest[name]=image.copy()
    if a.show_live:imshow(name,image)
    if not loads or time.monotonic()-loads[-1]['t']>=1:
        load=Path('/sys/kernel/debug/rknpu/load')
        try:value=load.read_text().strip()
        except OSError:value=None # desktop user cannot read root debugfs
        loads.append(dict(t=time.monotonic(),load=value))

args=a.viewer_args[1:] if a.viewer_args[:1]==['--'] else a.viewer_args
sys.argv=['probe_live_board',*args]
timer=threading.Timer(a.seconds,lambda:os.kill(os.getpid(),signal.SIGINT));timer.start()
try:
    with ExitStack() as stack:
        stack.enter_context(patch.object(v,'sdk_stream',packets));stack.enter_context(patch.object(v,'draw_fused_yolo',analyze))
        stack.enter_context(patch.object(v.cv2,'imshow',show))
        if not a.show_live:
            stack.enter_context(patch.object(v.cv2,'namedWindow',lambda *_:None))
            stack.enter_context(patch.object(v.cv2,'waitKey',lambda *_:-1))
        v.main()
finally:
    timer.cancel();timer.join()
    for name,image in latest.items():cv2.imwrite(str(a.output/(name.replace(' ','_')+'.jpg')),image)
    if last_result:
        cv2.imwrite(str(a.output/'last_rgb.jpg'),last_result['source'])
        if last_result.get('context') is not None:np.save(a.output/'last_depth.npy',last_result['context'])
        if last_result.get('relative_depth') is not None:np.save(a.output/'last_midas.npy',last_result['relative_depth'])
    report=dict(camera_opened=True,elapsed_s=time.monotonic()-start,packets=dict(counts),results=len(records),
        physical_accuracy_verified=False,viewer_args=args,records=records,npu_load=loads)
    (a.output/'report.json').write_text(json.dumps(report,indent=2,default=lambda x:x.item() if hasattr(x,'item') else str(x))+'\n')
if not counts['1'] or not records:raise RuntimeError('live acceptance received no RGB or inference results')
print('LIVE STREAM/INFERENCE PASS:',dict(counts),'results',len(records),
      '; physical measurement accuracy not verified',flush=True)
