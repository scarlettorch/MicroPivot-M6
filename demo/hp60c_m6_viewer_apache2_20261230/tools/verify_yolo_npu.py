#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Run the actual RKNN worker on held-out images; evaluate fixed-threshold boxes."""
import argparse
from collections import Counter
import json
from pathlib import Path
import statistics
import sys
import time


def iou(a, b):
    inter = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    area = max(0, a[2]-a[0])*max(0, a[3]-a[1]) + max(0, b[2]-b[0])*max(0, b[3]-b[1])-inter
    return inter/area if area else 0


def match(predictions, reference):
    remaining = set(range(len(reference)))
    overlaps = []
    for pred in sorted(predictions, key=lambda p: p['confidence'], reverse=True):
        candidates = [(iou(pred['box'], reference[j]['box']), j) for j in remaining
                      if pred['class_id'] == reference[j]['class_id']]
        score, index = max(candidates, default=(0, -1))
        if score >= .5:
            remaining.remove(index)
            overlaps.append(score)
    return len(overlaps), len(predictions)-len(overlaps), len(remaining), overlaps


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--app-dir',type=Path,required=True)
    parser.add_argument('--fixtures',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--model',type=Path)
    options=parser.parse_args()
    sys.path.insert(0,str(options.app_dir.resolve()))
    import hp60c_live_view as v
    sys.argv=[sys.argv[0]]
    args=v.parse_args()
    if options.model:args.yolo_model=str(options.model.resolve())
    labels=v.load_labels(args.yolo_labels)
    worker=v.AsyncYolo('RGB',1,args.yolo_worker,args.yolo_model,args.yolo_confidence,args.yolo_nms,len(labels))
    reports=[]
    totals=Counter()
    comparisons=[]
    previous=0
    try:
        records=json.loads((options.fixtures/'records.json').read_text())
        for record in records:
            image=v.cv2.imread(str(options.fixtures/record['image']))
            if image is None:
                raise RuntimeError('missing fixture image')
            worker.submit(image)
            deadline=time.monotonic()+8
            while True:
                result,error=worker.result()
                if error:
                    raise RuntimeError(error)
                if result is not None and result['sequence']>previous:
                    break
                if time.monotonic()>deadline:
                    raise RuntimeError('worker result timeout')
                time.sleep(.005)
            previous=result['sequence']
            detections=[dict(class_id=c,name=labels[c],box=[l,t,r,b],confidence=s)
                        for c,l,t,r,b,s in result['detections']]
            tp,fp,fn,_=match(detections,record['ground_truth'])
            totals.update(tp=tp,fp=fp,fn=fn)
            _,_,_,overlap=match(detections,record['rknn_int8'])
            comparisons.extend(overlap)
            reports.append(dict(image=record['source_image'],inference_ms=result['inference_ms'],
                                tp=tp,fp=fp,fn=fn,detections=detections))
    finally:
        worker.close()
    summary=dict(model=args.yolo_model,images=len(reports),classes=labels,tp=totals['tp'],fp=totals['fp'],fn=totals['fn'],
                 precision=totals['tp']/max(totals['tp']+totals['fp'],1),
                 recall=totals['tp']/max(totals['tp']+totals['fn'],1),
                 median_worker_ms=statistics.median(r['inference_ms'] for r in reports),
                 simulator_matched_boxes=len(comparisons),simulator_mean_box_iou=statistics.mean(comparisons) if comparisons else None)
    if options.output.exists():
        raise SystemExit('output exists; select a new output')
    options.output.write_text(json.dumps(dict(summary=summary,results=reports),indent=2)+'\n')
    print(json.dumps(summary))


if __name__=='__main__':
    main()
