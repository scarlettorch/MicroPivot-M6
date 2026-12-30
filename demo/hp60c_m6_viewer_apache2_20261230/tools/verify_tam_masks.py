#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Compare complete original CPU and NPU-encoder/CPU-decoder TAM masks."""
import argparse,gc,json,sys,time
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from efficienttam_stream import EfficientTAMStream
p=argparse.ArgumentParser();p.add_argument('--image',type=Path,required=True);p.add_argument('--boxes',type=Path,required=True)
p.add_argument('--output',type=Path,required=True);p.add_argument('--encoder',type=Path,required=True)
a=p.parse_args();root=Path(__file__).resolve().parents[1];a.output.mkdir(parents=True,exist_ok=False)
image=cv2.imread(str(a.image));boxes=json.loads(a.boxes.read_text());results={}
for name,encoder in [('cpu',None),('npu_encoder',str(a.encoder))]:
    m=EfficientTAMStream(root.parent/'efficienttam_runtime/EfficientTAM',root.parent/'efficienttam_runtime/efficienttam_ti_512x512.pt',encoder_rknn=encoder)
    masks=[];times=[]
    try:
        for frame in range(3):
            t=time.monotonic();m.begin_frame(image)
            current=m.predict() if frame else {}
            if frame==0:
                for i,box in enumerate(boxes):current[i+1]=m.seed(i+1,box)
            times.append((time.monotonic()-t)*1000)
            masks.append({i:mask.copy() for i,(mask,score) in current.items()})
            for i,(mask,score) in current.items():
                cv2.imwrite(str(a.output/f'{name}_frame_{frame}_obj_{i}.png'),mask.astype(np.uint8)*255)
            m.prune()
    finally:m.close()
    results[name]=dict(times_ms=times,masks=masks);del m;gc.collect()
comparisons=[]
for frame,(cpu,npu) in enumerate(zip(results['cpu']['masks'],results['npu_encoder']['masks'])):
    for i in cpu:
        union=np.count_nonzero(cpu[i]|npu[i]);iou=np.count_nonzero(cpu[i]&npu[i])/max(union,1)
        comparisons.append(dict(frame=frame,id=i,iou=iou,cpu_area=int(cpu[i].sum()),npu_area=int(npu[i].sum())))
report=dict(comparisons=comparisons,times_ms={k:v['times_ms'] for k,v in results.items()},note='Mask equivalence only; no physical distance ground truth')
(a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if not comparisons or min(x['iou'] for x in comparisons)<.90:raise RuntimeError('TAM mask equivalence failed')
