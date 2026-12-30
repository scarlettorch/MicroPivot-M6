#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Prepare identical NCHW fixtures on PC; compare actual RK3576 NPU outputs."""
import argparse,json,sys,time
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
p=argparse.ArgumentParser();p.add_argument('--prepare',action='store_true');p.add_argument('--images',type=Path);p.add_argument('--models',type=Path,required=True);p.add_argument('--fixtures',type=Path,required=True);p.add_argument('--output',type=Path);p.add_argument('--only',choices=('midas_small','tam_encoder_512'))
a=p.parse_args()
names={'midas_small':('midas_small_rk3576_fp16.rknn',256),'tam_encoder_512':('tam_encoder_512_rk3576_fp16.rknn',512)}
if a.only:names={a.only:names[a.only]}
if a.prepare:
    import onnxruntime as ort
    a.fixtures.mkdir(parents=True,exist_ok=True)
    images=sorted(a.images.glob('*.jpg'))[:3]
    if len(images)<3:raise ValueError('need 3 images')
    opt=ort.SessionOptions();opt.intra_op_num_threads=4;opt.inter_op_num_threads=1
    for name,(_,size) in names.items():
        model=(a.models/'model-small.onnx') if name=='midas_small' else a.models/'tam_encoder_512.onnx'
        session=ort.InferenceSession(str(model),opt,providers=['CPUExecutionProvider'])
        for i,path in enumerate(images):
            raw=cv2.imread(str(path));rgb=cv2.cvtColor(raw,cv2.COLOR_BGR2RGB)
            if name=='midas_small':rgb=cv2.resize(rgb.astype(np.float32)/255.,(size,size),interpolation=cv2.INTER_CUBIC)
            else:rgb=cv2.resize(rgb,(size,size)).astype(np.float32)/255.
            x=np.ascontiguousarray(((rgb-[.485,.456,.406])/[.229,.224,.225]).transpose(2,0,1)[None],dtype=np.float32)
            y=session.run(None,{session.get_inputs()[0].name:x})[0]
            np.save(a.fixtures/f'{name}_{i}_input.npy',x);np.save(a.fixtures/f'{name}_{i}_reference.npy',y)
            cv2.imwrite(str(a.fixtures/f'image_{i}.jpg'),raw)
    print('prepared',a.fixtures)
else:
    from npu_aux import RKNNFloat
    records=[]
    for name,(model,size) in names.items():
        runner=RKNNFloat(a.models/model)
        try:
            for path in sorted(a.fixtures.glob(f'{name}_*_input.npy')):
                x=np.load(path);ref=np.load(path.with_name(path.name.replace('_input','_reference')))
                runner.predict(x) # warm up
                times=[]
                for _ in range(3):
                    start=time.monotonic();out=runner.predict(x)[0].reshape(ref.shape);times.append((time.monotonic()-start)*1000)
                cosine=float(np.dot(ref.ravel(),out.ravel())/(np.linalg.norm(ref)*np.linalg.norm(out)+1e-12))
                nrmse=float(np.sqrt(np.mean((ref-out)**2))/(np.sqrt(np.mean(ref**2))+1e-12))
                rec=dict(model=name,fixture=path.name,cosine=cosine,nrmse=nrmse,median_ms=float(np.median(times)),shape=list(out.shape))
                records.append(rec);print(rec,flush=True)
                if cosine<.995 or nrmse>.10:raise RuntimeError('NPU output differs too much from ONNX reference')
        finally:runner.close()
    a.output.write_text(json.dumps(records,indent=2)+'\n')
