#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Isolated CPU worker: custom YOLO11 ONNX + real EfficientTAM temporal memory."""
import argparse
import os
from pathlib import Path
from contextlib import nullcontext
import signal
import sys
import time

if os.environ.get("PYTHONNOUSERSITE") != "1":
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)

import cv2
import numpy as np
import onnxruntime as ort

from efficienttam_stream import EfficientTAMStream,TrackingPipeline
from tracking_protocol import REQUEST_MAGIC,RESPONSE_MAGIC,CAPTURE_TIME,METADATA_SIZE,encode_metadata
from hp60c_live_view import YOLO_REQUEST_HEADER,YOLO_RESPONSE_HEADER,YOLO_DETECTION,read_exact,load_labels,AsyncYolo
from yolo11_onnx_cpu_worker import decode
from runtime_shutdown import WorkerSignals


class OnnxDetector:
    def __init__(self,model,classes,confidence=.25,nms=.45,threads=4):
        options=ort.SessionOptions();options.intra_op_num_threads=threads;options.inter_op_num_threads=1
        self.session=ort.InferenceSession(str(model),sess_options=options,providers=['CPUExecutionProvider'])
        self.input=self.session.get_inputs()[0]
        _,channel,self.h,self.w=self.input.shape
        if channel!=3 or len(self.session.get_outputs())!=9 or self.session.get_outputs()[1].shape[1]!=classes:
            raise ValueError('YOLO ONNX model/class shape mismatch')
        self.confidence=confidence;self.nms=nms

    def __call__(self,image):
        height,width=image.shape[:2];scale=min(self.w/width,self.h/height)
        nw,nh=int(width*scale+.5),int(height*scale+.5);xp,yp=(self.w-nw)//2,(self.h-nh)//2
        padded=np.full((self.h,self.w,3),114,np.uint8)
        padded[yp:yp+nh,xp:xp+nw]=cv2.resize(image,(nw,nh))
        tensor=cv2.cvtColor(padded,cv2.COLOR_BGR2RGB).transpose(2,0,1)[None].astype(np.float32)/255.
        outputs=self.session.run(None,{self.input.name:tensor});result=[]
        for cls,box,score in decode(outputs,self.w,self.h,self.confidence,self.nms):
            box=(box-[xp,yp,xp,yp])/scale
            box[[0,2]]=np.clip(box[[0,2]],0,width-1);box[[1,3]]=np.clip(box[[1,3]],0,height-1)
            left,top,right,bottom=np.rint(box).astype(int)
            if right>left and bottom>top:result.append((cls,int(left),int(top),int(right),int(bottom),score))
        return result


class RKNNDetector:
    """Keep the existing native RKNN/NPU detector while adding CPU tracking."""
    def __init__(self, worker, model, classes, confidence, nms):
        if not os.path.isfile(worker):
            raise ValueError(f'RKNN worker missing: {worker}')
        self.worker = AsyncYolo('NPU',1,worker,model,confidence,nms,classes,
                                isolate_process=False,log_stream=sys.stderr)
        self.sequence = 0

    def __call__(self, image):
        self.sequence += 1
        self.worker.submit(image)
        deadline = time.monotonic()+30
        while time.monotonic()<deadline:
            result,error = self.worker.result()
            if error:
                raise RuntimeError(error)
            if result is not None and result['sequence']==self.sequence:
                return result['detections']
            time.sleep(.002)
        raise TimeoutError('RKNN detection timed out')

    def close(self):
        self.worker.close()


def make_pipeline(args):
    labels=load_labels(args.labels)
    if (not np.isfinite([args.confidence,args.nms,args.seed_confidence,
                         args.max_unconfirmed,args.max_gap]).all()
            or not 0<args.confidence<1 or not 0<args.nms<1
            or not 0<args.seed_confidence<=1 or not 1<=args.max_objects<=16
            or not 1<=args.threads<=32 or not 0<args.max_unconfirmed<=10
            or not 0<args.max_gap<=60 or args.detect_every!=1):
        raise ValueError('invalid auxiliary settings; YOLO must run on every processed frame (--detect-every 1)')
    classes=[name.strip() for name in args.classes.split(',') if name.strip()]
    if set(classes)-set(labels):
        raise ValueError('unknown tracking class: '+','.join(sorted(set(classes)-set(labels))))
    cv2.setNumThreads(1)
    detector=(RKNNDetector(args.yolo_worker,args.yolo_model,len(labels),args.confidence,args.nms)
              if args.yolo_model.lower().endswith('.rknn') else
              OnnxDetector(args.yolo_model,len(labels),args.confidence,args.nms,args.threads))
    auxiliary_error=None
    try:
        backend=EfficientTAMStream(args.repository,args.checkpoint,args.threads,
                                   encoder_rknn=getattr(args,'encoder_rknn',None) or None)
    except BaseException as error:
        if not isinstance(error,Exception):
            if hasattr(detector,'close'):detector.close()
            raise
        backend=None
        auxiliary_error=f'initialization: {type(error).__name__}: {error}'
    pipeline=TrackingPipeline(detector,backend,labels,args.seed_confidence,args.detect_every,
                              args.max_objects,args.max_unconfirmed,args.max_gap,
                              classes or None)
    if auxiliary_error is not None:
        pipeline.disabled=auxiliary_error
        print(f'EfficientTAM auxiliary disabled; continuing current YOLO: {auxiliary_error}',file=sys.stderr,flush=True)
    else:
        print(f'EfficientTAM Tiny 512 {"NPU encoder + CPU temporal decoder" if getattr(args,"encoder_rknn",None) else "CPU"} ready: {args.threads} threads, max {args.max_objects} objects',
              file=sys.stderr,flush=True)
    return pipeline


def add_pipeline_arguments(parser):
    parser.add_argument('--yolo-model',required=True)
    parser.add_argument('--yolo-worker',default=str(Path(__file__).resolve().parent/'yolo11_rknn_worker'))
    parser.add_argument('--labels',required=True)
    parser.add_argument('--repository',required=True)
    parser.add_argument('--checkpoint',required=True)
    parser.add_argument('--encoder-rknn',default='')
    parser.add_argument('--confidence',type=float,default=.25)
    parser.add_argument('--nms',type=float,default=.45)
    parser.add_argument('--seed-confidence',type=float,default=.75)
    parser.add_argument('--detect-every',type=int,default=1)
    parser.add_argument('--max-objects',type=int,default=4)
    parser.add_argument('--max-unconfirmed',type=float,default=2.)
    parser.add_argument('--max-gap',type=float,default=5.)
    parser.add_argument('--threads',type=int,default=4)
    parser.add_argument('--classes',default='')


def main(stop=None):
    parser=argparse.ArgumentParser();add_pipeline_arguments(parser);args=parser.parse_args()
    pipeline=None
    try:
        with stop.defer() if stop else nullcontext():
            pipeline=make_pipeline(args)
        source,destination=sys.stdin.buffer,sys.stdout.buffer
        while True:
            header=read_exact(source,YOLO_REQUEST_HEADER.size)
            if header is None:return
            magic,stream,width,height,size=YOLO_REQUEST_HEADER.unpack(header)
            if magic!=REQUEST_MAGIC or not 0<width<=4096 or not 0<height<=4096 or size!=width*height*3:
                raise ValueError('invalid EfficientTAM frame request')
            capture_time=read_exact(source,CAPTURE_TIME.size)
            payload=read_exact(source,size)
            if capture_time is None or payload is None:raise EOFError('truncated EfficientTAM input')
            image=np.frombuffer(payload,np.uint8).reshape(height,width,3)
            with stop.defer() if stop else nullcontext():
                result=pipeline.process(image,CAPTURE_TIME.unpack(capture_time)[0])
            metadata=encode_metadata(result)
            destination.write(YOLO_RESPONSE_HEADER.pack(RESPONSE_MAGIC,stream,width,height,len(result['detections']),
                                                        min(2**32-1,int(result['inference_ms']*1000))))
            for detection in result['detections']:destination.write(YOLO_DETECTION.pack(*detection))
            destination.write(METADATA_SIZE.pack(len(metadata)));destination.write(metadata);destination.flush()

    finally:
        with stop.defer() if stop else nullcontext():
            if pipeline is not None:
                try:
                    if pipeline.backend is not None and hasattr(pipeline.backend,'close'):
                        pipeline.backend.close()
                finally:
                    if hasattr(pipeline.detector,'close'):
                        pipeline.detector.close()


if __name__=='__main__':
    try:
        with WorkerSignals() as stop:main(stop)
    except (KeyboardInterrupt, BrokenPipeError):pass
