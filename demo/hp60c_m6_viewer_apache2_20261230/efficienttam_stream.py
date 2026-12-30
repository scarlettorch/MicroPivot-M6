# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""CPU EfficientTAM streaming adapter and detector-assisted identity policy.

Uses the pinned upstream predictor's state format, with bounded frame/memory
storage. Segmentation is not metric calibration or fresh class confidence.
"""
from collections import OrderedDict
from contextlib import redirect_stdout
from pathlib import Path
import sys
import time

import cv2
import numpy as np


def box_iou(a,b):
    a,b=np.asarray(a,float),np.asarray(b,float)
    wh=np.maximum(0,np.minimum(a[2:],b[2:])-np.maximum(a[:2],b[:2]))
    intersection=float(np.prod(wh))
    return intersection/max(1.,float(np.prod(np.maximum(0,a[2:]-a[:2]))+np.prod(np.maximum(0,b[2:]-b[:2])))-intersection)


def mask_box(mask):
    y,x=np.nonzero(mask)
    return (int(x.min()),int(y.min()),int(x.max()+1),int(y.max()+1)) if len(x) else None


class AuxiliaryFailure(RuntimeError):
    pass


class EfficientTAMStream:
    def __init__(self,repository,checkpoint,threads=4,memory_frames=32,encoder_rknn=None):
        import torch
        self.torch=torch
        torch.set_num_threads(threads)
        if torch.get_num_interop_threads()!=1:
            torch.set_num_interop_threads(1)
        sys.path.insert(0,str(Path(repository).resolve()))
        from efficient_track_anything.build_efficienttam import build_efficienttam_video_predictor
        import efficient_track_anything.efficienttam_video_predictor as video_module
        # A progress bar for every single live frame obscures useful diagnostics.
        video_module.tqdm=lambda iterable,**kwargs:iterable
        with redirect_stdout(sys.stderr):
            self.model=build_efficienttam_video_predictor(
                'configs/efficienttam/efficienttam_ti_512x512.yaml',str(checkpoint),
                device='cpu',apply_postprocessing=False)
        self.model.max_cond_frames_in_attn=2
        self.encoder_runtime=None
        if encoder_rknn:
            from npu_aux import attach_tam_encoder
            self.encoder_runtime=attach_tam_encoder(self.model,encoder_rknn)
        self.keep=max(32,memory_frames)
        self.state=None
        self.index=-1
        self.mean=torch.tensor([.485,.456,.406])[:,None,None]
        self.std=torch.tensor([.229,.224,.225])[:,None,None]

    def close(self):
        if self.encoder_runtime is not None:
            self.encoder_runtime.close()

    def reset(self):
        self.state=None
        self.index=-1

    def begin_frame(self,image):
        torch=self.torch
        h,w=image.shape[:2]
        if self.state is None:
            # Required fields of EfficientTAMVideoPredictor.init_state, pinned
            # to upstream abcd061. Images arrive from SDK/video, not a file loader.
            self.state=dict(images={},num_frames=0,offload_video_to_cpu=True,
                            offload_state_to_cpu=True,video_height=h,video_width=w,
                            device=torch.device('cpu'),storage_device=torch.device('cpu'),
                            obj_id_to_idx=OrderedDict(),obj_idx_to_id=OrderedDict(),obj_ids=[])
            for name in ('point_inputs_per_obj','mask_inputs_per_obj','cached_features','constants',
                         'output_dict_per_obj','temp_output_dict_per_obj','frames_tracked_per_obj'):
                self.state[name]={}
        self.index+=1
        resized=cv2.resize(cv2.cvtColor(image,cv2.COLOR_BGR2RGB),(self.model.image_size,)*2)
        tensor=torch.from_numpy(resized.copy()).permute(2,0,1).float()/255.
        self.state['images']={self.index:(tensor-self.mean)/self.std}
        self.state['num_frames']=self.index+1
        self.state['cached_features'].clear()

    def predict(self):
        if not self.state['obj_ids']:
            return {}
        with self.torch.inference_mode(),redirect_stdout(sys.stderr):
            # Upstream's inclusive limit=0 processes exactly the current frame.
            generator=self.model.propagate_in_video(self.state,start_frame_idx=self.index,
                                                     max_frame_num_to_track=0)
            try:
                _,ids,logits=next(generator)
            finally:
                generator.close()
        result={}
        for position,obj_id in enumerate(ids):
            obj_idx=self.state['obj_id_to_idx'][obj_id]
            outputs=self.state['output_dict_per_obj'][obj_idx]
            current=outputs['cond_frame_outputs'].get(self.index,outputs['non_cond_frame_outputs'].get(self.index))
            score=float(current['object_score_logits'].reshape(-1)[0])
            result[obj_id]=(logits[position,0].cpu().numpy()>0,score)
        return result

    def seed(self,obj_id,box):
        with self.torch.inference_mode(),redirect_stdout(sys.stderr):
            _,ids,logits=self.model.add_new_points_or_box(self.state,frame_idx=self.index,
                                                        obj_id=obj_id,box=np.asarray(box,np.float32))
            self.model.propagate_in_video_preflight(self.state)
        idx=ids.index(obj_id)
        internal=self.state['obj_id_to_idx'][obj_id]
        current=self.state['output_dict_per_obj'][internal]['cond_frame_outputs'][self.index]
        score=float(current['object_score_logits'].reshape(-1)[0])
        return logits[idx,0].cpu().numpy()>0,score

    def remove(self,obj_id):
        if self.state is not None:
            self.model.remove_object(self.state,obj_id,need_output=False)

    def prune(self):
        if self.state is None:
            return
        oldest=self.index-self.keep+1
        for idx,outputs in self.state['output_dict_per_obj'].items():
            for key in list(outputs['non_cond_frame_outputs']):
                if key<oldest:outputs['non_cond_frame_outputs'].pop(key)
            cond=outputs['cond_frame_outputs']
            keep_cond=set(sorted(cond)[:1]+sorted(cond)[-1:])
            for key in list(cond):
                if key not in keep_cond:cond.pop(key)
            for name in ('point_inputs_per_obj','mask_inputs_per_obj','frames_tracked_per_obj'):
                for key in list(self.state[name][idx]):
                    if key<oldest and key not in keep_cond:self.state[name][idx].pop(key)

    def statistics(self):
        return dict(images=0 if self.state is None else len(self.state['images']),
                    memory_outputs=0 if self.state is None else sum(
                        len(o['cond_frame_outputs'])+len(o['non_cond_frame_outputs'])
                        for o in self.state['output_dict_per_obj'].values()))


class TrackingPipeline:
    def __init__(self,detector,backend,labels,seed_confidence=.75,detect_every=1,
                 max_objects=4,max_unconfirmed=2.,max_gap=5.,classes=None,seed_frames=2):
        if detect_every!=1:
            raise ValueError('auxiliary tracking requires YOLO on every processed frame')
        self.detector=detector;self.backend=backend;self.labels=labels
        self.seed_confidence=seed_confidence;self.detect_every=detect_every
        self.max_objects=max_objects;self.max_unconfirmed=max_unconfirmed;self.max_gap=max_gap
        self.classes=set(classes or labels);self.seed_frames=seed_frames
        self.next_id=1;self.frame=0;self.tracks={};self.pending=[]
        self.last_time=None;self.shape=None;self.last_reset=None
        self.disabled=None

    def _aux(self,operation,*args):
        try:return getattr(self.backend,operation)(*args)
        except Exception as error:
            raise AuxiliaryFailure(f'{operation}: {type(error).__name__}: {error}') from error

    def reset(self,reason):
        self._aux('reset');self.tracks.clear();self.pending.clear()
        self.last_time=None;self.shape=None;self.frame=0;self.last_reset=reason

    def _valid_mask(self,mask,score,box=None,previous=None):
        if mask is None or score<=0 or np.count_nonzero(mask)<16 or mask.mean()>.92:
            return False
        current=mask_box(mask)
        if box is not None:
            area=max(1,(box[2]-box[0])*(box[3]-box[1]))
            if not .12<=np.count_nonzero(mask)/area<=1.5 or box_iou(current,box)<.40:
                return False
        if previous is not None:
            old_area=max(1,(previous[2]-previous[0])*(previous[3]-previous[1]))
            new_area=max(1,(current[2]-current[0])*(current[3]-current[1]))
            movement=np.linalg.norm((np.asarray(current[:2])+current[2:])/2-
                                    (np.asarray(previous[:2])+previous[2:])/2)
            if not .25<=new_area/old_area<=4. or movement>max(50,2*np.sqrt(old_area)):
                return False
        return True

    def process(self,image,timestamp,detect=True):
        if not np.isfinite(timestamp):raise ValueError('non-finite capture time')
        if self.disabled is None:
            try:return self._process(image,timestamp,detect)
            except AuxiliaryFailure as error:
                self.disabled=str(error);self.tracks.clear();self.pending.clear()
                print(f'EfficientTAM auxiliary disabled; continuing current YOLO: {error}',file=sys.stderr,flush=True)
        started=time.monotonic()
        detections=self.detector(image) if detect else []
        return dict(detections=detections,tracking=[dict(id=None,mask=None,state='yolo',fresh_detection=True)
                                                    for _ in detections],
                    inference_ms=(time.monotonic()-started)*1000,
                    summary=dict(active=0,visible=0,detector_ran=detect,images=0,memory_outputs=0,
                                 aux_disabled=self.disabled))

    def _process(self,image,timestamp,detect):
        started=time.monotonic()
        if self.last_time is not None and (timestamp<=self.last_time or timestamp-self.last_time>self.max_gap
                                           or image.shape!=self.shape):
            self.reset('capture gap, seek or resolution change')
        self.last_time=timestamp;self.shape=image.shape
        self._aux('begin_frame',image)
        predictions=self._aux('predict')
        # Every processed frame has current YOLO, even when CPU temporal
        # decoding takes longer than the unconfirmed-memory timeout.
        run_detector=detect
        detections=self.detector(image) if run_detector else []
        visible={}
        for obj_id,track in list(self.tracks.items()):
            mask,score=predictions.get(obj_id,(None,-1.))
            valid=self._valid_mask(mask,score,previous=track['box'])
            confirmed=valid and any(d[0]==track['class_id'] and box_iou(d[1:5],mask_box(mask))>=.3
                                    for d in detections)
            valid &= confirmed or timestamp-track['last_detection_time']<=self.max_unconfirmed
            if valid:
                track['box']=mask_box(mask);track['missed']=0
                visible[obj_id]=dict(mask=mask,object_score_logit=score,state='memory')
            else:
                track['missed']+=1
                if track['missed']>=3 or timestamp-track['last_detection_time']>self.max_unconfirmed:
                    self._aux('remove',obj_id);self.tracks.pop(obj_id)
        # Current detector semantics take priority. Never use temporal memory
        # to override a different class detected on the same object now.
        for obj_id,track in list(self.tracks.items()):
            if obj_id in visible and any(d[0]!=track['class_id'] and box_iou(d[1:5],track['box'])>.5
                                         for d in detections):
                self._aux('remove',obj_id);self.tracks.pop(obj_id);visible.pop(obj_id)
        used=set();matched_tracks=set()
        # One-to-one, same-class association. A tracked label does not become
        # fresh confidence simply because segmentation persists.
        pairs=[]
        for i,detection in enumerate(detections):
            cls,*box,confidence=detection
            for obj_id,track in self.tracks.items():
                if obj_id in visible and cls==track['class_id']:
                    overlap=box_iou(box,track['box'])
                    if overlap>=.3:pairs.append((overlap,i,obj_id))
        for _,i,obj_id in sorted(pairs,reverse=True):
            if i in used or obj_id in matched_tracks:continue
            detection=detections[i]
            used.add(i);matched_tracks.add(obj_id)
            self.tracks[obj_id].update(confidence=detection[5],last_detection_time=timestamp)
            visible[obj_id]['state']='yolo-confirmed'
            visible[obj_id]['detection']=tuple(detection)
        if run_detector:
            pending=[];pending_used=set()
            for i,detection in enumerate(detections):
                cls,*box,confidence=detection
                if i in used or confidence<self.seed_confidence or self.labels[cls] not in self.classes:
                    continue
                if any(box_iou(box,t['box'])>.40 for t in self.tracks.values()):continue
                candidates=[(box_iou(box,p['box']),j,p) for j,p in enumerate(self.pending)
                            if p['class_id']==cls and j not in pending_used]
                best=max(candidates,key=lambda x:x[0],default=(0,None,None))
                count=1
                if best[0]>=.4:
                    count=best[2]['count']+1;pending_used.add(best[1])
                pending.append(dict(class_id=cls,box=tuple(box),confidence=confidence,count=count,index=i))
            self.pending=pending
            eligible=[p for p in pending if p['count']>=self.seed_frames]
            while eligible and len(self.tracks)<self.max_objects:
                existing_classes={t['class_id'] for t in self.tracks.values()}
                eligible.sort(key=lambda p:(p['class_id'] in existing_classes,-p['confidence']))
                candidate=eligible.pop(0);obj_id=self.next_id;self.next_id+=1
                mask,score=self._aux('seed',obj_id,candidate['box'])
                if not self._valid_mask(mask,score,box=candidate['box']):
                    self._aux('remove',obj_id);continue
                self.tracks[obj_id]=dict(class_id=candidate['class_id'],box=mask_box(mask),
                                         confidence=candidate['confidence'],last_detection_time=timestamp,missed=0)
                visible[obj_id]=dict(mask=mask,object_score_logit=score,state='initialized',
                                    detection=tuple(detections[candidate['index']]))
                used.add(candidate['index']);self.pending.remove(candidate)
        output=[];tracking=[]
        for obj_id,view in visible.items():
            track=self.tracks[obj_id]
            output.append(view.get('detection',(track['class_id'],*track['box'],track['confidence'])))
            tracking.append(dict(id=obj_id,mask=view['mask'],state=view['state'],
                                 last_yolo_confidence=track['confidence'],
                                 unconfirmed_seconds=timestamp-track['last_detection_time'],
                                 fresh_detection='detection' in view,
                                 object_score_logit=view['object_score_logit']))
        for i,detection in enumerate(detections):
            if i in used:continue
            output.append(tuple(detection));tracking.append(dict(id=None,mask=None,state='yolo',fresh_detection=True))
        self._aux('prune');self.frame+=1
        return dict(detections=output[:128],tracking=tracking[:128],inference_ms=(time.monotonic()-started)*1000,
                    summary=dict(active=len(self.tracks),visible=len(visible),detector_ran=run_detector,
                                 reset=self.last_reset,**self._aux('statistics')))
