# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Optional EfficientTAM extension to the existing local worker protocol."""
import base64
import json
import struct

import cv2
import numpy as np

REQUEST_MAGIC=b'ETAMREQ\0'
RESPONSE_MAGIC=b'ETAMRES\0'
CAPTURE_TIME=struct.Struct('<d')
METADATA_SIZE=struct.Struct('<I')
MAX_METADATA=16*1024*1024


def encode_metadata(result):
    tracks=[]
    for original in result['tracking']:
        item={k:v for k,v in original.items() if k!='mask'}
        mask=original.get('mask')
        if mask is not None:
            ok,encoded=cv2.imencode('.png',np.asarray(mask,np.uint8)*255)
            if not ok:raise RuntimeError('mask PNG encode failed')
            item['mask_png']=base64.b64encode(encoded).decode('ascii')
        tracks.append(item)
    data=json.dumps(dict(tracks=tracks,summary=result['summary']),allow_nan=False).encode()
    if len(data)>MAX_METADATA:raise ValueError('tracking metadata too large')
    return data


def decode_metadata(data,width,height,count):
    if len(data)>MAX_METADATA:raise ValueError('tracking metadata too large')
    result=json.loads(data)
    if not isinstance(result,dict) or not isinstance(result.get('tracks'),list) or len(result['tracks'])!=count:
        raise ValueError('tracking mask/detection count mismatch')
    for item in result['tracks']:
        if not isinstance(item,dict):raise ValueError('invalid tracking entry')
        encoded=item.pop('mask_png',None)
        item['mask']=None
        if encoded is not None:
            mask=cv2.imdecode(np.frombuffer(base64.b64decode(encoded,validate=True),np.uint8),cv2.IMREAD_GRAYSCALE)
            if mask is None or mask.shape!=(height,width):
                raise ValueError('tracking mask/frame shape mismatch')
            item['mask']=mask!=0
    return result
