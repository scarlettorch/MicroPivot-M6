# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""RKNN Lite float NCHW inference for optional auxiliary models on RK3576."""
from contextlib import contextmanager
import os
from pathlib import Path
import sys
import numpy as np

@contextmanager
def native_logs_to_stderr():
    # RKNN native libraries may log to fd 1, reserved for worker frame protocols.
    sys.stdout.flush()
    saved=os.dup(1)
    try:
        os.dup2(2,1)
        yield
    finally:
        # Flush C stdio before restoring stdout as well.
        import ctypes
        ctypes.CDLL(None).fflush(None)
        os.dup2(saved,1);os.close(saved)

class RKNNFloat:
    def __init__(self,model):
        from rknnlite.api import RKNNLite
        self.runtime=RKNNLite(verbose=False)
        self.closed=False
        try:
            with native_logs_to_stderr():
                if self.runtime.load_rknn(str(model))!=0:raise RuntimeError('RKNN auxiliary load failed')
                if self.runtime.init_runtime(core_mask=RKNNLite.NPU_CORE_AUTO)!=0:
                    raise RuntimeError('RKNN auxiliary NPU initialization failed')
        except BaseException:
            self.close();raise

    def predict(self,tensor):
        if self.closed:raise RuntimeError('RKNN auxiliary is closed')
        with native_logs_to_stderr():
            # All packaged auxiliaries have convolutional NHWC runtime inputs.
            image=np.ascontiguousarray(np.asarray(tensor,dtype=np.float32).transpose(0,2,3,1))
            outputs=self.runtime.inference(inputs=[image],data_type=['float32'],data_format=['nhwc'])
        if not outputs or any(not np.isfinite(x).all() for x in outputs):
            raise RuntimeError('invalid NPU output')
        return outputs

    def close(self):
        if not self.closed:
            self.closed=True
            with native_logs_to_stderr():self.runtime.release()


def attach_tam_encoder(model,model_path):
    """Replace static image encoding only, retaining official CPU temporal state."""
    import torch
    position_path=Path(model_path).with_name('tam_encoder_position.npy')
    position=torch.from_numpy(np.load(position_path)).float()
    if tuple(position.shape)!=(1,256,32,32):raise ValueError('invalid TAM positional encoding')
    runtime=RKNNFloat(model_path)
    class Adapter(torch.nn.Module):
        def forward(self,image):
            if tuple(image.shape)!=(1,3,512,512):raise ValueError('TAM NPU expects one 512x512 image')
            outputs=runtime.predict(image.detach().cpu().numpy())
            features=torch.from_numpy(np.asarray(outputs[0],np.float32).copy()).reshape(1,256,32,32)
            return dict(vision_features=features,vision_pos_enc=[position],backbone_fpn=[features])
    model.image_encoder=Adapter()
    return runtime
