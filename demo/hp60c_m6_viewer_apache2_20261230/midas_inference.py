# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Optional ONNX CPU / RKNN NPU inference, isolated from the viewer."""
import argparse
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from contextlib import nullcontext
from runtime_shutdown import WorkerSignals

import cv2
import numpy as np

HEADER = struct.Struct('<8sIII')
REQUEST = b'MIDREQ01'
RESPONSE = b'MIDRES01'
READY = b'MIDREADY'


class MidasONNX:
    def __init__(self, model, threads=4):
        import onnxruntime as ort
        cv2.setNumThreads(1)
        options = ort.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(model), options, providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0]
        if self.input.shape != [1, 3, 256, 256]:
            raise ValueError('expected official MiDaS v2.1 small ONNX [1,3,256,256]')

    def infer(self,tensor):
        return self.session.run(None, {self.input.name: tensor})[0]

    def predict(self, bgr):
        # The exported ONNX has a fixed square input. ImageNet RGB normalization;
        # resize directly to 256x256 and restore output to source coordinates.
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB).astype(np.float32)/255.
        rgb = cv2.resize(rgb, (256, 256), interpolation=cv2.INTER_CUBIC)
        rgb = (rgb - np.array([.485, .456, .406], np.float32))/np.array([.229, .224, .225], np.float32)
        tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])
        out = np.asarray(self.infer(tensor)).squeeze()
        if out.ndim != 2 or not np.isfinite(out).all():
            raise ValueError('invalid MiDaS output')
        return cv2.resize(out, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_CUBIC).astype('<f4')

    def close(self):
        pass


class MidasRKNN(MidasONNX):
    def __init__(self,model,threads=4):
        from npu_aux import RKNNFloat
        cv2.setNumThreads(1)
        self.runtime=RKNNFloat(model)

    def infer(self,tensor):
        return self.runtime.predict(tensor)[0]

    def close(self):
        self.runtime.close()


class MidasProcess:
    """Bounded I/O and explicit shutdown; failure can fall back to RGB/IR."""
    def __init__(self, python, model, threads=4, timeout=15., cancel=None):
        self.timeout = timeout
        self.cancel = cancel or threading.Event()
        self.close_lock = threading.Lock()
        self.process = subprocess.Popen([python, str(Path(__file__).resolve()), '--worker',
                                         '--model', str(model), '--threads', str(threads)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0,
                                        env={**os.environ, 'PYTHONNOUSERSITE': '1'},
                                        start_new_session=True)
        os.set_blocking(self.process.stdin.fileno(), False)
        os.set_blocking(self.process.stdout.fileno(), False)
        try:
            if self._read(len(READY), time.monotonic()+30) != READY:
                raise RuntimeError('invalid MiDaS readiness response')
        except BaseException:
            self.close()
            raise

    def _read(self, size, deadline):
        result = bytearray()
        fd = self.process.stdout.fileno()
        while len(result) < size:
            if self.cancel.is_set():
                raise RuntimeError('MiDaS cancelled')
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('MiDaS response timeout')
            if not select.select([fd], [], [], min(.2, remaining))[0]:
                continue
            data = os.read(fd, min(size-len(result), 262144))
            if not data:
                raise RuntimeError('MiDaS worker exited')
            result.extend(data)
        return bytes(result)

    def predict(self, image):
        h, w = image.shape[:2]
        payload = image.tobytes()
        data = memoryview(HEADER.pack(REQUEST, w, h, len(payload)) + payload)
        deadline = time.monotonic()+self.timeout
        fd = self.process.stdin.fileno()
        while len(data):
            if self.cancel.is_set():
                raise RuntimeError('MiDaS cancelled')
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('MiDaS request timeout')
            if not select.select([], [fd], [], min(.2, remaining))[1]:
                continue
            n = os.write(fd, data[:65536])
            data = data[n:]
        magic, rw, rh, size = HEADER.unpack(self._read(HEADER.size, deadline))
        if magic != RESPONSE or (rw, rh) != (w, h) or size != w*h*4:
            raise ValueError('invalid MiDaS response')
        return np.frombuffer(self._read(size, deadline), '<f4').reshape(h, w).copy()

    def close(self):
        with self.close_lock:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=1)
            for pipe in (self.process.stdin, self.process.stdout):
                if pipe and not pipe.closed:
                    pipe.close()


def read_exact(pipe, size):
    result = bytearray()
    while len(result) < size:
        block = pipe.read(size-len(result))
        if not block:
            if result:
                raise EOFError('truncated MiDaS request')
            return None
        result.extend(block)
    return bytes(result)


def main(stop=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker', action='store_true')
    parser.add_argument('--model', required=True)
    parser.add_argument('--threads', type=int, default=4)
    args = parser.parse_args()
    model=None
    try:
        with stop.defer() if stop else nullcontext():
            model = (MidasRKNN if args.model.lower().endswith('.rknn') else MidasONNX)(args.model, args.threads)
        serve(model,stop)
    finally:
        with stop.defer() if stop else nullcontext():
            if model is not None:model.close()


def serve(model,stop=None):
    inp, out = sys.stdin.buffer, sys.stdout.buffer
    out.write(READY); out.flush()
    while True:
        header = read_exact(inp, HEADER.size)
        if header is None:
            return
        magic, w, h, size = HEADER.unpack(header)
        if magic != REQUEST or not (0 < w <= 4096 and 0 < h <= 4096) or size != w*h*3:
            raise ValueError('invalid MiDaS request')
        payload = read_exact(inp, size)
        if payload is None:
            raise EOFError('missing MiDaS image')
        with stop.defer() if stop else nullcontext():
            prediction = model.predict(np.frombuffer(payload, np.uint8).reshape(h, w, 3))
        payload = prediction.tobytes()
        out.write(HEADER.pack(RESPONSE, w, h, len(payload))); out.write(payload); out.flush()


if __name__ == '__main__':
    try:
        with WorkerSignals() as stop:main(stop)
    except (KeyboardInterrupt, BrokenPipeError):
        pass
