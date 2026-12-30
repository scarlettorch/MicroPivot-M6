#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Display HP60C RGB/depth streams with optional RKNN YOLO11 detection."""

import os
import sys


# Ubuntu's cv2 is compatible with the system NumPy, while this machine has an
# incompatible NumPy 2.x in the user site-packages directory.
if os.environ.get("PYTHONNOUSERSITE") != "1":
    env = os.environ.copy()
    env["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], env)

import argparse
from collections import deque
from functools import lru_cache
import queue
import shutil
import signal
import struct
import subprocess
import threading
import time

import cv2
import numpy as np

from rgb_outline import estimate_outline
from rgb_metrology import RGBMetrology, load_dimensions, load_rgb_calibration
import tracking_protocol
from camera_exposure import (add_exposure_arguments,validate_exposure_arguments,
                             configure_rgb_exposure,ExposureError)
from midas_metric import stable_hardware_depth, align_inverse_depth, object_distance, distance_text
from runtime_shutdown import ViewerSession
from tam_distance import estimate_tam_rgb, masked_cloud
from center_distance import central_depth
from rgb_distance_fallbacks import box_distance, RGBDistanceTracker
from size_prior import physical_size_check


SOI = b"\xff\xd8\xff"
EOI = b"\xff\xd9"
COMPOSITE_PREFIX_SIZE = 2560
DEPTH_HEADER_SIZE = 512
DEPTH_WIDTH = 640
DEPTH_HEIGHT = 480
DEPTH_BYTES = DEPTH_WIDTH * DEPTH_HEIGHT * 2
SDK_HEADER = struct.Struct("<8sIIII")
SDK_CALIBRATION = struct.Struct("<30f")
YOLO_REQUEST_HEADER = struct.Struct("<8sIIII")
YOLO_RESPONSE_HEADER = struct.Struct("<8sIIIII")
YOLO_DETECTION = struct.Struct("<iiiiif")
YOLO_REQUEST_MAGIC = b"Y11REQ\0\0"
YOLO_RESPONSE_MAGIC = b"Y11RES\0\0"
VIEWER_REVISION = "rgb-distance-v10-m6-usb"


def on_off(value):
    normalized = value.lower()
    if normalized == "on":
        return True
    if normalized == "off":
        return False
    raise argparse.ArgumentTypeError("expected 'on' or 'off'")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="Preview the RGB image embedded in an HP60C composite UVC stream."
    )
    parser.add_argument("--device", default="/dev/video0", help="V4L2 capture device")
    parser.add_argument("--backend", choices=("sdk", "raw"), default="sdk")
    parser.add_argument(
        "--bridge",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "hp60c_sdk_bridge"),
    )
    parser.add_argument(
        "--config",
        default=os.path.join(
            os.path.dirname(os.path.abspath(__file__)),
            "vendor/configurationfiles/hp60c_v2_00_20230704_configEncrypt.json",
        ),
    )
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=642)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument('--headless', type=on_off, default=False, metavar='{on,off}',
                        help='process without display; optional telemetry is served by the M6 application')
    parser.add_argument('--telemetry-dir', help='atomic JPEG and chip1/chip2 camera-position output directory')
    parser.add_argument('--robot-position-source', choices=('tof_then_rgb', 'rgb', 'tof'), default='tof_then_rgb',
                        help='chip position source: valid ToF first, RGB fallback by default')
    add_exposure_arguments(parser)
    parser.add_argument("--depth-min", type=int, default=200, help="Nearest depth shown, in mm")
    parser.add_argument("--depth-max", type=int, default=4000, help="Farthest accepted depth, in mm")
    parser.add_argument(
        "--snapshot-dir", default=".", help="Directory used when the s key is pressed"
    )
    base_dir = os.path.dirname(os.path.abspath(__file__))
    parser.add_argument(
        "--yolo-rgb",
        type=on_off,
        choices=(True, False),
        default=True,
        metavar="{on,off}",
        help="run and draw YOLO11 detections on RGB frames (default: on)",
    )
    parser.add_argument(
        "--yolo-depth",
        type=on_off,
        choices=(True, False),
        default=False,
        metavar="{on,off}",
        help="run and draw YOLO11 detections on colorized depth frames (default: off)",
    )
    parser.add_argument(
        "--yolo-worker", default=os.path.join(base_dir, "yolo11_rknn_worker")
    )
    parser.add_argument(
        "--yolo-model",
        default=os.path.join(base_dir, "model/pcb_yolo11n_rk3576_i8.rknn"),
    )
    parser.add_argument(
        "--yolo-labels",
        default=os.path.join(base_dir, "model/pcb_labels.txt"),
    )
    parser.add_argument("--yolo-confidence", type=float, default=0.25)
    parser.add_argument("--yolo-nms", type=float, default=0.45)
    runtime_dir=os.path.abspath(os.path.join(base_dir,'../efficienttam_runtime'))
    parser.add_argument('--tracker',choices=('none','efficienttam'),default='none',
                        help='optional auxiliary masks/short missed-detection tracking; YOLO remains primary')
    parser.add_argument('--tracking-python',default=os.path.join(runtime_dir,'venv/bin/python'))
    parser.add_argument('--track-repository',default=os.path.join(runtime_dir,'EfficientTAM'))
    parser.add_argument('--track-checkpoint',default=os.path.join(runtime_dir,'efficienttam_ti_512x512.pt'))
    parser.add_argument('--track-encoder-rknn',default='',help='optional EfficientTAM static image encoder on RK3576 NPU; temporal decoder stays CPU')
    parser.add_argument('--track-seed-confidence',type=float,default=.75)
    parser.add_argument('--track-max-objects',type=int,default=4)
    parser.add_argument('--track-max-unconfirmed',type=float,default=2.,
                        help='maximum capture seconds of auxiliary tracking without current YOLO confirmation')
    parser.add_argument('--track-max-gap',type=float,default=5.)
    parser.add_argument('--track-threads',type=int,default=4)
    parser.add_argument('--track-classes',default='',help='comma-separated class names; empty means all classes')
    midas_dir = os.path.abspath(os.path.join(base_dir, '../midas_runtime'))
    parser.add_argument('--midas', type=on_off, default=False, metavar='{on,off}',
                        help='optional current-frame IR-calibrated MiDaS distance (default: off; ONNX CPU or RKNN NPU)')
    parser.add_argument('--midas-model', default=os.path.join(midas_dir, 'model-small.onnx'))
    parser.add_argument('--midas-python', default=os.path.join(midas_dir, 'venv/bin/python'))
    parser.add_argument('--midas-threads', type=int, default=4)
    parser.add_argument('--midas-max-error', type=float, default=.10,
                        help='maximum relative IR holdout error; this is not target accuracy')
    parser.add_argument('--midas-extrapolation', type=float, default=2.,
                        help='maximum distance factor outside accepted IR anchor range (1 disables extrapolation)')
    parser.add_argument("--rgb-outline", type=on_off, default=True, metavar="{on,off}",
                        help="draw estimated RGB object boundaries in cyan (default: on)")
    parser.add_argument("--rgb-outline-method", choices=("auto", "edges", "grabcut"), default="auto")
    parser.add_argument("--rgb-outline-max-size", type=int, default=256,
                        help="maximum crop dimension for contour estimation")
    parser.add_argument("--rgb-distance", type=on_off, default=True, metavar="{on,off}",
                        help="estimate RGB optical-axis distance from known physical dimensions")
    parser.add_argument('--rgb-distance-on-image', type=on_off, default=False, metavar='{on,off}',
                        help='also show chip1/chip2 RGB distance directly beside each image label')
    parser.add_argument("--measurement-panel", type=on_off, default=True, metavar="{on,off}",
        help="show RGB/IR distances in a separate panel without overlapping labels")
    parser.add_argument("--rgb-rough-distance", type=on_off, default=True, metavar="{on,off}",
                        help="allow explicitly marked near-frontal size estimates when chip pose fails")
    parser.add_argument("--rgb-width-distance", type=on_off, default=True, metavar="{on,off}",
                        help="allow conditional distance from two observed body sides; also requires --rgb-rough-distance on")
    parser.add_argument("--rgb-pcb-center-distance", type=on_off, default=True, metavar="{on,off}",
                        help="conditional chip-center distance from a reliable enclosing PCB plane; mounting is ASSUMED")
    parser.add_argument('--rgb-box-distance', type=on_off, default=True, metavar='{on,off}',
                        help='last-resort detector-box scale, explicitly ROUGH and near-frontal assumed')
    parser.add_argument('--rgb-box-reference', choices=('auto', 'body', 'including_pins'), default='auto',
                        help='physical extent represented by detector boxes; auto retains body/pin ambiguity')
    parser.add_argument('--rgb-temporal-distance', type=on_off, default=True, metavar='{on,off}',
                        help='short-lived optical-flow/PnP distance from a recent reliable RGB pose; no neural tracker')
    parser.add_argument('--rgb-temporal-max-age', type=float, default=2.,
                        help='maximum capture seconds since independent RGB reference, default 2')
    parser.add_argument('--rgb-temporal-max-gap', type=float, default=1.,
                        help='maximum capture seconds between tracked frames, default 1')
    parser.add_argument("--object-dimensions", default=os.path.join(base_dir, "model/object_dimensions.json"))
    parser.add_argument("--rgb-calibration", help="override RGB intrinsics with a calibrated JSON file")
    parser.add_argument("--rgb-min-edge-px", type=float, default=8)
    parser.add_argument("--rgb-board-features", type=on_off, default=True, metavar="{on,off}",
                        help="use known PCB texture if visible four-edge measurement fails")
    parser.add_argument("--rgb-reference-dir", default=os.path.join(base_dir,"model/rgb_references"))
    parser.add_argument("--rgb-max-reprojection-px", type=float, default=1.5)
    parser.add_argument("--size-filter", choices=("off", "warn", "filter"), default="warn",
                        help="independent size check; filter suppresses only reliable IR depth size mismatches")
    parser.add_argument("--size-tolerance", type=float, default=.40,
                        help="relative side-length tolerance plus 1 mm localization margin")
    parser.add_argument('--physical-size-gate', choices=('off', 'warn', 'filter'), default='off',
                        help='independent ToF / configured working-range physical extent check')
    parser.add_argument('--working-distance-min-mm', type=float,
                        help='known nearest optical-axis working distance; requires matching maximum')
    parser.add_argument('--working-distance-max-mm', type=float,
                        help='known farthest optical-axis working distance; no automatic assumption from missing ToF')
    parser.add_argument("--pcb-clearance-mm", type=float, default=2.0,
                        help="assumed maximum extra chip clearance above PCB; PCB checks only warn")
    parser.add_argument(
        "--depth-fusion",
        type=on_off,
        choices=(True, False),
        default=True,
        metavar="{on,off}",
        help="fuse registered depth into RGB detections (default: on)",
    )
    parser.add_argument(
        "--extrinsics-direction",
        choices=("depth-to-rgb", "rgb-to-depth"),
        default="depth-to-rgb",
        help="direction represented by the SDK R/T calibration",
    )
    parser.add_argument("--fusion-sample-step", type=int, default=4)
    parser.add_argument("--fusion-roi-scale", type=float, default=0.65)
    parser.add_argument("--fusion-min-points", type=int, default=60)
    parser.add_argument("--fusion-distance-min-points", type=int, default=5,
                        help="minimum central depth samples for distance only")
    parser.add_argument("--fusion-center-distance", type=on_off, default=True, metavar="{on,off}",
                        help="retry failed IR measurements with dense current-frame center samples")
    parser.add_argument("--fusion-depth-band-mm", type=float, default=250.0)
    parser.add_argument("--fusion-plane-error-mm", type=float, default=25.0)
    parser.add_argument(
        "--fusion-debug-overlay",
        type=on_off,
        choices=(True, False),
        default=False,
        metavar="{on,off}",
        help="overlay registered depth samples on RGB for calibration checks",
    )
    return validate_exposure_arguments(parser,parser.parse_args(argv))


class SDKFramePairer:
    """Only pair images enclosed in one bridge callback (packets 4 and 5)."""

    def __init__(self):
        self.active = False
        self.rgb = None
        self.depth = None

    def push(self, frame_type, image=None):
        if frame_type == 4:
            self.active = True
            self.rgb = self.depth = None
        elif self.active and frame_type == 1:
            self.rgb = image
        elif self.active and frame_type == 2:
            self.depth = image
        elif frame_type == 5:
            pair = (self.rgb, self.depth) if self.active and self.rgb is not None else None
            self.active = False
            self.rgb = self.depth = None
            return pair
        return None


def start_capture(args):
    command = [
        "v4l2-ctl",
        "-d",
        args.device,
        f"--set-fmt-video=width={args.width},height={args.height},pixelformat=MJPG",
        f"--set-parm={args.fps}",
        "--stream-mmap=4",
        "--stream-to=-",
    ]
    return subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0, start_new_session=True)


def start_sdk(args):
    configure_rgb_exposure(args)
    read_fd, write_fd = os.pipe()
    try:
        process = subprocess.Popen(
            [args.bridge, args.config, str(write_fd)],
            pass_fds=(write_fd,), start_new_session=True,
        )
    except BaseException:
        os.close(read_fd)
        raise
    finally:
        os.close(write_fd)
    return process, os.fdopen(read_fd, "rb", buffering=0)


def read_exact(pipe, size):
    data = bytearray()
    while len(data) < size:
        chunk = pipe.read(size - len(data))
        if not chunk:
            return None
        data.extend(chunk)
    return bytes(data)


class AsyncYolo:
    def __init__(
        self, name, stream_id, worker_path, model_path, confidence, nms, label_count,tracking_options=None,
        midas_options=None, isolate_process=True, log_stream=None
    ):
        self.name = name
        self.stream_id = stream_id
        self.tracking_options=tracking_options
        self.midas_options = midas_options
        self.midas_process = None
        self.midas_error = None
        self.isolate_process = isolate_process
        self.log_stream = log_stream or sys.stdout
        self.closing = threading.Event()
        command=[worker_path,model_path,str(confidence),str(nms),str(label_count)]
        worker_env=None
        if tracking_options is not None:
            opts=tracking_options
            command=[opts['python'],os.path.join(os.path.dirname(__file__),'hp60c_efficienttam_worker.py'),
                     '--yolo-model',model_path,'--yolo-worker',worker_path,
                     '--labels',opts['labels'],'--confidence',str(confidence),'--nms',str(nms)]
            for key in ('repository','checkpoint','seed-confidence','max-objects','max-unconfirmed','max-gap','threads','classes'):
                command.extend(['--'+key,str(opts[key])])
            if opts.get('encoder-rknn'):
                command.extend(['--encoder-rknn',opts['encoder-rknn']])
            worker_env=os.environ.copy()
            worker_env['TMPDIR']=os.path.join(os.path.dirname(os.path.abspath(__file__)),'.work/tmp')
            os.makedirs(worker_env['TMPDIR'],exist_ok=True)
        self.process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            bufsize=0,
            env=worker_env,
            start_new_session=isolate_process,
        )
        self.pending = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.latest = None
        self.error = None
        self.reported_first_result = False
        self.completed = deque(maxlen=60)
        self.next_sequence = 0
        self.thread = threading.Thread(target=self._run, name=f"yolo-{name}", daemon=True)
        self.thread.start()

    def submit(self, image, context=None, captured_at=None):
        if self.closing.is_set():
            return
        self.next_sequence += 1
        frame = image.copy()
        item = (self.next_sequence, frame, context,time.monotonic() if captured_at is None else float(captured_at))
        try:
            self.pending.put_nowait(item)
            return
        except queue.Full:
            pass
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending.put_nowait(item)
        except queue.Full:
            pass

    def _run(self):
        try:
            if self.midas_options is not None:
                try:
                    from midas_inference import MidasProcess
                    self.midas_process = MidasProcess(**self.midas_options, cancel=self.closing)
                    if self.closing.is_set():
                        return
                    print(f'MiDaS {"NPU" if str(self.midas_options["model"]).lower().endswith(".rknn") else "CPU"} worker ready; current paired frame only; auxiliary distances', file=self.log_stream, flush=True)
                except Exception as exc:
                    if self.closing.is_set():
                        return
                    self.midas_error = f'worker unavailable: {type(exc).__name__}'
                    print(f'MiDaS disabled; RGB/IR continues: {exc}', file=sys.stderr, flush=True)
            while True:
                item = self.pending.get()
                if item is None or self.closing.is_set():
                    return
                sequence, image, context,captured_at = item
                height, width = image.shape[:2]
                payload = image.tobytes()
                header = YOLO_REQUEST_HEADER.pack(
                    tracking_protocol.REQUEST_MAGIC if self.tracking_options is not None else YOLO_REQUEST_MAGIC,
                    self.stream_id,
                    width,
                    height,
                    len(payload),
                )
                self.process.stdin.write(header)
                if self.tracking_options is not None:
                    self.process.stdin.write(tracking_protocol.CAPTURE_TIME.pack(captured_at))
                self.process.stdin.write(payload)
                self.process.stdin.flush()

                raw_header = read_exact(self.process.stdout, YOLO_RESPONSE_HEADER.size)
                if raw_header is None:
                    raise RuntimeError(
                        f"worker exited with code {self.process.poll()}"
                    )
                magic, stream_id, result_width, result_height, count, inference_us = (
                    YOLO_RESPONSE_HEADER.unpack(raw_header)
                )
                if (
                    magic != (tracking_protocol.RESPONSE_MAGIC if self.tracking_options is not None else YOLO_RESPONSE_MAGIC)
                    or stream_id != self.stream_id
                    or result_width!=width or result_height!=height
                    or count > 128
                ):
                    raise RuntimeError("invalid response from YOLO worker")

                detections = []
                for _ in range(count):
                    raw_detection = read_exact(self.process.stdout, YOLO_DETECTION.size)
                    if raw_detection is None:
                        raise RuntimeError("truncated response from YOLO worker")
                    detections.append(YOLO_DETECTION.unpack(raw_detection))

                tracking=None;tracking_summary=None
                if self.tracking_options is not None:
                    raw_size=read_exact(self.process.stdout,tracking_protocol.METADATA_SIZE.size)
                    if raw_size is None:raise RuntimeError('truncated tracking metadata header')
                    size=tracking_protocol.METADATA_SIZE.unpack(raw_size)[0]
                    if size>tracking_protocol.MAX_METADATA:raise RuntimeError('tracking metadata too large')
                    data=read_exact(self.process.stdout,size)
                    if data is None:raise RuntimeError('truncated tracking metadata')
                    metadata=tracking_protocol.decode_metadata(data,width,height,count)
                    tracking=metadata['tracks'];tracking_summary=metadata.get('summary')

                relative_depth = None
                midas_ms = None
                if self.midas_process is not None and not self.closing.is_set():
                    began = time.monotonic()
                    try:
                        relative_depth = self.midas_process.predict(image)
                        midas_ms = (time.monotonic()-began)*1000
                    except Exception as exc:
                        if self.closing.is_set():
                            return
                        self.midas_error = f'worker failed: {type(exc).__name__}'
                        print(f'MiDaS disabled; RGB/IR continues: {exc}', file=sys.stderr, flush=True)
                        self.midas_process.close()
                        self.midas_process = None
                if self.closing.is_set():
                    return
                now = time.monotonic()
                self.completed.append(now)
                fps = 0.0
                if len(self.completed) > 1:
                    fps = (len(self.completed) - 1) / (
                        self.completed[-1] - self.completed[0]
                    )
                with self.lock:
                    self.latest = {
                        "detections": detections,
                        "width": result_width,
                        "height": result_height,
                        "inference_ms": inference_us / 1000.0,
                        "fps": fps,
                        "sequence": sequence,
                        "captured_at": captured_at,
                        "source": image,
                        "context": context,
                        "tracking": tracking,
                        "tracking_summary":tracking_summary,
                        "relative_depth": relative_depth,
                        "midas_ms": midas_ms,
                        "midas_error": self.midas_error,
                    }
                if not self.reported_first_result:
                    print(
                        f"{self.name} YOLO first result: {len(detections)} objects, "
                        f"{inference_us / 1000.0:.1f} ms",
                        file=self.log_stream,
                        flush=True,
                    )
                    self.reported_first_result = True
        except (BrokenPipeError, OSError, RuntimeError,ValueError,EOFError,cv2.error) as exc:
            if not self.closing.is_set():
                with self.lock:
                    self.error = f"{self.name} YOLO worker: {exc}"
        finally:
            if self.midas_process is not None:
                self.midas_process.close()

    def result(self):
        with self.lock:
            return self.latest, self.error

    def close(self):
        self.closing.set()
        try:
            while True:
                self.pending.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending.put_nowait(None)
        except queue.Full:
            pass
        if self.process.poll() is None:
            # Let the tracking worker close its nested YOLO itself. Signalling
            # the whole group first kills YOLO while TAM is still finishing.
            self.process.terminate()
        self.thread.join(timeout=2)
        # Startup may have completed while close() waited for the thread.
        if self.midas_process is not None:
            self.midas_process.close()
        if self.process.poll() is None:
            try:
                self.process.wait(timeout=6 if self.tracking_options is not None else 2)
            except subprocess.TimeoutExpired:
                if self.isolate_process:
                    try:
                        os.killpg(self.process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                else:
                    self.process.kill()
                self.process.wait(timeout=2)
        self.thread.join(timeout=2)
        for pipe in (self.process.stdin, self.process.stdout):
            if pipe is not None and not pipe.closed:
                pipe.close()
        if self.thread.is_alive():
            raise RuntimeError(f'{self.name} worker thread did not exit')


def load_labels(path):
    with open(path, encoding="utf-8") as label_file:
        return [line.strip() for line in label_file if line.strip()]


def class_color(class_id):
    palette = ((60, 210, 60), (0, 190, 255), (220, 80, 210), (255, 210, 100))
    if 0 <= class_id < len(palette):
        return palette[class_id]
    return (
        40 + (class_id * 67) % 216,
        40 + (class_id * 131) % 216,
        40 + (class_id * 193) % 216,
    )


def draw_status(image, text, y, color=(0, 255, 0)):
    scale = .58
    text_width = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2)[0][0]
    if text_width > image.shape[1] - 24:
        scale *= (image.shape[1] - 24) / max(1, text_width)
    (width, height), baseline = cv2.getTextSize(
        text, cv2.FONT_HERSHEY_SIMPLEX, scale, 2
    )
    cv2.rectangle(image, (7, y - height - 6), (15 + width, y + baseline + 3), (0, 0, 0), -1)
    cv2.putText(
        image,
        text,
        (11, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        2,
        cv2.LINE_AA,
    )


def draw_rgb_outlines(image, result, args, labels=None):
    if not getattr(args, "rgb_outline", False) or result is None:
        return
    source = result.get("source", image).copy()
    for class_id, left, top, right, bottom, _ in result["detections"]:
        label = labels[class_id] if labels and 0 <= class_id < len(labels) else None
        outline = estimate_outline(source, (left, top, right, bottom),
                                   getattr(args, "rgb_outline_method", "auto"),
                                   getattr(args, "rgb_outline_max_size", 256), label)
        if outline is not None:
            cv2.polylines(image, [outline["contour"]], True, (255, 255, 0), 2, cv2.LINE_AA)


def draw_yolo(image, result, labels, name, args=None):
    if name == "RGB" and args is not None:
        return draw_fused_yolo(image, result, labels, None, args)
    if result is None:
        draw_status(image, f"{name} YOLO warming up", 54, (0, 215, 255))
        return

    for class_id, left, top, right, bottom, confidence in result["detections"]:
        left = max(0, min(int(left), image.shape[1] - 1))
        top = max(0, min(int(top), image.shape[0] - 1))
        right = max(left + 1, min(int(right), image.shape[1] - 1))
        bottom = max(top + 1, min(int(bottom), image.shape[0] - 1))
        color = class_color(class_id)
        label = labels[class_id] if 0 <= class_id < len(labels) else f"class {class_id}"
        text = f"{label} {confidence:.2f}"
        cv2.rectangle(image, (left, top), (right, bottom), color, 2)
        (text_width, text_height), baseline = cv2.getTextSize(
            text, cv2.FONT_HERSHEY_SIMPLEX, 0.52, 1
        )
        text_top = max(0, top - text_height - baseline - 6)
        cv2.rectangle(
            image,
            (left, text_top),
            (min(image.shape[1] - 1, left + text_width + 8), top),
            color,
            -1,
        )
        cv2.putText(
            image,
            text,
            (left + 4, max(text_height + 1, top - baseline - 3)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (0, 0, 0),
            1,
            cv2.LINE_AA,
        )

    draw_status(
        image,
        f"{name} YOLO {result['inference_ms']:.1f} ms  {result['fps']:.1f} fps  "
        f"objects {len(result['detections'])}",
        54,
    )


def draw_detection_label(image, lines, left, top, color):
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.48
    thickness = 1
    line_height = 19
    widths = [cv2.getTextSize(line, font, scale, thickness)[0][0] for line in lines]
    box_width = min(image.shape[1], max(widths, default=0) + 8)
    left = min(left, image.shape[1] - box_width)
    box_height = line_height * len(lines) + 4
    box_top = top - box_height if top >= box_height else top
    box_bottom = min(image.shape[0] - 1, box_top + box_height)
    cv2.rectangle(
        image,
        (left, box_top),
        (min(image.shape[1] - 1, left + box_width), box_bottom),
        color,
        -1,
    )
    for index, line in enumerate(lines):
        baseline_y = min(box_bottom - 4, box_top + 16 + index * line_height)
        cv2.putText(
            image,
            line,
            (left + 4, baseline_y),
            font,
            scale,
            (0, 0, 0),
            thickness,
            cv2.LINE_AA,
        )


def analyze_rgb(result, labels, fusion, args):
    """Measure on the clean image paired with this inference, never on overlays."""
    source = result["source"]
    metrology = getattr(args, "rgb_metrology", None)
    depth = result.get("context")
    pixels, points = (fusion.registered_cloud(depth, source.shape)
                      if depth is not None and fusion is not None else (None, None))
    relative = result.get('relative_depth')
    midas_alignment = dict(valid=False, reason=result.get('midas_error') or 'waiting for MiDaS')
    if getattr(args, 'midas', False) and relative is not None:
        if relative.shape != source.shape[:2]:
            midas_alignment = dict(valid=False, reason='relative depth shape mismatch')
        else:
            anchors, cloud = (fusion.registered_cloud(stable_hardware_depth(depth), source.shape)
                              if depth is not None and fusion is not None else (None, None))
            midas_alignment = align_inverse_depth(relative, anchors, cloud,
                                                  getattr(args, 'midas_max_error', .10))
    if getattr(args, 'midas', False):
        args.midas_status = midas_alignment['reason']
        args.midas_ms = result.get('midas_ms')
    objects = []
    dense_cloud = None
    tracking_entries=result.get('tracking') or []
    for detection_index,detection in enumerate(result["detections"]):
        class_id, left, top, right, bottom, confidence = detection
        if confidence <= getattr(args, 'yolo_confidence', 0.):
            continue
        label = labels[class_id] if 0 <= class_id < len(labels) else f"class {class_id}"
        box = (left, top, right, bottom)
        tracking=tracking_entries[detection_index] if detection_index<len(tracking_entries) else None
        mask=tracking.get('mask') if tracking is not None else None
        if mask is not None and mask.shape!=source.shape[:2]:
            raise ValueError('tracking mask does not match inference source')
        auxiliary_only=tracking is not None and tracking.get('id') is not None and not tracking.get('fresh_detection',False)
        needs_outline = (getattr(args, "rgb_outline", False) or metrology is not None)
        outline = (estimate_outline(source, box, getattr(args, "rgb_outline_method", "auto"),
                                    getattr(args, "rgb_outline_max_size", 256), label,
                                    allow_auto_grabcut=not (getattr(args, 'live_preview', False)
                                                           and label.startswith('board')))
                   if needs_outline else None)
        if auxiliary_only:
            pose=dict(valid=False,reason='current YOLO confirmation unavailable',corners=None)
        else:
            pose = (metrology.estimate(source, box, outline, label,confidence=confidence) if metrology is not None
                    else dict(valid=False, reason="RGB calibration unavailable", corners=None))
        contour = pose.get("corners")
        # Baseline RGB/IR and MiDaS must never silently consume a TAM mask.
        measurement = (fusion.measure(pixels, points, box, contour=contour)
                       if points is not None and not auxiliary_only else None)
        if (measurement is None and not auxiliary_only and depth is not None
                and isinstance(fusion, DepthFusion) and getattr(args, 'fusion_center_distance', True)):
            # A 4-pixel global grid can miss a small chip entirely. Project
            # dense depth once per inference, only if a detection needs it.
            if dense_cloud is None:
                dense_cloud = fusion.registered_cloud(depth, source.shape, sample_step=1)
            measurement = central_depth(*dense_cloud, box,
                min_points=fusion.args.fusion_distance_min_points, contour=contour)
        tam_pose = estimate_tam_rgb(metrology, source, box, label, confidence, tracking)
        tam_pixels, tam_points = masked_cloud(pixels, points, mask, source.shape)
        tam_depth = (fusion.measure(tam_pixels, tam_points, box, contour=tam_pose.get('corners'))
                     if tam_points is not None else None)
        auxiliary = None
        if getattr(args, 'midas', False):
            if auxiliary_only:
                auxiliary = dict(valid=False, reason='current YOLO confirmation unavailable')
            elif not midas_alignment['valid']:
                auxiliary = dict(valid=False, reason=midas_alignment['reason'])
            else:
                auxiliary = object_distance(relative, midas_alignment, box,
                    contour=contour if contour is not None else
                    (outline['contour'] if outline is not None else None),
                    extrapolation=getattr(args, 'midas_extrapolation', 2.))
                if auxiliary.get('valid') and pose.get('valid'):
                    auxiliary['geometry_conflict'] = abs(auxiliary['distance_m']/pose['distance_m']-1) > .25
                if auxiliary.get('valid') and measurement is not None:
                    auxiliary['ir_conflict'] = abs(auxiliary['distance_m']/measurement['distance_m']-1) > .20
        objects.append(dict(detection=detection, label=label, confidence=confidence,
                            outline=outline, pose=pose, depth=measurement,tracking=tracking,
                            midas=auxiliary, tam_rgb=tam_pose, tam_depth=tam_depth))
    boards = [obj for obj in objects if obj["label"].startswith("board")]
    # Check board references first; chips must not borrow a rejected board's scale.
    for obj in sorted(objects, key=lambda obj: not obj["label"].startswith("board")):
        check = dict(status="unchecked", source=None, trusted=False, dimensions_mm=None)
        if metrology is not None and getattr(args, "size_filter", "off") != "off":
            check = metrology.check_size(obj["label"], obj["pose"], obj["depth"], source.shape,
                                         getattr(args, "size_tolerance", .40), boards,
                                         clearance_mm=getattr(args, "pcb_clearance_mm", 2.0))
        obj["size_check"] = check
        obj["rejected"] = (getattr(args, "size_filter", "off") == "filter" and
                           check["trusted"] and check["status"] == "mismatch")
        gate = getattr(args, 'physical_size_gate', 'off')
        if gate != 'off' and isinstance(metrology, RGBMetrology):
            near, far = getattr(args, 'working_distance_min_mm', None), getattr(args, 'working_distance_max_mm', None)
            prior = physical_size_check(metrology, obj['label'], obj['detection'][1:5], source.shape,
                obj['depth'], obj['pose'], (near, far) if near is not None and far is not None else None,
                getattr(args, 'size_tolerance', .40))
            obj['physical_prior'] = prior
            if gate == 'filter' and prior['trusted'] and prior['status'] == 'mismatch':
                obj['rejected'] = True
    # Keep baseline RGB, IR, MiDaS and TAM results independent. A support
    # estimate lives in its own field, and never creates a chip pose/tilt.
    if (getattr(args, 'rgb_distance', False) and getattr(args, 'rgb_pcb_center_distance', True)
            and metrology is not None and hasattr(metrology, 'center_on_pcb')):
        for obj in objects:
            track = obj.get('tracking')
            if (obj['rejected'] or obj['pose'].get('valid')
                    or (track is not None and not track.get('fresh_detection', True))):
                continue
            obj['center_support'] = metrology.center_on_pcb(obj['label'], obj['detection'][1:5],
                boards, source.shape, confidence=obj['confidence'],
                contour=obj['pose'].get('measurement_contour'),
                clearance_mm=getattr(args, 'pcb_clearance_mm', 2.), own_depth=obj['depth'])
    if isinstance(metrology, RGBMetrology) and getattr(args, 'rgb_distance', False):
        if getattr(args, 'rgb_temporal_distance', False):
            tracker = getattr(args, '_rgb_distance_tracker', None)
            if tracker is None:
                tracker = args._rgb_distance_tracker = RGBDistanceTracker(
                    getattr(args, 'rgb_temporal_max_age', 2.), getattr(args, 'rgb_temporal_max_gap', 1.))
            estimates = tracker.update(source, objects, metrology,
                                       result.get('sequence'), result.get('captured_at'))
            for obj, estimate in zip(objects, estimates):
                obj['rgb_temporal'] = estimate
        if getattr(args, 'rgb_box_distance', False):
            for obj in objects:
                track = obj.get('tracking')
                if (obj['rejected'] or obj['pose'].get('valid')
                        or (track is not None and not track.get('fresh_detection', True))):
                    continue
                obj['rgb_box'] = box_distance(metrology, obj['detection'][1:5], obj['label'],
                    source.shape, obj['confidence'], getattr(args, 'rgb_box_reference', 'auto'))
    return objects, pixels, points


def draw_fused_yolo(image, result, labels, fusion, args):
    if result is None:
        draw_status(image, "RGB YOLO/depth fusion warming up", 54, (0, 215, 255))
        return
    # Older callers need not provide source; copy before drawing anything.
    if "source" not in result:
        result = dict(result, source=image.copy())
    objects, pixels, points = analyze_rgb(result, labels, fusion, args)
    if getattr(args, "fusion_debug_overlay", False) and points is not None and len(points) > 0:
        overlay = image.copy()
        coordinates = np.rint(pixels).astype(np.int32)
        coordinates[:, 0] = np.clip(coordinates[:, 0], 0, image.shape[1] - 1)
        coordinates[:, 1] = np.clip(coordinates[:, 1], 0, image.shape[0] - 1)
        normalized = np.clip(
            (points[:, 2] - args.depth_min)
            * 255.0
            / max(args.depth_max - args.depth_min, 1),
            0,
            255,
        ).astype(np.uint8)
        colors = cv2.applyColorMap(255 - normalized.reshape(-1, 1), cv2.COLORMAP_TURBO)
        colors = colors.reshape(-1, 3)
        overlay[coordinates[:, 1], coordinates[:, 0]] = colors
        cv2.addWeighted(overlay, 0.55, image, 0.45, 0.0, dst=image)
    measured = rgb_measured = supported = tracked = rough_boxes = rejected = 0
    for number, obj in enumerate(objects, 1):
        class_id, left, top, right, bottom, confidence = obj["detection"]
        if obj["rejected"]:
            rejected += 1
            continue
        left = max(0, min(int(left), image.shape[1] - 1))
        top = max(0, min(int(top), image.shape[0] - 1))
        right = max(left + 1, min(int(right), image.shape[1] - 1))
        bottom = max(top + 1, min(int(bottom), image.shape[0] - 1))
        color = class_color(class_id)
        label, pose, measurement = obj["label"], obj["pose"], obj["depth"]
        outline = obj["outline"]
        boundary=pose.get("measurement_contour")
        if getattr(args, "rgb_outline", False):
            track=obj.get('tracking')
            if track is not None and track.get('mask') is not None:
                mask=np.asarray(track['mask'],np.uint8)
                contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
                overlay=image.copy();overlay[mask!=0]=class_color(class_id)
                cv2.addWeighted(overlay,.15,image,.85,0,dst=image)
                cv2.drawContours(image,contours,-1,(255,180,0),1,cv2.LINE_AA)
            if boundary is not None:
                cv2.polylines(image,[np.rint(boundary).astype(np.int32)],True,(255,255,0),2,cv2.LINE_AA)
            elif outline is not None:
                cv2.polylines(image,[outline["contour"]],True,(0,165,255),2,cv2.LINE_AA)

        cv2.rectangle(image, (left, top), (right, bottom), color, 1)
        prefix = f"#{number} " if getattr(args,"measurement_panel",False) else ""
        track=obj.get('tracking')
        if track is not None and track.get('id') is not None:
            prefix=f"T{track['id']} "
        status=(' [aux; last YOLO]' if track is not None and not track.get('fresh_detection',True) else '')
        lines = [f"{prefix}{label} {confidence:.3f}{status}"]
        if pose["valid"] and getattr(args, "rgb_distance", False):
            rgb_measured += 1
            cv2.polylines(image, [np.rint(pose["corners"]).astype(np.int32)], True, (255, 0, 255), 1, cv2.LINE_AA)
            method = "texture" if pose.get("method")=="features" else "edges"
            if not pose.get("tilt_reliable",True):
                method = "small/approx"
            lines.append(f"RGB Z~{pose['distance_m']*1000:.0f}mm [{method}]")
            if pose.get("tilt_reliable",True):
                lines.append(f"RGB tilt~{pose['tilt_deg']:.0f}deg")
        elif getattr(args, "rgb_distance", False):
            alternatives = pose.get("distance_candidates_m")
            if obj.get('center_support') is not None:
                supported += 1
                lines.append(rgb_distance_text(pose, support=obj['center_support']))
            elif obj.get('rgb_temporal') is not None:
                tracked += 1
                lines.append(rgb_distance_text(pose, temporal=obj['rgb_temporal']))
            elif alternatives is not None:
                rgb_measured += 1
                lines.append(f"RGB Z~{alternatives[0]*1000:.0f}-{alternatives[1]*1000:.0f}mm [ambiguous]")
            elif pose.get("rough_distance_m") is not None:
                rgb_measured += 1
                lines.append(f"RGB ~{pose['rough_distance_m']*1000:.0f}mm [rough/flat]")
            elif pose.get("width_distance_m") is not None:
                rgb_measured += 1
                for side in pose['width_lines']:
                    cv2.line(image,*np.rint(side).astype(np.int32),(0,215,255),2,cv2.LINE_AA)
                lines.append(f"RGB ~{pose['width_distance_m']*1000:.0f}mm [2 sides/flat]")
            elif obj.get('rgb_box') is not None:
                rough_boxes += 1
                lines.append(rgb_distance_text(pose, box_rough=obj['rgb_box']))
            else:
                reason = {"four corners unavailable":"boundary unclear",
                          "four boundary lines unavailable":"four sides not confirmed",
                          "body boundary unavailable":"body unclear",
                          "current YOLO confirmation unavailable":"YOLO unconfirmed",
                          "weak corner boundary":"edge contrast low"}.get(pose['reason'],pose['reason'])
                lines.append(f"RGB Z: unavailable ({reason})")
        check = obj["size_check"]
        center_result = obj.get('center_support') or obj.get('rgb_temporal') or (
            measurement if measurement is not None and measurement.get('method') == 'center-depth' else None)
        if center_result is not None:
            center_pixel = tuple(np.rint(center_result['center_pixel']).astype(int))
            cv2.drawMarker(image, center_pixel, (0, 215, 255), cv2.MARKER_CROSS, 10, 1)
        if getattr(args, 'midas', False):
            lines.append(distance_text(obj.get('midas')))
        if getattr(args, 'tracker', 'none') == 'efficienttam' or obj.get('tracking') is not None:
            lines.extend(tam_distance_lines(obj, getattr(args, 'rgb_distance', False)))
        if check["status"] != "unchecked":
            dimensions = check["dimensions_mm"]
            lines.append(f"size {check['status']} {dimensions[0]:.1f}x{dimensions[1]:.1f}mm")
            if not check["trusted"]:
                lines.append("PCB support assumed")
            if check["status"] == "mismatch":
                color = (0, 165, 255)
        if measurement is not None:
            measured += 1
            oriented_box = measurement["oriented_box"]
            if oriented_box is None:
                method = " center" if measurement.get('method') == 'center-depth' else ""
                lines.append(f"IR{method} Z {measurement['distance_m']:.2f}m  tilt unavailable")
                draw_detection_label(image, image_label_lines(lines, obj, args),
                                     left, top, color)
                continue
            cv2.polylines(image, [oriented_box], True, color, 2, cv2.LINE_AA)
            center = np.mean(oriented_box, axis=0).astype(np.int32)
            direction = measurement["direction"]
            if direction is not None:
                arrow_length = max(20, int(min(right - left, bottom - top) * 0.35))
                endpoint = center + np.rint(direction * arrow_length).astype(np.int32)
                cv2.arrowedLine(
                    image,
                    tuple(center),
                    tuple(endpoint),
                    (0, 255, 255),
                    2,
                    cv2.LINE_AA,
                    tipLength=0.25,
                )
            lines.append(
                f"IR Z {measurement['distance_m']:.2f}m  "
                f"tilt {measurement['tilt_deg']:.1f}deg  "
                f"edge {measurement['heading_deg']:.0f}deg"
            )
        else:
            if getattr(args, "depth_fusion", True):
                lines.append("IR depth unavailable")
        draw_detection_label(image, image_label_lines(lines, obj, args),
                             left, top, color)

    draw_status(
        image,
        f"RGB {'YOLO (TAM off)' if (result.get('tracking_summary') or {}).get('aux_disabled') else 'YOLO+TAM' if result.get('tracking_summary') is not None else 'YOLO'} "
        f"{result['inference_ms']:.1f} ms  {result['fps']:.1f} fps  "
        f"objects {len(objects)-rejected} RGB {rgb_measured} IR {measured} PCB {supported} "
        f"TRACK {tracked} BOX {rough_boxes} rejected {rejected}",
        54,
    )
    return objects


def image_label_lines(lines, obj, args):
    if not getattr(args, 'measurement_panel', False):
        return lines
    selected = lines[:1]
    if getattr(args, 'rgb_distance_on_image', False) and obj['label'] in ('chip1', 'chip2'):
        support = obj.get('center_support')
        if support is not None and support.get('source') != 'RGB':
            support = None
        value = rgb_distance_text(obj['pose'], getattr(args, 'rgb_distance', False), support,
                                  obj.get('rgb_temporal'), obj.get('rgb_box'))
        pose = obj['pose']; span = None
        if not pose.get('valid') and getattr(args, 'rgb_distance', False):
            if support is not None and support.get('valid'):
                span = support.get('distance_range_m')
            elif obj.get('rgb_temporal') is not None:
                pass
            elif pose.get('distance_candidates_m') is not None:
                span = pose['distance_candidates_m']
            elif pose.get('rough_distance_m') is not None or pose.get('width_distance_m') is not None:
                pass
            elif obj.get('rgb_box') is not None:
                span = obj['rgb_box']['distance_range_m']
        if span is not None:
            value = f"RGB ~ {max(span)*1000:.0f} mm (max)"
        if value.startswith('RGB Z: --'):
            value = 'RGB Z: --'
        selected = selected + [value]
    return selected


def rgb_distance_text(pose, enabled=True, support=None, temporal=None, box_rough=None):
    """One explicit measurement or failure state per object, shared by the panel."""
    if not enabled:
        return "RGB: disabled"
    if pose.get("valid"):
        suffix = "estimate"
        if pose.get("method")=="features":
            suffix = "texture"
        elif not pose.get("tilt_reliable",True):
            suffix = "small/approx"
        return f"RGB Z ~ {pose['distance_m']*1000:.0f} mm ({suffix})"
    if support is not None and support.get('valid'):
        return f"PCB/{support['source']} Z ~ {support['distance_m']*1000:.0f} mm (mount assumed)"
    if temporal is not None and temporal.get('valid'):
        return f"RGB TRACK ~ {temporal['distance_m']*1000:.0f} mm (ref {temporal['reference_age_s']:.2f}s)"
    span = pose.get("distance_candidates_m")
    if span is not None:
        return f"RGB Z ~ {span[0]*1000:.0f}-{span[1]*1000:.0f} mm (ambiguous)"
    if pose.get("rough_distance_m") is not None:
        return f"RGB ~ {pose['rough_distance_m']*1000:.0f} mm (flat assumed)"
    if pose.get("width_distance_m") is not None:
        return f"RGB ~ {pose['width_distance_m']*1000:.0f} mm (2 sides/flat)"
    if box_rough is not None and box_rough.get('valid'):
        low, high = box_rough['distance_range_m']
        if high / max(low, 1e-6) > 1.35:
            return f"RGB BOX ~ {low*1000:.0f}-{high*1000:.0f} mm (ROUGH/flat)"
        return f"RGB BOX ~ {box_rough['distance_m']*1000:.0f} mm (ROUGH/flat)"
    reason = {"four corners unavailable":"boundary unclear",
              "four boundary lines unavailable":"four sides not confirmed",
              "body boundary unavailable":"body unclear",
              "current YOLO confirmation unavailable":"YOLO unconfirmed",
              "weak corner boundary":"edge contrast low"}.get(pose.get("reason"),pose.get("reason","unavailable"))
    return f"RGB Z: -- ({reason})"


def tam_distance_lines(obj, rgb_enabled=True):
    pose = obj.get('tam_rgb') or dict(valid=False, reason='mask unavailable')
    rgb_text = rgb_distance_text(pose, rgb_enabled)
    # Explicitly name the estimator: TAM supplies a mask, not metric depth.
    rgb_text = 'EfficientTAM mask+' + rgb_text
    depth = obj.get('tam_depth')
    ir_text = (f"EfficientTAM mask+IR Z: {depth['distance_m']*1000:.0f} mm" if depth is not None
               else 'EfficientTAM mask+IR Z: -- (' +
               ('no valid masked depth' if (obj.get('tracking') or {}).get('mask') is not None else 'mask unavailable') + ')')
    return [rgb_text, ir_text]


def exposure_display_frame(image,args):
    if getattr(args,'exposure_status',None)!='unconfirmed':return image
    display=image.copy()
    cv2.rectangle(display,(0,max(0,display.shape[0]-25)),(display.shape[1],display.shape[0]),(0,0,0),-1)
    cv2.putText(display,'RGB exposure setting NOT confirmed',(8,display.shape[0]-7),
                cv2.FONT_HERSHEY_SIMPLEX,.5,(0,200,255),1,cv2.LINE_AA)
    return display


def rgb_display_frame(image, objects, args):
    """Keep the measurement list outside all object boxes and text overlays."""
    if not getattr(args,"measurement_panel",False):
        return exposure_display_frame(image,args)
    h,w = image.shape[:2]
    panel_width = 400
    midas_enabled = getattr(args, 'midas', False)
    tam_enabled = (getattr(args, 'tracker', 'none') == 'efficienttam' or
                   any(obj.get('tracking') is not None for obj in (objects or [])))
    extra_channels = midas_enabled or tam_enabled
    if tam_enabled:
        panel_width = 480
    lines_per_object = 3 + int(midas_enabled) + 2*int(tam_enabled)
    expanded_row = lines_per_object*21+5
    header_height = 100 if midas_enabled else 60
    # Reserve one line per method, even when that method has no valid result.
    count = min(len(objects or []),10)
    panel_h = max(h, header_height+count*expanded_row+24) if extra_channels else h
    canvas = np.zeros((panel_h,w+panel_width,3),np.uint8)
    canvas[:h,:w] = image
    panel = canvas[:,w:]
    panel[:] = (28,28,28)
    def text(line,y,color=(230,230,230),scale=.43):
        width = cv2.getTextSize(line,cv2.FONT_HERSHEY_SIMPLEX,scale,1)[0][0]
        if width > panel_width-24:
            scale *= (panel_width-24)/width
        cv2.putText(panel,line,(12,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,1,cv2.LINE_AA)
    channels = 'RGB / IR' + (' / MiDaS' if midas_enabled else '') + (' / EffTAM' if tam_enabled else '')
    text(f"DISTANCES: {channels} - v10",23,(255,255,255),.52)
    ready = getattr(args,"rgb_metrology",None) is not None
    text("RGB calibration: ready" if ready else "RGB calibration: NOT READY",44,
         (100,230,100) if ready else (0,190,255))
    pending=objects is None
    objects = objects or []
    if not objects:
        text("Waiting for detection result" if pending else "No detected objects",header_height+20)
    offset = 0
    if midas_enabled:
        status = getattr(args, 'midas_status', 'waiting for paired frame')
        text('MiDaS: '+status, 64, (0,200,255), .37)
        elapsed = getattr(args, 'midas_ms', None)
        if elapsed is not None:
            backend='NPU' if str(getattr(args,'midas_model','')).lower().endswith('.rknn') else 'CPU'
            text(f'MiDaS {backend} {elapsed:.0f} ms; AUX estimate', 80, (0,200,255), .37)
        offset = 40
    count = min(len(objects),10)
    row_height = expanded_row if extra_channels else min(65,max(36,(h-76)//max(1,count)))
    scale = .43 if row_height>=46 else .35
    for index,obj in enumerate(objects[:count]):
        y = 61+offset+index*row_height
        color = class_color(obj["detection"][0])
        track=obj.get('tracking')
        if track is not None and track.get('id') is not None:
            state='YOLO' if track.get('fresh_detection',False) else 'AUX last YOLO'
            name=f"T{track['id']} {obj['label']} {state} {obj['confidence']:.2f}"
        else:
            name=f"#{index+1} {obj['label']}  confidence {obj['confidence']:.2f}"
        text(name,y,color,scale)
        if obj.get("rejected"):
            text("Size mismatch: filtered",y+row_height//3,(0,180,255),scale)
            continue
        rgb_text = rgb_distance_text(obj["pose"],getattr(args,"rgb_distance",False),obj.get('center_support'),
                                     obj.get('rgb_temporal'),obj.get('rgb_box'))
        if (obj['pose'].get('valid') and obj['pose'].get('tilt_reliable',False)
                and obj['pose'].get('tilt_deg') is not None):
            rgb_text += f", tilt {obj['pose']['tilt_deg']:.0f}deg"
        rgb_color = (130,240,130) if obj["pose"].get("valid") else (0,200,255)
        step = 21 if extra_channels else row_height//3
        text(rgb_text,y+step,rgb_color,scale)
        depth = obj.get("depth")
        ir_text = f"IR Z: {depth['distance_m']*1000:.0f} mm" if depth is not None else "IR Z: -- (no valid depth)"
        if depth is not None and depth.get('method') == 'center-depth':
            ir_text += " (center)"
        if depth is not None and depth.get('tilt_deg') is not None:
            ir_text += f", tilt {depth['tilt_deg']:.0f}deg"
        text(ir_text,y+step*2,(210,210,210),scale)
        if midas_enabled:
            text(distance_text(obj.get('midas')), y+step*3, (0,200,255), .37)
        if tam_enabled:
            for row, line in enumerate(tam_distance_lines(obj, getattr(args,'rgb_distance',False)),
                                       start=3+int(midas_enabled)):
                text(line, y+step*row, (255,190,100), .40)
    footer = (f"+{len(objects)-count} more objects" if len(objects)>count else "Cyan: body   Orange: outline only")
    text(footer,panel_h-8,(180,180,180),.40)
    return exposure_display_frame(canvas,args)


def sdk_stream(pipe):
    while True:
        raw_header = read_exact(pipe, SDK_HEADER.size)
        if raw_header is None:
            return
        magic, frame_type, width, height, size = SDK_HEADER.unpack(raw_header)
        if magic != b"HP60FRM\0" or size > 64 * 1024 * 1024:
            raise RuntimeError("invalid frame header from HP60C SDK bridge")
        payload = read_exact(pipe, size)
        if payload is None:
            return
        yield frame_type, width, height, payload


def composite_stream(pipe):
    buffer = bytearray()
    while True:
        chunk = pipe.read(256 * 1024)
        if not chunk:
            return
        buffer.extend(chunk)

        while True:
            start = buffer.find(SOI)
            if start < 0:
                if len(buffer) > 2 * 1024 * 1024:
                    del buffer[:-2]
                break

            end = buffer.find(EOI, start + len(SOI))
            if end < 0:
                if start:
                    del buffer[:start]
                break

            jpeg_end = end + len(EOI)
            frame_end = jpeg_end + DEPTH_HEADER_SIZE + DEPTH_BYTES
            if len(buffer) < frame_end:
                if start > COMPOSITE_PREFIX_SIZE:
                    del buffer[: start - COMPOSITE_PREFIX_SIZE]
                break

            jpeg = bytes(buffer[start:jpeg_end])
            depth = bytes(buffer[jpeg_end + DEPTH_HEADER_SIZE : frame_end])
            yield jpeg, depth
            del buffer[:frame_end]


def depth_to_array(depth_bytes, width, height):
    pixels = width * height
    if len(depth_bytes) == pixels * 2:
        return np.frombuffer(depth_bytes, dtype="<u2").reshape(height, width)
    elif len(depth_bytes) == pixels * 4:
        return np.frombuffer(depth_bytes, dtype="<f4").reshape(height, width) * 1000.0
    raise ValueError(
        f"unexpected depth size {len(depth_bytes)} for {width}x{height} image"
    )


@lru_cache(maxsize=4)
def depth_color_lut(minimum, maximum):
    values = np.arange(65536, dtype=np.float32)
    valid = (values >= minimum) & (values <= maximum)
    scaled = np.zeros(values.shape, np.uint8)
    scaled[valid] = np.clip((values[valid] - minimum) * 255.0 / (maximum - minimum), 0, 255).astype(np.uint8)
    colors = cv2.applyColorMap((255 - scaled).reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    colors[~valid] = 0
    return colors


def colorize_depth_array(depth, minimum, maximum):
    if depth.dtype == np.uint16 and depth.ndim == 2 and max(depth.shape) < 32767:
        # Split the 16-bit index into exact integer coordinates. OpenCV's
        # native nearest-neighbor gather is faster than NumPy's ARM gather.
        coordinates = np.empty(depth.shape + (2,), np.int16)
        np.bitwise_and(depth, 255, out=coordinates[:, :, 0], casting='unsafe')
        np.right_shift(depth, 8, out=coordinates[:, :, 1], casting='unsafe')
        return cv2.remap(depth_color_lut(minimum, maximum).reshape(256, 256, 3),
                         coordinates, None, cv2.INTER_NEAREST)
    valid = (depth >= minimum) & (depth <= maximum)
    scaled = np.zeros(depth.shape, dtype=np.uint8)
    scaled[valid] = np.clip(
        (depth[valid].astype(np.float32) - minimum) * 255.0 / (maximum - minimum),
        0,
        255,
    ).astype(np.uint8)
    colored = cv2.applyColorMap(255 - scaled, cv2.COLORMAP_TURBO)
    colored[~valid] = 0
    return colored


def colorize_depth(depth_bytes, width, height, minimum, maximum):
    return colorize_depth_array(
        depth_to_array(depth_bytes, width, height), minimum, maximum
    )


def parse_rgb_calibration(payload):
    """RGB metrology must not depend on depth intrinsics or depth/RGB extrinsics."""
    if len(payload) != SDK_CALIBRATION.size:
        raise ValueError(f"unexpected calibration size {len(payload)}")
    values = SDK_CALIBRATION.unpack(payload)
    k = np.array([[values[4], 0.0, values[6]],
                  [0.0, values[5], values[7]], [0.0, 0.0, 1.0]])
    distortion = np.asarray([values[25], values[26], values[28], values[29], values[27]])
    if not np.isfinite(k).all() or not np.isfinite(distortion).all():
        raise ValueError("RGB calibration contains non-finite values")
    if min(values[4:6]) <= 1.0:
        raise ValueError("RGB calibration contains invalid focal lengths")
    return k, distortion


def parse_calibration(payload, validate_extrinsics=True):
    if len(payload) != SDK_CALIBRATION.size:
        raise ValueError(f"unexpected calibration size {len(payload)}")
    values = SDK_CALIBRATION.unpack(payload)
    calibration = {
        "depth_k": np.array(
            [[values[0], 0.0, values[2]], [0.0, values[1], values[3]], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        ),
        "rgb_k": np.array(
            [[values[4], 0.0, values[6]], [0.0, values[5], values[7]], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        ),
        "rotation": np.asarray(values[8:17], dtype=np.float64).reshape(3, 3),
        "translation": np.asarray(values[17:20], dtype=np.float64),
        "depth_distortion": np.asarray(
            [values[20], values[21], values[23], values[24], values[22]],
            dtype=np.float64,
        ),
        "rgb_distortion": np.asarray(
            [values[25], values[26], values[28], values[29], values[27]],
            dtype=np.float64,
        ),
    }
    numeric = np.concatenate(
        [
            calibration["depth_k"].ravel(),
            calibration["rgb_k"].ravel(),
            calibration["rotation"].ravel(),
            calibration["translation"],
            calibration["depth_distortion"],
            calibration["rgb_distortion"],
        ]
    )
    if not np.all(np.isfinite(numeric)):
        raise ValueError("camera calibration contains non-finite values")
    if min(values[0], values[1], values[4], values[5]) <= 1.0:
        raise ValueError("camera calibration contains invalid focal lengths")
    rotation = calibration["rotation"]
    if validate_extrinsics and (
        abs(float(np.linalg.det(rotation))) < 0.5
        or np.linalg.norm(rotation @ rotation.T - np.eye(3)) > 0.25
    ):
        raise ValueError("camera calibration contains an invalid rotation matrix")
    return calibration


class DepthFusion:
    def __init__(self, calibration, args):
        self.depth_k = calibration["depth_k"]
        self.rgb_k = calibration["rgb_k"]
        self.depth_distortion = calibration["depth_distortion"]
        self.rgb_distortion = calibration["rgb_distortion"]
        rotation = calibration["rotation"]
        translation = calibration["translation"]

        # Depth is represented in millimeters. Some calibration files store T in meters.
        if 0.0 < np.max(np.abs(translation)) < 1.0:
            translation = translation * 1000.0
        if args.extrinsics_direction == "rgb-to-depth":
            rotation = rotation.T
            translation = -(rotation @ translation)
        self.rotation = rotation
        self.translation = translation
        self.args = args
        self.ray_cache = {}

    def _sample_rays(self, shape, sample_step=None):
        step = self.args.fusion_sample_step if sample_step is None else sample_step
        key = (shape[0], shape[1], step)
        cached = self.ray_cache.get(key)
        if cached is not None:
            return cached
        height, width = shape
        vv, uu = np.mgrid[0:height:step, 0:width:step]
        pixel_points = np.column_stack((uu.ravel(), vv.ravel())).astype(np.float32)
        rays = cv2.undistortPoints(
            pixel_points.reshape(-1, 1, 2),
            self.depth_k,
            self.depth_distortion,
        ).reshape(-1, 2)
        cached = (uu.ravel(), vv.ravel(), rays)
        self.ray_cache[key] = cached
        return cached

    def registered_cloud(self, depth, rgb_shape, sample_step=None):
        uu, vv, rays = self._sample_rays(depth.shape, sample_step)
        z = depth[vv, uu]
        valid = (
            np.isfinite(z)
            & (z >= self.args.depth_min)
            & (z <= self.args.depth_max)
        )
        if not np.any(valid):
            return np.empty((0, 2), np.float32), np.empty((0, 3), np.float32)

        z = z[valid].astype(np.float64)
        rays = rays[valid].astype(np.float64)
        depth_points = np.column_stack((rays[:, 0] * z, rays[:, 1] * z, z))
        rgb_points = depth_points @ self.rotation.T + self.translation
        forward = rgb_points[:, 2] > 1.0
        rgb_points = rgb_points[forward]
        if rgb_points.size == 0:
            return np.empty((0, 2), np.float32), np.empty((0, 3), np.float32)

        x = rgb_points[:, 0] / rgb_points[:, 2]
        y = rgb_points[:, 1] / rgb_points[:, 2]
        k1, k2, p1, p2, k3 = self.rgb_distortion
        r2 = x * x + y * y
        radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        distorted_x = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        distorted_y = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        projected = np.column_stack(
            (
                self.rgb_k[0, 0] * distorted_x + self.rgb_k[0, 2],
                self.rgb_k[1, 1] * distorted_y + self.rgb_k[1, 2],
            )
        )
        rgb_height, rgb_width = rgb_shape[:2]
        on_image = (
            np.isfinite(projected).all(axis=1)
            & (projected[:, 0] >= 0.0)
            & (projected[:, 0] < rgb_width)
            & (projected[:, 1] >= 0.0)
            & (projected[:, 1] < rgb_height)
        )
        return projected[on_image].astype(np.float32), rgb_points[on_image].astype(
            np.float32
        )

    @staticmethod
    def _fit_plane(points, maximum_error):
        if len(points) > 4000:
            points = points[:: int(np.ceil(len(points) / 4000.0))]
        center = np.median(points, axis=0)
        _, _, vectors = np.linalg.svd(points - center, full_matrices=False)
        normal = vectors[-1]
        inliers = np.abs((points - center) @ normal) <= maximum_error
        # A hard residual limit must not grow to accept a mixture of surfaces.
        if np.mean(inliers) < 0.7:
            rng = np.random.default_rng(0)
            sample = points[::max(1, len(points) // 256)]
            best_count = 0
            best_plane = None
            for _ in range(48):
                a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
                candidate = np.cross(b - a, c - a)
                norm = float(np.linalg.norm(candidate))
                if norm < 1e-6:
                    continue
                candidate /= norm
                count = np.count_nonzero(np.abs((sample - a) @ candidate) <= maximum_error)
                if count > best_count:
                    best_count, best_plane = count, (a, candidate)
            if best_plane is None:
                return None
            center, normal = best_plane
            inliers = np.abs((points - center) @ normal) <= maximum_error
        if np.mean(inliers) < 0.7:
            return None
        for _ in range(2):
            refined = points[inliers]
            if len(refined) < 3:
                return None
            center = np.mean(refined, axis=0)
            _, singular, vectors = np.linalg.svd(refined - center, full_matrices=False)
            # Reject a line or an almost point-like depth patch.
            if singular[1] / np.sqrt(len(refined)) < 3.0:
                return None
            normal = vectors[-1]
            inliers = np.abs((points - center) @ normal) <= maximum_error
            if np.mean(inliers) < 0.7:
                return None
        if normal[2] > 0.0:
            normal = -normal
        return center, normal, maximum_error

    def measure(self, pixels, points, box, contour=None):
        distance_min = self.args.fusion_distance_min_points
        if len(points) < distance_min:
            return None
        left, top, right, bottom = box
        center_x = (left + right) * 0.5
        center_y = (top + bottom) * 0.5
        half_w = (right - left) * self.args.fusion_roi_scale * 0.5
        half_h = (bottom - top) * self.args.fusion_roi_scale * 0.5
        inner = (
            (pixels[:, 0] >= center_x - half_w)
            & (pixels[:, 0] <= center_x + half_w)
            & (pixels[:, 1] >= center_y - half_h)
            & (pixels[:, 1] <= center_y + half_h)
        )
        boundary = np.ones(len(points), dtype=bool)
        if contour is not None:
            # Rasterize a slightly eroded silhouette once instead of calling
            # pointPolygonTest thousands of times in Python.
            polygon = np.rint(contour).astype(np.int32).reshape(-1, 2)
            extent = np.maximum(polygon.max(0)+3, np.ceil(pixels.max(0)).astype(int)+2)
            mask = np.zeros((int(extent[1])+1, int(extent[0])+1), np.uint8)
            cv2.fillConvexPoly(mask, polygon, 255)
            mask = cv2.erode(mask, np.ones((5, 5), np.uint8))
            coordinates = np.maximum(np.rint(pixels).astype(int), 0)
            boundary = mask[coordinates[:, 1], coordinates[:, 0]] != 0
            inner &= boundary
        if np.count_nonzero(inner) < distance_min:
            return None

        center_depth = float(np.median(points[inner, 2]))
        mad = float(np.median(np.abs(points[inner, 2] - center_depth)))
        depth_band = self.args.fusion_depth_band_mm
        if 1.4826 * mad > depth_band * 0.5:
            return None
        central_inliers = inner & (np.abs(points[:, 2] - center_depth) <= depth_band)
        if np.count_nonzero(central_inliers) < distance_min:
            return None
        distance_only = {
            "distance_m": float(np.median(points[central_inliers, 2])) / 1000.0,
            "tilt_deg": None,
            "heading_deg": None,
            "direction": None,
            "oriented_box": None,
            "point_count": int(np.count_nonzero(central_inliers)),
        }
        if np.count_nonzero(inner) < self.args.fusion_min_points:
            return distance_only
        inside = (
            (pixels[:, 0] >= left)
            & (pixels[:, 0] <= right)
            & (pixels[:, 1] >= top)
            & (pixels[:, 1] <= bottom)
            & (np.abs(points[:, 2] - center_depth) <= depth_band)
            & boundary
        )
        if np.count_nonzero(inside) < self.args.fusion_min_points:
            return distance_only

        candidate_points = points[inside]
        candidate_pixels = pixels[inside]
        plane = self._fit_plane(
            candidate_points, self.args.fusion_plane_error_mm
        )
        if plane is None:
            return distance_only
        plane_center, normal, plane_error = plane
        residual = np.abs((candidate_points - plane_center) @ normal)
        plane_inliers = residual <= plane_error
        if np.count_nonzero(plane_inliers) < self.args.fusion_min_points:
            return distance_only

        surface_points = candidate_points[plane_inliers]
        surface_pixels = candidate_pixels[plane_inliers]
        pixel_spread = np.linalg.svd(surface_pixels - np.mean(surface_pixels, axis=0),
                                     compute_uv=False)
        if pixel_spread[1] / np.sqrt(len(surface_pixels)) < 2.0:
            return distance_only
        tilt = float(np.degrees(np.arccos(np.clip(abs(normal[2]), 0.0, 1.0))))
        distance_m = float(np.median(surface_points[:, 2])) / 1000.0

        design = np.column_stack(
            (
                surface_pixels[:, 0] - center_x,
                surface_pixels[:, 1] - center_y,
                np.ones(len(surface_pixels)),
            )
        )
        gradient = np.linalg.lstsq(design, surface_points[:, 2], rcond=None)[0][:2]
        gradient_norm = float(np.linalg.norm(gradient))
        direction = gradient / gradient_norm if gradient_norm > 1e-6 else None

        rect = cv2.minAreaRect(surface_pixels.astype(np.float32))
        oriented_box = cv2.boxPoints(rect).astype(np.int32)
        edges = np.roll(oriented_box, -1, axis=0) - oriented_box
        lengths = np.linalg.norm(edges, axis=1)
        longest = edges[int(np.argmax(lengths))].astype(np.float64)
        heading = float(np.degrees(np.arctan2(longest[1], longest[0])))
        if heading >= 90.0:
            heading -= 180.0
        elif heading < -90.0:
            heading += 180.0

        return {
            "distance_m": distance_m,
            "tilt_deg": tilt,
            "heading_deg": heading,
            "direction": direction,
            "oriented_box": oriented_box,
            "point_count": int(np.count_nonzero(plane_inliers)),
            "plane_normal": normal,
            "plane_center_mm": plane_center,
            "plane_rms_mm": float(np.sqrt(np.mean(residual[plane_inliers]**2))),
        }


class PreviewFusion:
    """One in-flight fusion and one replaceable input, owned by ViewerSession.

    The SDK reader alone publishes images and observations. A slow measurement
    must never block either camera stream or put old boxes on newer RGB data.
    """
    max_age = .25

    def __init__(self, labels, args):
        import copy
        self.args = copy.copy(args)
        self.args.live_preview = True
        self.labels = labels
        self.closing = threading.Event()
        self.wake = threading.Event()
        self.pending = deque(maxlen=1)
        self.complete = deque(maxlen=1)
        self.error = None
        self.last_completed = time.monotonic()
        self.last_capture = float('-inf')
        self.last_log = float('-inf')
        self.thread = threading.Thread(target=self._run, name='preview-fusion', daemon=True)
        self.thread.start()

    def submit(self, result, fusion, metrology):
        self.pending.append((result, fusion, metrology))
        self.wake.set()

    def _run(self):
        try:
            while not self.closing.is_set():
                self.wake.wait()
                self.wake.clear()
                if self.closing.is_set():
                    return
                try:
                    result, fusion, meter = self.pending.pop()
                except IndexError:
                    continue
                if time.monotonic() - result['captured_at'] > self.max_age:
                    continue
                self.args.rgb_metrology = meter
                image = result['source'].copy()
                begin = time.monotonic()
                objects = draw_fused_yolo(image, result, self.labels, fusion, self.args)
                elapsed = time.monotonic() - begin
                now = time.monotonic()
                self.last_completed = now
                if elapsed > .15 and now-self.last_log > 5:
                    self.last_log = now
                    print(f"Slow fusion {elapsed*1000:.0f} ms, RKNN/YOLO {result['inference_ms']:.1f} ms, "
                          f"labels={[o['label'] for o in objects]}", flush=True)
                if now - result['captured_at'] <= self.max_age:
                    rendered = rgb_display_frame(image, objects, self.args)
                    self.complete.append((dict(result, geometry_ms=elapsed*1000), objects, rendered, meter))
        except Exception as error:
            self.error = error

    def take(self, fusion_meter):
        if self.error is not None:
            raise RuntimeError('preview fusion worker failed') from self.error
        try:
            item = self.complete.pop()
        except IndexError:
            return None
        stamp = item[0]['captured_at']
        if item[3] is not fusion_meter or time.monotonic()-stamp > self.max_age:
            return None
        self.last_capture = stamp
        return item

    def needs_raw(self, now):
        return now - self.last_capture > self.max_age

    def close(self):
        self.closing.set()
        self.wake.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive():
            raise RuntimeError('preview fusion worker did not exit')


def run_viewer(session):
    args = parse_args()
    telemetry = None
    if args.telemetry_dir:
        from vision_telemetry import VisionTelemetry
        telemetry = VisionTelemetry(args.telemetry_dir, position_source=args.robot_position_source)
    def present(name, image):
        if telemetry is not None:
            telemetry.image(name, image)
        if not args.headless:
            cv2.imshow(name, image)
    if (not 1 <= args.midas_threads <= 16 or not .01 <= args.midas_max_error <= .25
            or not 1 <= args.midas_extrapolation <= 3):
        raise SystemExit('invalid MiDaS thread/error/extrapolation settings')
    if args.midas:
        if args.backend != 'sdk' or not args.yolo_rgb or not args.depth_fusion:
            raise SystemExit('--midas on requires --backend sdk --yolo-rgb on --depth-fusion on')
        for path in (args.midas_python, args.midas_model):
            if not os.path.isfile(path):
                raise SystemExit(f'MiDaS dependency missing: {path}; run ./setup_midas.sh')
    print(f"HP60C {VIEWER_REVISION}; program: {os.path.abspath(__file__)}",flush=True)
    if args.depth_min < 0 or args.depth_max <= args.depth_min:
        raise SystemExit("--depth-max must be greater than --depth-min")
    if not 0.0 < args.yolo_confidence < 1.0:
        raise SystemExit("--yolo-confidence must be between 0 and 1")
    if not 0.0 < args.yolo_nms < 1.0:
        raise SystemExit("--yolo-nms must be between 0 and 1")
    if not 64 <= args.rgb_outline_max_size <= 1024:
        raise SystemExit("--rgb-outline-max-size must be between 64 and 1024")
    if (not np.isfinite([args.rgb_min_edge_px, args.rgb_max_reprojection_px,
                         args.size_tolerance, args.pcb_clearance_mm]).all()
            or not 6 <= args.rgb_min_edge_px <= 500 or not 0 < args.rgb_max_reprojection_px <= 10
            or not 0 < args.size_tolerance <= 2 or not 0 <= args.pcb_clearance_mm <= 20):
        raise SystemExit("invalid RGB edge/reprojection/size tolerance/PCB clearance setting")
    if (not np.isfinite([args.rgb_temporal_max_age, args.rgb_temporal_max_gap]).all()
            or not .1 <= args.rgb_temporal_max_age <= 5
            or not .05 <= args.rgb_temporal_max_gap <= args.rgb_temporal_max_age):
        raise SystemExit('invalid RGB temporal age/gap settings')
    if (args.working_distance_min_mm is None) != (args.working_distance_max_mm is None):
        raise SystemExit('provide both working distance bounds, or neither')
    if args.working_distance_min_mm is not None:
        if (not np.isfinite([args.working_distance_min_mm,args.working_distance_max_mm]).all()
                or not 10 <= args.working_distance_min_mm < args.working_distance_max_mm <= 10000):
            raise SystemExit('invalid optical-axis working distance range')
    if not 1 <= args.fusion_sample_step <= 32:
        raise SystemExit("--fusion-sample-step must be between 1 and 32")
    if not 0.1 <= args.fusion_roi_scale <= 1.0:
        raise SystemExit("--fusion-roi-scale must be between 0.1 and 1.0")
    if args.fusion_distance_min_points < 3:
        raise SystemExit("--fusion-distance-min-points must be at least 3")
    if args.fusion_min_points < args.fusion_distance_min_points:
        raise SystemExit("--fusion-min-points must be >= --fusion-distance-min-points")
    if args.fusion_min_points < 3:
        raise SystemExit("--fusion-min-points must be at least 3")
    if args.fusion_depth_band_mm <= 0.0 or args.fusion_plane_error_mm <= 0.0:
        raise SystemExit("fusion depth and plane thresholds must be positive")
    if args.backend == "raw" and args.yolo_depth:
        raise SystemExit("depth YOLO requires the SDK backend")
    if args.backend == "raw" and args.depth_fusion and args.yolo_rgb:
        raise SystemExit("RGB/depth fusion requires the SDK backend")
    if (not np.isfinite([args.track_seed_confidence,args.track_max_unconfirmed,args.track_max_gap]).all()
            or not 0<args.track_seed_confidence<=1 or not 1<=args.track_max_objects<=16
            or not 1<=args.track_threads<=32 or not 0<args.track_max_unconfirmed<=10
            or not 0<args.track_max_gap<=60):
        raise SystemExit('invalid auxiliary tracking confidence/object/thread/time setting')
    if args.tracker=='efficienttam':
        if not args.yolo_rgb or not args.yolo_model.lower().endswith(('.onnx','.rknn')):
            raise SystemExit('EfficientTAM requires RGB YOLO ONNX or RKNN')
        for path in (args.tracking_python,args.track_checkpoint,
                     os.path.join(args.track_repository,'efficient_track_anything/build_efficienttam.py')):
            if not os.path.isfile(path):
                raise SystemExit(f'EfficientTAM dependency missing: {path}; run setup_efficienttam.sh')

    dimensions = (load_dimensions(args.object_dimensions)
                  if args.rgb_distance or args.size_filter != "off" else None)
    def create_metrology(k, distortion, image_size=(640, 480)):
        meter = RGBMetrology(dimensions, k, distortion, image_size,
                            "body", args.rgb_min_edge_px,
                            args.rgb_max_reprojection_px,
                            reference_dir=args.rgb_reference_dir if args.rgb_board_features else None,
                            rough_distance=args.rgb_rough_distance,
                            width_distance=args.rgb_width_distance) if dimensions is not None else None
        if (args.headless and telemetry is not None and meter is not None
                and meter.features is not None and args.yolo_rgb and args.depth_fusion):
            meter.features.fast = True
        return meter
    args.rgb_metrology = None
    if args.rgb_calibration:
        args.rgb_metrology = create_metrology(*load_rgb_calibration(args.rgb_calibration))
    if dimensions is not None:
        print(f"Known dimensions: {args.object_dimensions}; reference=body; "
              f"RGB distance={'on' if args.rgb_distance else 'off'}; size check={args.size_filter}", flush=True)
        print(f"Conditional frontal estimates: enabled={args.rgb_rough_distance}; "
              f"two sides={args.rgb_width_distance and args.rgb_rough_distance}",flush=True)
        print(f"Center distance fallback: IR={args.fusion_center_distance}; "
              f"PCB={args.rgb_pcb_center_distance} (chip mounting assumed)", flush=True)
        print(f"RGB fallbacks: box={args.rgb_box_distance} (ROUGH/flat, {args.rgb_box_reference}); "
              f"geometric tracking={args.rgb_temporal_distance}, max age={args.rgb_temporal_max_age}s; "
              f"MiDaS={'on' if args.midas else 'off'}; EfficientTAM={'on' if args.tracker == 'efficienttam' else 'off'}", flush=True)
        if args.rgb_board_features:
            print(f"PCB texture fallback: {args.rgb_reference_dir}",flush=True)
            if not os.path.isfile(os.path.join(args.rgb_reference_dir,"manifest.json")):
                print("PCB texture references unavailable; using visible boundary measurements only",flush=True)

    yolo_enabled = args.yolo_rgb or args.yolo_depth
    labels = []
    workers = {}
    if yolo_enabled:
        for path, description in (
            (args.yolo_worker, "RKNN YOLO worker"),
            (args.yolo_model, "RKNN YOLO model"),
            (args.yolo_labels, "YOLO label list"),
        ):
            if not os.path.isfile(path):
                raise SystemExit(f"{description} not found: {path}")
        labels = load_labels(args.yolo_labels)
        if args.yolo_depth:
            print("WARNING: this model was trained on RGB; YOLO on colorized depth "
                  "is experimental and its labels are not validated.", flush=True)
        print(f"YOLO model: {args.yolo_model}; classes: {', '.join(labels)}", flush=True)
        print(f"RGB outline estimates: {'on' if args.rgb_outline else 'off'} (cyan); press e to toggle", flush=True)
        if not labels:
            raise SystemExit(f"YOLO label list is empty: {args.yolo_labels}")
        if args.yolo_rgb:
            tracking_kwargs={}
            if args.midas:
                tracking_kwargs['midas_options'] = dict(python=args.midas_python,
                    model=args.midas_model, threads=args.midas_threads)
            if args.tracker=='efficienttam':
                requested=set(filter(None,args.track_classes.split(',')))
                if requested-set(labels):raise SystemExit('unknown class in --track-classes')
                tracking_kwargs['tracking_options']=dict(python=args.tracking_python,labels=args.yolo_labels,
                    repository=args.track_repository,checkpoint=args.track_checkpoint,
                    **{'encoder-rknn':args.track_encoder_rknn},
                    **{'seed-confidence':args.track_seed_confidence,'max-objects':args.track_max_objects,
                       'max-unconfirmed':args.track_max_unconfirmed,'max-gap':args.track_max_gap,
                       'threads':args.track_threads,'classes':args.track_classes})
                print('EfficientTAM auxiliary mode: current YOLO every processed frame; '
                      f'no far-to-near prerequisite; memory-only limit {args.track_max_unconfirmed}s; '
                      'memory-only RGB size measurements suppressed',flush=True)
            workers[1] = session.start_worker(AsyncYolo,
                "RGB",
                1,
                args.yolo_worker,
                args.yolo_model,
                args.yolo_confidence,
                args.yolo_nms,
                len(labels),
                **tracking_kwargs,
            )
        if args.yolo_depth:
            workers[2] = session.start_worker(AsyncYolo,
                "Depth",
                2,
                args.yolo_worker,
                args.yolo_model,
                args.yolo_confidence,
                args.yolo_nms,
                len(labels),
            )

    if args.backend == "sdk":
        if not os.path.isfile(args.bridge):
            raise SystemExit(f"SDK bridge not found: {args.bridge}")
        if not os.path.isfile(args.config):
            raise SystemExit(f"SDK configuration not found: {args.config}")
        try:
            process, pipe = session.start_capture(start_sdk, args)
        except ExposureError as error:
            raise SystemExit(str(error)) from error
        packets = sdk_stream(pipe)
    else:
        if shutil.which("v4l2-ctl") is None:
            raise SystemExit("v4l2-ctl is missing; install package v4l-utils")
        if not os.path.exists(args.device):
            raise SystemExit(f"camera device not found: {args.device}")
        def open_raw_capture(raw_args):
            raw_process = start_capture(raw_args)
            return raw_process, raw_process.stdout
        process, pipe = session.start_capture(open_raw_capture, args)
        packets = (
            packet
            for jpeg, _ in composite_stream(pipe)
            for packet in ((1, 640, 480, jpeg),)
        )

    shown = 0
    started = time.monotonic()
    rgb_window = "HP60C RGB"
    depth_window = "HP60C Depth"
    if not args.headless:
        cv2.namedWindow(rgb_window, cv2.WINDOW_NORMAL)
        cv2.namedWindow(depth_window, cv2.WINDOW_NORMAL)
    frame = None
    depth_view = None
    fusion = None
    fused_frame = None
    fused_objects = None
    rgb_objects = None
    fused_sequence = -1
    pairer = SDKFramePairer()
    callback_markers_seen = False
    preview = None
    if args.headless and telemetry is not None and args.yolo_rgb and args.depth_fusion:
        # Reserve CPU time for USB, JPEG and the control service during large SIFT matches.
        cv2.setNumThreads(2)
        preview = session.start_worker(PreviewFusion, labels, args)
        last_raw = float('-inf')

    for frame_type, width, height, payload in packets:
        if frame_type == 4:
            callback_markers_seen = True
            pairer.push(4)
        elif frame_type == 5:
            pair = pairer.push(5)
            if args.yolo_rgb and args.depth_fusion and pair is not None:
                workers[1].submit(pair[0], pair[1])
        elif frame_type == 3:
            # Keep the two paths independent: unusable IR calibration must
            # never suppress valid RGB-only measurements.
            try:
                if not args.rgb_calibration:
                    k, distortion = parse_rgb_calibration(payload)
                    args.rgb_metrology = create_metrology(k, distortion)
                    print(f"RGB intrinsics ready: fx={k[0, 0]:.2f}; "
                          "RGB distance does not require IR depth", flush=True)
            except ValueError as error:
                if not args.rgb_calibration:
                    args.rgb_metrology = None
                print(f"RGB metrology disabled: {error}", flush=True)
            fused_sequence = -1
            try:
                calibration = parse_calibration(payload)
                if args.rgb_calibration and args.rgb_metrology is not None:
                    calibration["rgb_k"] = args.rgb_metrology.camera_matrix((480, 640))
                    calibration["rgb_distortion"] = args.rgb_metrology.distortion
                fusion = DepthFusion(calibration, args)
                print(
                    "depth-to-RGB calibration ready: "
                    f"depth fx={calibration['depth_k'][0, 0]:.2f}, "
                    f"RGB fx={calibration['rgb_k'][0, 0]:.2f}",
                    flush=True,
                )
            except ValueError as error:
                fusion = None
                print(f"depth fusion disabled: {error}", flush=True)
        elif frame_type == 1:
            if len(payload) == width * height * 3:
                frame = np.frombuffer(payload, dtype=np.uint8).reshape(height, width, 3).copy()
            else:
                frame = cv2.imdecode(
                    np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR
                )
            if frame is not None:
                pairer.push(1, frame)
                if (args.backend == "sdk" and args.yolo_rgb and args.depth_fusion
                        and not callback_markers_seen):
                    raise RuntimeError("SDK bridge lacks callback markers; rebuild with make -B")
                shown += 1
                elapsed = max(time.monotonic() - started, 1e-6)
                if args.yolo_rgb and not args.depth_fusion:
                    workers[1].submit(frame)
                    result, error = workers[1].result()
                    if error:
                        raise RuntimeError(error)
                    if result is not None:
                        frame = result["source"].copy()
                    rgb_objects = draw_yolo(frame, result, labels, "RGB", args)
                if not (args.yolo_rgb and args.depth_fusion):
                    draw_status(frame, f"Camera {shown / elapsed:.1f} fps", 27)
                    present(rgb_window, rgb_display_frame(frame,rgb_objects,args) if args.yolo_rgb
                               else exposure_display_frame(frame,args))
        elif frame_type == 2:
            depth = depth_to_array(payload, width, height)
            pairer.push(2, depth)
            depth_view = colorize_depth_array(
                depth, args.depth_min, args.depth_max
            )
            if args.yolo_depth:
                workers[2].submit(depth_view)
                result, error = workers[2].result()
                if error:
                    raise RuntimeError(error)
                draw_yolo(depth_view, result, labels, "Depth")
            present(depth_window, depth_view)

        if args.yolo_rgb and args.depth_fusion and frame is not None:
            result, error = workers[1].result()
            if error:
                raise RuntimeError(error)
            if preview is not None:
                if result is not None and result['sequence'] != fused_sequence:
                    fused_sequence = result['sequence']
                    preview.submit(result, fusion, args.rgb_metrology)
                ready = preview.take(args.rgb_metrology)
                if time.monotonic()-preview.last_completed > 20:
                    raise RuntimeError('No completed fusion for 20 s, restarting capture')
                now = time.monotonic()
                if ready is not None:
                    measured, fused_objects, rendered, meter = ready
                    telemetry.observations(measured, fused_objects, meter)
                    draw_status(rendered, f"Camera {shown/max(now-started,1e-6):.1f} fps", 27)
                    present(rgb_window, rendered)
                elif frame_type == 1 and preview.needs_raw(now) and now-last_raw >= telemetry.interval:
                    # Negative IDs never collide with an actual inference in the target cache.
                    # Clear actionable objects while continuing to serve live raw images.
                    last_raw = now
                    telemetry.observations(dict(sequence=-shown, captured_at=now,
                        source=frame, preview_only=True), [], None)
                    raw = frame.copy()
                    draw_status(raw, "Live RGB - waiting for fresh measurements", 27, (0, 215, 255))
                    present(rgb_window, rgb_display_frame(raw, None, args))
            elif result is not None and result["sequence"] != fused_sequence:
                fused_sequence = result["sequence"]
                fused_frame = result["source"].copy()
                geometry_started = time.perf_counter()
                fused_objects = draw_fused_yolo(fused_frame, result, labels, fusion, args)
                result = dict(result, geometry_ms=(time.perf_counter()-geometry_started)*1000)
                if telemetry is not None:
                    telemetry.observations(result, fused_objects, args.rgb_metrology)
                elapsed = max(time.monotonic() - started, 1e-6)
                draw_status(fused_frame, f"Camera {shown / elapsed:.1f} fps", 27)
                present(rgb_window, rgb_display_frame(fused_frame,fused_objects,args))
            elif fused_frame is None:
                waiting_frame = frame.copy()
                draw_status(waiting_frame, "RGB YOLO/depth fusion warming up", 54,
                            (0, 215, 255))
                present(rgb_window, rgb_display_frame(waiting_frame,None,args))

        key = -1 if args.headless else cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            break
        if key == ord("e"):
            args.rgb_outline = not args.rgb_outline
            fused_sequence = -1
            print(f"RGB outlines: {'on' if args.rgb_outline else 'off'}", flush=True)
        if key == ord("s"):
            os.makedirs(args.snapshot_dir, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            if frame is not None:
                path = os.path.join(args.snapshot_dir, f"hp60c_rgb_{stamp}.jpg")
                output_frame = fused_frame if fused_frame is not None else frame
                cv2.imwrite(path, rgb_display_frame(output_frame,fused_objects if fused_frame is not None else rgb_objects,args)
                            if args.yolo_rgb else output_frame)
                print(path)
            if depth_view is not None:
                path = os.path.join(args.snapshot_dir, f"hp60c_depth_{stamp}.png")
                cv2.imwrite(path, depth_view)
                print(path)

        if process.poll() is not None:
            break
    if shown == 0:
        raise SystemExit("no RGB frames received from the selected backend")


def main():
    profile_path = os.environ.get('HP60C_PROFILE_OUTPUT')
    profile = None
    if profile_path:
        import cProfile
        profile = cProfile.Profile(); profile.enable()
    try:
        with ViewerSession(cv2.destroyAllWindows) as session:
            run_viewer(session)
    finally:
        if profile is not None:
            profile.disable()
            os.makedirs(os.path.dirname(os.path.abspath(profile_path)), exist_ok=True)
            profile.dump_stats(profile_path)


if __name__ == "__main__":
    main()
