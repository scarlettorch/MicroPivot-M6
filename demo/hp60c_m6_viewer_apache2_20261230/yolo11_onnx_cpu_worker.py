#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""CPU ONNX worker using the same frame/result protocol as the RKNN worker."""
import os
import sys
import time

if os.environ.get("PYTHONNOUSERSITE") != "1":
    environment = os.environ.copy()
    environment["PYTHONNOUSERSITE"] = "1"
    os.execve(sys.executable, [sys.executable, *sys.argv], environment)

import cv2
import numpy as np
import onnxruntime as ort

from hp60c_live_view import (
    YOLO_REQUEST_HEADER, YOLO_REQUEST_MAGIC, YOLO_RESPONSE_HEADER,
    YOLO_RESPONSE_MAGIC, YOLO_DETECTION, read_exact,
)


def overlap(box, boxes):
    wh = np.maximum(0, np.minimum(box[2:], boxes[:, 2:]) - np.maximum(box[:2], boxes[:, :2]))
    intersection = wh.prod(1)
    union = np.maximum(0, box[2:] - box[:2]).prod() + np.maximum(0, boxes[:, 2:] - boxes[:, :2]).prod(1) - intersection
    return intersection / np.maximum(union, 1e-9)


def decode(outputs, model_width, model_height, confidence, nms):
    boxes, probabilities = [], []
    if len(outputs) != 9:
        raise ValueError("expected Rockchip YOLO11 nine-output ONNX")
    for branch in range(3):
        box, score, _ = outputs[branch * 3:branch * 3 + 3]
        _, channels, height, width = box.shape
        bins = channels // 4
        if channels % 4 or bins < 2 or score.shape[2:] != (height, width):
            raise ValueError("invalid DFL/score output shape")
        distribution = box.reshape(1, 4, bins, height, width)
        distribution = np.exp(distribution - distribution.max(2, keepdims=True))
        distribution /= distribution.sum(2, keepdims=True)
        distance = (distribution * np.arange(bins).reshape(1, 1, bins, 1, 1)).sum(2)[0]
        xx, yy = np.meshgrid(np.arange(width) + .5, np.arange(height) + .5)
        coords = np.stack((xx-distance[0], yy-distance[1], xx+distance[2], yy+distance[3]), axis=-1)
        coords *= np.array([model_width/width, model_height/height] * 2)
        boxes.append(coords.reshape(-1, 4))
        probabilities.append(score[0].transpose(1, 2, 0).reshape(-1, score.shape[1]))
    boxes = np.concatenate(boxes)
    probabilities = np.concatenate(probabilities)
    classes, scores = probabilities.argmax(1), probabilities.max(1)
    valid = scores >= confidence
    boxes, classes, scores = boxes[valid], classes[valid], scores[valid]
    selected = []
    for class_id in np.unique(classes):
        remaining = np.where(classes == class_id)[0]
        remaining = remaining[np.argsort(-scores[remaining])]
        while len(remaining):
            index = int(remaining[0])
            selected.append(index)
            rest = remaining[1:]
            remaining = rest[overlap(boxes[index], boxes[rest]) <= nms]
    return [(int(classes[i]), boxes[i], float(scores[i]))
            for i in sorted(selected, key=lambda k: -scores[k])[:128]]


def main():
    if len(sys.argv) != 5:
        raise SystemExit("usage: worker MODEL CONFIDENCE NMS LABEL_COUNT")
    model, confidence, nms, count = sys.argv[1:]
    confidence, nms, count = float(confidence), float(nms), int(count)
    options = ort.SessionOptions()
    options.intra_op_num_threads = int(os.environ.get("HP60C_ONNX_THREADS", "4"))
    options.inter_op_num_threads = 1
    cv2.setNumThreads(1)
    session = ort.InferenceSession(model, sess_options=options, providers=["CPUExecutionProvider"])
    input_info = session.get_inputs()[0]
    _, channel, model_height, model_width = input_info.shape
    if channel != 3 or len(session.get_outputs()) != 9 or session.get_outputs()[1].shape[1] != count:
        raise ValueError("model shape/class count does not match labels")
    print(f"ONNX CPU YOLO11 ready: {model_width}x{model_height}, {count} classes", file=sys.stderr, flush=True)
    source, destination = sys.stdin.buffer, sys.stdout.buffer
    while True:
        header = read_exact(source, YOLO_REQUEST_HEADER.size)
        if header is None:
            return
        magic, stream_id, width, height, size = YOLO_REQUEST_HEADER.unpack(header)
        if magic != YOLO_REQUEST_MAGIC or not (0 < width <= 4096 and 0 < height <= 4096) or size != width*height*3:
            raise ValueError("invalid frame request")
        payload = read_exact(source, size)
        if payload is None:
            return
        started = time.monotonic()
        image = np.frombuffer(payload, np.uint8).reshape(height, width, 3)
        scale = min(model_width/width, model_height/height)
        new_width, new_height = int(width*scale+.5), int(height*scale+.5)
        x_pad, y_pad = (model_width-new_width)//2, (model_height-new_height)//2
        padded = np.full((model_height, model_width, 3), 114, np.uint8)
        padded[y_pad:y_pad+new_height, x_pad:x_pad+new_width] = cv2.resize(image, (new_width, new_height))
        tensor = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None].astype(np.float32)/255.0
        outputs = session.run(None, {input_info.name: tensor})
        detections = []
        for class_id, box, score in decode(outputs, model_width, model_height, confidence, nms):
            box = (box - [x_pad, y_pad, x_pad, y_pad])/scale
            box[[0, 2]] = np.clip(box[[0, 2]], 0, width-1)
            box[[1, 3]] = np.clip(box[[1, 3]], 0, height-1)
            left, top, right, bottom = np.rint(box).astype(int)
            if right > left and bottom > top:
                detections.append((class_id, left, top, right, bottom, score))
        elapsed_us = min(2**32-1, int((time.monotonic()-started)*1e6))
        destination.write(YOLO_RESPONSE_HEADER.pack(YOLO_RESPONSE_MAGIC, stream_id, width, height, len(detections), elapsed_us))
        for detection in detections:
            destination.write(YOLO_DETECTION.pack(*detection))
        destination.flush()


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
