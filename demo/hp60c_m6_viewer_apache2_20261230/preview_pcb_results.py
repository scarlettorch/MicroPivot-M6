#!/usr/bin/env python3
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""Replay saved INT8 simulator detections through the current fusion renderer.

The right panel uses explicitly synthetic geometry, never recorded distance.
This checks integration without claiming to execute RK3576 NPU inference.
"""
import argparse
import json
from pathlib import Path

import hp60c_live_view as viewer

cv2, np = viewer.cv2, viewer.np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--predictions", type=Path, required=True)
    parser.add_argument("--dataset-root", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    options = parser.parse_args()
    if options.output_dir.exists():
        raise SystemExit("output directory exists; choose a new name to preserve results")
    # Use exactly the viewer's current model, labels, and geometry defaults.
    import sys
    sys.argv = [sys.argv[0]]
    args = viewer.parse_args()
    labels = viewer.load_labels(args.yolo_labels)
    manifest = json.loads((Path(args.yolo_model).parent / "pcb_model.json").read_text())
    if labels != manifest["classes"]:
        raise SystemExit("label manifest mismatch")
    records = json.loads(options.predictions.read_text())
    options.output_dir.mkdir(parents=True)
    values = [500, 500, 320, 240] * 2 + [1, 0, 0, 0, 1, 0, 0, 0, 1] + [0] * 13
    calibration = viewer.parse_calibration(viewer.SDK_CALIBRATION.pack(*values))
    fusion = viewer.DepthFusion(calibration, args)
    yy, xx = np.mgrid[0:480, 0:640]
    # Plane through RGB optical axis at 1m, with 20 degree x tilt.
    depth = (1000.0 / (1.0 - np.tan(np.deg2rad(20.0)) * (xx - 320) / 500)).astype(np.float32)
    report = []
    for index, record in enumerate(records):
        image = cv2.imread(str(options.dataset_root / record["image"]))
        if image is None or image.shape != (480, 640, 3):
            raise RuntimeError(f"cannot read 640x480 test image: {record['image']}")
        detections = []
        for prediction in record["rknn_int8"]:
            class_id = prediction["class_id"]
            if not 0 <= class_id < len(labels) or prediction["name"] != labels[class_id]:
                raise RuntimeError("INT8 prediction classes do not match packaged labels")
            detections.append((class_id, *prediction["box"], prediction["confidence"]))
        result = dict(detections=detections, context=None, inference_ms=0.0, fps=0.0)
        rgb_panel = image.copy()
        viewer.draw_fused_yolo(rgb_panel, result, labels, None, args)
        viewer.draw_status(rgb_panel, "Saved INT8 predictions / no real depth", 27)
        synthetic_panel = image.copy()
        result["context"] = depth
        viewer.draw_fused_yolo(synthetic_panel, result, labels, fusion, args)
        viewer.draw_status(synthetic_panel, "SYNTHETIC depth: 1m at axis / tilt 20deg", 27, (0, 215, 255))
        filename = f"preview_{index:02d}.jpg"
        if not cv2.imwrite(str(options.output_dir / filename), np.hstack((rgb_panel, synthetic_panel))):
            raise RuntimeError(f"cannot save {filename}")
        pixels, points = fusion.registered_cloud(depth, image.shape)
        measurements = []
        for class_id, left, top, right, bottom, confidence in detections:
            measurement = fusion.measure(pixels, points, (left, top, right, bottom))
            if measurement and measurement["tilt_deg"] is not None:
                assert abs(measurement["tilt_deg"] - 20.0) < 0.2, measurement
            measurements.append({"class": labels[class_id], "depth_available": measurement is not None,
                                 "tilt_deg": measurement["tilt_deg"] if measurement else None})
        report.append(dict(image=record["image"], preview=filename, synthetic_measurements=measurements))
    (options.output_dir / "report.json").write_text(json.dumps({
        "note": "Replayed prior INT8 simulator detections; geometry is SYNTHETIC. No NPU/hardware test.",
        "model_sha256": manifest["sha256"], "classes": labels, "images": report,
    }, indent=2) + "\n")
    print(f"PCB renderer integration: PASS ({len(report)} images); {options.output_dir}")


if __name__ == "__main__":
    main()
