#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
mkdir -p .work/tmp
export TMPDIR="$PWD/.work/tmp"
export PYTHONNOUSERSITE=1
make hp60c_sdk_bridge
exec /usr/bin/python3 hp60c_live_view.py \
  --yolo-worker "$PWD/yolo11_onnx_cpu_worker" \
  --yolo-model "$PWD/../yolo11_pcb_train/artifacts/four_parts_v2_20261101/pcb_yolo11n_rkopt.onnx" \
  --yolo-labels "$PWD/model/pcb_labels.txt" \
  --yolo-rgb on --yolo-depth off --depth-fusion on --yolo-confidence 0.9 "$@"
