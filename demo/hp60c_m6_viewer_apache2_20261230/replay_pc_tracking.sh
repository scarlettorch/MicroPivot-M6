#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
runtime_dir="${HP60C_ETAM_RUNTIME:-$PWD/../efficienttam_runtime}"
mkdir -p .work/tmp
export TMPDIR="$PWD/.work/tmp" PYTHONNOUSERSITE=1
exec "$runtime_dir/venv/bin/python" replay_efficienttam.py \
  --yolo-model "$PWD/../yolo11_pcb_train/artifacts/four_parts_v2_20261101/pcb_yolo11n_rkopt.onnx" \
  --labels "$PWD/model/pcb_labels.txt" \
  --repository "$runtime_dir/EfficientTAM" \
  --checkpoint "$runtime_dir/efficienttam_ti_512x512.pt" "$@"
