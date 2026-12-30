#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
app_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$app_dir/run_pc.sh" \
  --yolo-model "$app_dir/../yolo11_pcb_train/artifacts/four_parts_v3_20261221/model_rkopt.onnx" \
  --yolo-labels "$app_dir/../yolo11_pcb_train/artifacts/four_parts_v3_20261221/classes.txt" "$@"
