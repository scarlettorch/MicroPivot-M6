#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
runtime="$PWD/../midas_runtime"
mkdir -p "$runtime/.work"
export TMPDIR="$runtime/.work"
export PYTHONNOUSERSITE=1
/usr/bin/python3 -c 'import cv2, numpy'
if [[ ! -x "$runtime/venv/bin/python" ]]; then
  /usr/bin/python3 -m venv --system-site-packages "$runtime/venv"
fi
"$runtime/venv/bin/python" -m pip install --disable-pip-version-check -r requirements_midas_cpu.txt
expected=2d8c6cb8f415229daf1eb041024208e2608c9f98e17c81cc7c6ecb449c56fd58
if [[ ! -f "$runtime/model-small.onnx" ]]; then
  curl -fL --connect-timeout 15 --max-time 300 --retry 2 \
    https://github.com/isl-org/MiDaS/releases/download/v2_1/model-small.onnx \
    -o "$runtime/.work/model-small.onnx.part"
  printf '%s  %s\n' "$expected" "$runtime/.work/model-small.onnx.part" | sha256sum -c -
  mv "$runtime/.work/model-small.onnx.part" "$runtime/model-small.onnx"
fi
printf '%s  %s\n' "$expected" "$runtime/model-small.onnx" | sha256sum -c -
if [[ ! -f "$runtime/LICENSE" ]]; then
  curl -fL --connect-timeout 15 --max-time 60 \
    https://raw.githubusercontent.com/isl-org/MiDaS/v2_1/LICENSE -o "$runtime/LICENSE"
fi
"$runtime/venv/bin/python" -c 'from midas_inference import MidasONNX; import sys; MidasONNX(sys.argv[1]); print("MiDaS ONNX CPU ready; camera remains closed")' "$runtime/model-small.onnx"
echo 'Enable with: ./run_pc.sh --midas on'
