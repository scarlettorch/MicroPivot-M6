#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
if [[ "$(uname -m)" != aarch64 ]]; then
  echo 'Run this installer on the ARM64 board.' >&2
  exit 1
fi
runtime_dir="${HP60C_BOARD_RUNTIME:-$PWD/../hp60c_runtime}"
wheel_dir="${1:-$PWD/../board_runtime_wheels}"
mkdir -p "$runtime_dir/.work/tmp"
export TMPDIR="$runtime_dir/.work/tmp" PYTHONNOUSERSITE=1 PIP_NO_CACHE_DIR=1
export LD_LIBRARY_PATH="$PWD/vendor/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
/usr/bin/python3 -c 'import cv2,numpy; print("system cv2:",cv2.__version__)'
# --without-pip also works on the board image without python3.12-venv/ensurepip.
if [[ ! -x "$runtime_dir/venv/bin/python" ]]; then
  /usr/bin/python3 -m venv --without-pip --system-site-packages "$runtime_dir/venv"
fi
if [[ -d "$wheel_dir" ]]; then
  pip_wheel="$wheel_dir/pip-25.0.1-py3-none-any.whl"
  test -f "$pip_wheel"
  PYTHONPATH="$pip_wheel" "$runtime_dir/venv/bin/python" -m pip install \
    --no-index --find-links "$wheel_dir" -r requirements_arm64_cpu.txt
else
  echo "Offline ARM64 wheel directory missing: $wheel_dir" >&2
  exit 1
fi
"$runtime_dir/venv/bin/python" -m pip check
"$runtime_dir/venv/bin/python" - <<'PY'
import torch, torchvision, onnxruntime, cv2, hydra, numpy
from rknnlite.api import RKNNLite
print('ARM64 CPU:',torch.__version__,torchvision.__version__,onnxruntime.__version__,cv2.__version__,numpy.__version__)
assert torch.cuda.is_available() is False
PY
for name in midas_runtime efficienttam_runtime; do
  target="$PWD/../$name"
  mkdir -p "$target"
  if [[ ! -e "$target/venv" ]]; then
    ln -s ../hp60c_runtime/venv "$target/venv"
  fi
done
make -B -j2
if [[ "$(id -u)" == 0 ]]; then
  make install-udev
fi
echo 'Ready. ./run_board.sh --midas on --tracker efficienttam'
