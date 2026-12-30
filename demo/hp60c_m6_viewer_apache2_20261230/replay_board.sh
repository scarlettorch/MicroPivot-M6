#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
mkdir -p .work/tmp
export TMPDIR="$PWD/.work/tmp" PYTHONNOUSERSITE=1 OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4
export LD_LIBRARY_PATH="$PWD/vendor/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec ../hp60c_runtime/venv/bin/python replay_midas.py \
 --midas-model "$PWD/model/npu_aux/midas_small_rk3576_fp16.rknn" \
 --track-encoder-rknn "$PWD/model/npu_aux/tam_encoder_512_rk3576_fp16.rknn" "$@"
