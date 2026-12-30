#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
runtime_dir="${HP60C_ETAM_RUNTIME:-$PWD/../efficienttam_runtime}"
# Keep the main program's default: enable only with --tracker efficienttam.
exec ./run_pc.sh \
  --tracking-python "$runtime_dir/venv/bin/python" \
  --track-repository "$runtime_dir/EfficientTAM" \
  --track-checkpoint "$runtime_dir/efficienttam_ti_512x512.pt" "$@"
