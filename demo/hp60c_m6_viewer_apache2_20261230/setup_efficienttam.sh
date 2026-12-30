#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
app_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
runtime_dir="${HP60C_ETAM_RUNTIME:-$app_dir/../efficienttam_runtime}"
repo_revision=abcd061ebd3cc6e7527d152d75b890126aaa53f6
checkpoint_sha256=7d4d652a465f0081391050932f45d8a66768ccc99c8ea393ce8a5927e83f3b9b
if [[ "$(uname -m)" != x86_64 ]]; then
  echo 'This installer is for the tested x86_64 CPU pipeline. RKNN EfficientTAM is not implemented.' >&2
  exit 1
fi
mkdir -p "$runtime_dir/.work/tmp"
export TMPDIR="$runtime_dir/.work/tmp" PYTHONNOUSERSITE=1 PIP_NO_CACHE_DIR=1
if [[ ! -x "$runtime_dir/venv/bin/python" ]]; then
  /usr/bin/python3 -m venv "$runtime_dir/venv"
fi
"$runtime_dir/venv/bin/python" -m pip install \
  --extra-index-url https://download.pytorch.org/whl/cpu \
  -r "$app_dir/requirements_efficienttam_cpu.txt"
if [[ ! -d "$runtime_dir/EfficientTAM/.git" ]]; then
  git clone --depth 1 --filter=blob:none --sparse \
    https://github.com/yformer/EfficientTAM.git "$runtime_dir/EfficientTAM"
fi
if ! git -C "$runtime_dir/EfficientTAM" diff --quiet || ! git -C "$runtime_dir/EfficientTAM" diff --cached --quiet; then
  echo 'EfficientTAM checkout has local changes; preserve them before rerunning setup.' >&2
  exit 1
fi
git -C "$runtime_dir/EfficientTAM" sparse-checkout set efficient_track_anything checkpoints
if [[ "$(git -C "$runtime_dir/EfficientTAM" rev-parse HEAD)" != "$repo_revision" ]]; then
  git -C "$runtime_dir/EfficientTAM" fetch --depth 1 origin "$repo_revision"
  git -C "$runtime_dir/EfficientTAM" checkout --detach "$repo_revision"
fi
checkpoint="$runtime_dir/efficienttam_ti_512x512.pt"
if [[ ! -f "$checkpoint" ]] || [[ "$(sha256sum "$checkpoint" | cut -d ' ' -f1)" != "$checkpoint_sha256" ]]; then
  curl -fL --retry 3 --connect-timeout 15 --max-time 600 \
    https://huggingface.co/yunyangx/efficient-track-anything/resolve/main/efficienttam_ti_512x512.pt \
    -o "$checkpoint.partial"
  printf '%s  %s\n' "$checkpoint_sha256" "$checkpoint.partial" | sha256sum -c -
  mv -- "$checkpoint.partial" "$checkpoint"
fi
"$runtime_dir/venv/bin/python" -m pip check
printf 'EfficientTAM CPU ready. Enable explicitly: %s/run_pc_tracking.sh --tracker efficienttam\n' "$app_dir"
