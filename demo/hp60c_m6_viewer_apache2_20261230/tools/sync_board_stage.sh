#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
: "${ADB_SERIAL:?Set ADB_SERIAL to the target board serial}"
app_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
desktop_user="${HP60C_DESKTOP_USER:-user}"
stage="${1:-/home/$desktop_user/hp60c_m6_viewer}"
archive="$app_dir/../hp60c_m6_viewer_update.tar.gz"
remote_archive="${stage}.tar.gz"
tar -czf "$archive" --exclude=vendor --exclude=.work --exclude=__pycache__ -C "$app_dir/.." "$(basename "$app_dir")"
adb -s "$ADB_SERIAL" push "$archive" "$remote_archive"
adb -s "$ADB_SERIAL" shell "mkdir -p '$(dirname "$stage")' && tar -xzf '$remote_archive' -C '$(dirname "$stage")' && rm -f '$remote_archive'"
printf 'Installed staging copy at %s\n' "$stage"
