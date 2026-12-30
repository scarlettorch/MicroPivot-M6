#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
desktop_user="${HP60C_DESKTOP_USER:?Set HP60C_DESKTOP_USER to the desktop user}"
desktop_uid="$(id -u "$desktop_user")"
if [[ "$(id -u)" == 0 ]]; then
  exec runuser -u "$desktop_user" -- env \
    XDG_RUNTIME_DIR="/run/user/$desktop_uid" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" \
    DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/$desktop_uid/bus" QT_QPA_PLATFORM=wayland \
    "$PWD/run_board.sh" "$@"
fi
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$desktop_uid}"
export WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" QT_QPA_PLATFORM=wayland
exec ./run_board.sh "$@"
