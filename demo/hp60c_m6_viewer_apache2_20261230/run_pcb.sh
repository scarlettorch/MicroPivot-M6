#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
/usr/bin/python3 check_pcb_model.py
# A copied directory may contain executables built on the other CPU architecture.
if /usr/bin/python3 - <<'PY'
import platform, struct
from pathlib import Path
machine = platform.machine()
expected = {"aarch64": 183, "x86_64": 62}.get(machine)
targets = ["hp60c_sdk_bridge"] + (["yolo11_rknn_worker"] if machine == "aarch64" else [])
for target in targets:
    path = Path(target)
    if path.exists():
        header = path.read_bytes()[:20]
        if len(header) < 20 or header[:4] != b"\x7fELF" or struct.unpack_from("<H", header, 18)[0] != expected:
            raise SystemExit(1)
PY
then
    make -j2
else
    make -B -j2
fi
exec /usr/bin/python3 hp60c_live_view.py "$@"
