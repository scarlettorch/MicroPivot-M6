#!/usr/bin/env bash
# Local port handoff. This script never enables a motor, sends a hold, or resumes a trial.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
device=/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Wrist_30313939303551100018000F-if00
case "${1:-}" in
  review)
    # A bounded readout after a completed trial. Never take over a busy port.
    [[ -c "$device" ]] || { echo "未检测到 v13 主控。"; exit 1; }
    if fuser -s "$device"; then echo "串口正在使用，未开始复核。"; exit 1; fi
    exec .venv/bin/python arm_review.py
    ;;
  view)
    if systemctl --user is-active --quiet m6-readonly.service; then
      echo "实机镜像已在运行。打开 http://127.0.0.1:8766/"
      exit 0
    fi
    [[ -c "$device" ]] || { echo "未检测到 v13 主控。"; exit 1; }
    if fuser -s "$device"; then echo "串口被占用，请勿在试验中打开镜像。"; exit 1; fi
    exec systemd-run --user --collect --unit=m6-readonly --working-directory="$PWD" "$PWD/.venv/bin/python" "$PWD/m6.py" live "$device"
    ;;
  panel|station)
    # Check the local file first. Leave monitoring up if there is no workcell yet.
    .venv/bin/python - <<'PY'
from j6_panel import Workcell
try:
    Workcell()
except (ValueError,OSError,OverflowError,RecursionError) as exc:
    raise SystemExit(f"请先在 http://127.0.0.1:8766/#workcell 核实并保存本机工作区。{exc}")
PY
    ;;
  check|timeout-ram) ;;
  *) echo "用法  ./wrist_session.sh view | check | timeout-ram | panel | station | review"; exit 2 ;;
esac
[[ -c "$device" ]] || { echo "未检测到已登记的 v13 主控。"; exit 1; }
if systemctl --user is-active --quiet m6-readonly.service; then
  systemctl --user stop m6-readonly.service
fi
# Do not restart any polling automatically after a trial or uncertain stop.
case "$1" in
  check) exec .venv/bin/python drive_timeout.py --wrist ;;
  timeout-ram) exec .venv/bin/python drive_timeout.py --wrist --apply-100ms ;;
  panel) exec .venv/bin/python j6_panel.py ;;
  station) exec .venv/bin/python j6_panel.py --station ;;
esac
