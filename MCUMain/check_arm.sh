#!/usr/bin/env bash
# Known USB identity only. This command never writes to the arm or changes a lock.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
device=/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Read_Only_30313939303551100018000F-if00
commission=/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Commission_30313939303551100018000F-if00
if [[ -c "$commission" ]]; then
  device="$commission"
fi
wrist=/dev/serial/by-id/usb-MCU_Main_MicroPivot-M6_Wrist_30313939303551100018000F-if00
if [[ -c "$wrist" ]]; then
  device="$wrist"
fi
if [[ $# -gt 1 || (${1-} != "" && ${1-} != "--bench") ]]; then
  echo "用法  ./check_arm.sh [--bench]" >&2
  exit 2
fi
if [[ ! -c "$device" ]]; then
  echo "未找到已登记的 M6 主控。请核对主控供电、USB 数据线及 /dev/serial/by-id。不会连接其他串口。" >&2
  exit 1
fi
if command -v fuser >/dev/null && fuser -s "$device"; then
  echo "串口正被占用。请先关闭实机镜像或串口终端。" >&2
  exit 1
fi
report="build/readings/commission-$(date +%Y%m%d-%H%M%S).json"
printf '本轮只读检查记录将写入 %s\n' "$report"
exec .venv/bin/python commission.py --device "$device" --report "$report" "$@"
