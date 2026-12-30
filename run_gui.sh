#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
if [[ ! -s MCUMain/build/libm6.so ]]; then
  cmake -S MCUMain -B MCUMain/build -DCMAKE_BUILD_TYPE=Release
  cmake --build MCUMain/build --target m6 -j 4
fi
cd GUI
exec "${FLUTTER_BIN:-flutter}" run -d linux "$@"
