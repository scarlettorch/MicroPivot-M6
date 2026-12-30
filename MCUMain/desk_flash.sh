#!/bin/sh
# Build, package and flash the M6_DESK_MOVE joint-program firmware.
set -eu
cd "$(dirname "$0")"
# Use an activated Zephyr workspace, or the workspace virtual environment.
if [ -r ../../.venv/bin/activate ]; then
    . ../../.venv/bin/activate
fi
probe=${JLINK_SN:-59521599}
west build -b fk723m1_zgt6/stm32h723xx -d build/joint-desk-h723 firmware \
	-- -DM6_JOINT_PROGRAM=ON -DM6_DESK_MOVE=ON -DM6_AUX_INPUT=OFF
pkg="build/joint-desk-package-$(date +%Y%m%d-%H%M%S)"
python firmware/package_joint.py build/joint-desk-h723 "$pkg" --desk
flash="build/flash-desk-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$flash"
cp firmware/install-desk.jlink "$flash/install.jlink"
cp firmware/reset-desk.jlink "$flash/reset.jlink"
cp "$pkg"/m6-joint.hex "$flash"/
cd "$flash"
JLinkExe -NoGui 1 -SelectEmuBySN "$probe" -device STM32H723ZG -if SWD \
	-speed 4000 -AutoConnect 1 -ExitOnError 1 -CommanderScript install.jlink \
	>install.txt 2>&1
JLinkExe -NoGui 1 -SelectEmuBySN "$probe" -device STM32H723ZG -if SWD \
	-speed 4000 -AutoConnect 1 -ExitOnError 1 -CommanderScript reset.jlink \
	>reset.txt 2>&1
echo "flashed $pkg -> $flash"
