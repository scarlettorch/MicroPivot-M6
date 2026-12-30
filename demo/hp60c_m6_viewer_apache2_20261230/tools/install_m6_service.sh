#!/usr/bin/env bash
# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
# Install the current directory's final USB Host M6 application, not a Gadget.
set -euo pipefail
app_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
desktop_user="${HP60C_DESKTOP_USER:?Set HP60C_DESKTOP_USER to the desktop user}"
if [[ "$(id -u)" != 0 ]]; then
  echo 'Run this installer as root on the board.' >&2
  exit 1
fi
install -d -o "$desktop_user" -g "$desktop_user" /etc/hp60c-m6 /home/"$desktop_user"/.local/state/hp60c-m6
if [[ ! -e /etc/hp60c-m6/config.json ]]; then
  default_config="$app_dir/config/m6_app.json"
  if [[ -f "$app_dir/config/m6_app_board.json" ]]; then default_config="$app_dir/config/m6_app_board.json"; fi
  install -m 0660 -o "$desktop_user" -g "$desktop_user" "$default_config" /etc/hp60c-m6/config.json
fi
# dialout grants CDC ACM access when an actual M6 is plugged into a Host port.
usermod -a -G dialout,video,plugdev "$desktop_user"
cat > /etc/udev/rules.d/99-hp60c-m6.rules <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="3482", ATTR{idProduct}=="6723", MODE="0660", GROUP="plugdev", TAG+="uaccess"
EOF
chmod 0644 /etc/udev/rules.d/99-hp60c-m6.rules
udevadm control --reload-rules
cat > /etc/systemd/system/hp60c-m6.service <<EOF
[Unit]
Description=HP60C chip vision and MicroPivot-M6 USB v9 application
After=local-fs.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$desktop_user
Group=$desktop_user
SupplementaryGroups=dialout video plugdev
WorkingDirectory=$app_dir
Environment=PYTHONNOUSERSITE=1
Environment=PYTHONUNBUFFERED=1
Environment=OMP_NUM_THREADS=4
Environment=OPENBLAS_NUM_THREADS=4
ExecStart=$app_dir/run_m6_app.sh --config /etc/hp60c-m6/config.json --state-dir /home/$desktop_user/.local/state/hp60c-m6
Restart=on-failure
RestartSec=3
KillMode=control-group
TimeoutStopSec=20

[Install]
WantedBy=multi-user.target
EOF
chmod 0644 /etc/systemd/system/hp60c-m6.service
desktop_home="$(getent passwd "$desktop_user" | cut -d: -f6)"
install -d -o "$desktop_user" -g "$desktop_user" "$desktop_home/.config/autostart"
cat > "$desktop_home/.config/autostart/hp60c-m6.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=HP60C and MicroPivot-M6
Comment=Chip vision and USB v9 preview dashboard
Exec=/usr/bin/xdg-open http://127.0.0.1:8765/
Terminal=false
X-GNOME-Autostart-enabled=true
X-GNOME-Autostart-Delay=5
EOF
chown "$desktop_user:$desktop_user" "$desktop_home/.config/autostart/hp60c-m6.desktop"
chmod 0644 "$desktop_home/.config/autostart/hp60c-m6.desktop"
systemctl daemon-reload
systemctl enable --now hp60c-m6.service
echo 'Enabled hp60c-m6.service. Missing USB/UVC/display does not stop the service.'
echo 'Dashboard: http://127.0.0.1:8765/ ; logs: journalctl -u hp60c-m6 -f'
