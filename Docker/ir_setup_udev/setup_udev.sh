#!/bin/bash
set -euo pipefail

RULE_DST="/etc/udev/rules.d/99-pir-camera.rules"
TARGET_USER="${SUDO_USER:-$USER}"

RULE_CONTENT='SUBSYSTEM=="video4linux", ATTRS{idVendor}=="32e4", ATTRS{idProduct}=="9230", ATTR{index}=="0", GROUP="video", MODE="0660", SYMLINK+="video/pir_camera"'

echo "[1/5] Install udev rule to ${RULE_DST}"
echo "$RULE_CONTENT" | sudo tee "$RULE_DST" > /dev/null

echo "[2/5] Reload udev rules"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=video4linux

echo "[3/5] Add user '$TARGET_USER' to video group"
if id -nG "$TARGET_USER" | tr ' ' '\n' | grep -qx video; then
  echo "INFO: '$TARGET_USER' is already in group 'video'"
else
  sudo usermod -aG video "$TARGET_USER"
  echo "INFO: added '$TARGET_USER' to group 'video'"
  echo "INFO: log out/in once, or run: newgrp video"
fi

echo "[4/5] Verify device link"
ls -l /dev/video/pir_camera || true
readlink -f /dev/video/pir_camera || true

echo "[5/5] Verify permissions"
REAL_DEV="$(readlink -f /dev/video/pir_camera || true)"
if [[ -n "$REAL_DEV" && -e "$REAL_DEV" ]]; then
  ls -l "$REAL_DEV"
  stat -c 'mode=%a user=%U group=%G' "$REAL_DEV"
fi

echo "Done."
