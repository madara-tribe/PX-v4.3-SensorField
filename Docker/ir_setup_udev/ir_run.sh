#!/bin/bash
set -euo pipefail

ARDUINO_DEV="/dev/ttyACM0"
PIR_UDEV_SYMLINK="/dev/video/pir_camera"
HOST_USER="${SUDO_USER:-$USER}"

if [[ -L "$PIR_UDEV_SYMLINK" ]]; then
  PIR_DEV=$(readlink -f "$PIR_UDEV_SYMLINK")
  echo "INFO: Resolved PIR_DEV=${PIR_DEV} from symlink ${PIR_UDEV_SYMLINK}"
elif [[ -e "$PIR_UDEV_SYMLINK" ]]; then
  PIR_DEV="$PIR_UDEV_SYMLINK"
  echo "INFO: PIR_UDEV_SYMLINK is a real device node: ${PIR_DEV}"
else
  echo "ERROR: ${PIR_UDEV_SYMLINK} not found. Run setup_udev_updated.sh first."
  exit 1
fi

if [[ ! -e "$PIR_DEV" ]]; then
  echo "ERROR: Resolved device '${PIR_DEV}' not found on host."
  exit 1
fi

if [[ ! -e "$ARDUINO_DEV" ]]; then
  echo "ERROR: ${ARDUINO_DEV} not found on host."
  exit 1
fi

if ! id -nG "$HOST_USER" | tr ' ' '\n' | grep -qx video; then
  echo "ERROR: user '$HOST_USER' is not in group 'video'"
  echo "Run ./setup_udev_updated.sh and then log out/in once (or run: newgrp video)"
  exit 1
fi

VIDEO_GID="$(stat -c '%g' "$PIR_DEV")"
TTY_GID="$(stat -c '%g' "$ARDUINO_DEV")"

echo "INFO: PIR device perms: $(stat -c 'mode=%a user=%U group=%G' "$PIR_DEV")"
echo "INFO: Arduino perms   : $(stat -c 'mode=%a user=%U group=%G' "$ARDUINO_DEV")"
echo "INFO: host user groups : $(id -nG "$HOST_USER")"
echo "INFO: using group-add GIDs: video=${VIDEO_GID}, tty=${TTY_GID}"

xhost +local:docker

docker run -it --rm \
  --net=host \
  --privileged \
  --env="DISPLAY=$DISPLAY" \
  --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
  --device="${PIR_DEV}:/dev/video/pir_camera" \
  --device="${ARDUINO_DEV}:/dev/ttyACM0" \
  --group-add="${VIDEO_GID}" \
  --group-add="${TTY_GID}" \
  -v /home/hagi/Downloads/place/:/ros2_ws \
  test:latest
