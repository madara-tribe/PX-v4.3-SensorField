#!/bin/bash
# ============================================================
#  run.sh — PX System Night/Pattern-C : Docker 起動スクリプト
#
#  ホストの udev symlink (/dev/video/pir_camera) から実キャプチャ
#  ノードを解決し、コンテナ内へ launch が期待する名前
#  (/dev/video/pir_camera) と同名でマッピングする。
#
#  前提: setup_udev.sh が完了し /dev/video/pir_camera が存在すること
# ============================================================
set -e

ARDUINO_DEV="/dev/ttyACM0"
UDEV_SYMLINK="/dev/video/pir_camera"
CONTAINER_CAM="/dev/video/pir_camera"   # コンテナ内デバイス名 = launch の camera_path と一致させる

# -------------------- カメラ解決 --------------------
if [[ -L "$UDEV_SYMLINK" ]]; then
  PIR_DEV=$(readlink -f "$UDEV_SYMLINK")
  echo "INFO: Resolved PIR_DEV=${PIR_DEV} from symlink ${UDEV_SYMLINK}"
elif [[ -e "$UDEV_SYMLINK" ]]; then
  PIR_DEV="$UDEV_SYMLINK"
  echo "INFO: UDEV_SYMLINK is a real device node: ${PIR_DEV}"
else
  echo "ERROR: ${UDEV_SYMLINK} not found. Run udev setup first:"
  echo "  sudo cp 99-pir_camera.rules /etc/udev/rules.d/"
  echo "  sudo udevadm control --reload-rules && sudo udevadm trigger"
  exit 1
fi

if [[ ! -e "$PIR_DEV" ]]; then
  echo "ERROR: Resolved device '${PIR_DEV}' not found on host. Check camera connection."
  exit 1
fi

# -------------------- Arduino 確認 --------------------
if [[ ! -e "$ARDUINO_DEV" ]]; then
  echo "ERROR: ${ARDUINO_DEV} not found on host."
  exit 1
fi

# -------------------- X11 許可 --------------------
xhost +local:docker

# -------------------- コンテナ起動 --------------------
docker run -it --rm \
  --net=host \
  --privileged \
  --env="DISPLAY=$DISPLAY" \
  --volume="/tmp/.X11-unix:/tmp/.X11-unix:rw" \
  --device="${PIR_DEV}:${CONTAINER_CAM}" \
  --device="${ARDUINO_DEV}:${ARDUINO_DEV}" \
  --group-add video \
  --group-add dialout \
  -v /home/hagi/Downloads/place/pC_place/:/ros2_ws \
  test:latest
