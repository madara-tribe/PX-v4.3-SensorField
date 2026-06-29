#!/usr/bin/env bash
# ============================================================
#  launch_px.sh  (旧 run.sh / launch 用)
#  役割     : colcon build 後に PX System (Night/Pattern-C) を起動する。
#  実行場所 : コンテナ内 /ros2_ws/work
#  実行順序 : docker_enter.sh でコンテナに入った後。
#
#  WATCH       : PIR wakeup (/px_wakeup) を待機。フレームは読み捨て
#  DETECT_TRACK: active 解像度で YOLO11 推論 → PD 制御 → サーボ指令
#
#  渡す引数は現行 inference.cpp / px3_system_launch.py が宣言している項目に統一。
#  Pattern-A 由来の死んだ引数 (watch_width / watch_height / motion_* /
#  preprocess_enable) は削除済み。
# ============================================================
set -e

ros2 launch px3_launch px3_system_launch.py \
  camera_path:=/dev/video/pir_camera \
  serial_port:=/dev/ttyACM0 \
  baudrate:=115200 \
  x_center_deg:=90.0 \
  y_center_deg:=90.0 \
  xmax:=150.0 xmin:=30.0 \
  ymax:=130.0 ymin:=50.0 \
  save_frames:=true \
  watch_fps:=2.0 \
  active_width:=1920 \
  active_height:=1080 \
  active_fps:=30.0 \
  lost_max_frames:=30 \
  conf_threshold:=0.25 \
  max_step_deg:=3.0 \
  kp_yaw:=0.3 \
  kd_yaw:=0.2 \
  kp_pitch:=0.3 \
  kd_pitch:=0.2
