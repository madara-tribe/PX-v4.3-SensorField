# PX v4.3 — SensorField / Pattern-C (night, PIR + IR camera)

> **Archived.** Branch `night/pattern-C` of PX v4.3, kept as a development log.
> Overview of v4.3 and its CI: [default branch (Pattern-B) README](https://github.com/madara-tribe/PX-v4.3-SensorField).
> Current version: **[PX v4.4 — Jetson Tracker](https://github.com/madara-tribe/PX-v4.4-JetsonTracker)**.

Pattern-C is the **night pattern**: a PIR sensor wakes the system up, an IR USB camera sees the person in the dark, and YOLO11 detects them. It shares the control core and CI with Pattern-B, and it is the pattern that was moved to the Jetson Orin Nano in v4.4.

## Patterns (branches)

v4.3 was developed as three patterns that share one control core (px2 / px3). Each pattern is a branch.

| | [Pattern-A](https://github.com/madara-tribe/PX-v4.3-SensorField/tree/day/pattern-A) | [Pattern-B (`day/pattern-B`, default)](https://github.com/madara-tribe/PX-v4.3-SensorField) | **Pattern-C (`night/pattern-C`, this branch)** |
|---|---|---|---|
| Use | Day | Day | Night |
| Camera | Logitech Brio (RGB) | Logitech Brio (RGB) | ELP IR USB camera (`32e4:9230`) |
| Wake-up | Frame differencing in WATCH | **PIR sensor** (SB612B, `watch_node`) | PIR sensor |
| Detector | YOLOv7-tiny (ONNX, CPU) | YOLOv7-tiny (ONNX, CPU) | YOLO11 (ONNX, CPU) |
| Nodes | px2 + px3 | px2 + px3 + `watch_node` | px2 + px3 + `watch_node` |
| CI | format, lint, parameter contract | + MuJoCo simulation, colcon build | + MuJoCo simulation, colcon build |
| Main work | Pendulum fix, 3 s camera delay | PIR wake-up, re-tracking analysis, CI and simulation | Night detection, camera regression, Point1 control fixes |

Pattern-C continued as [v4.4 on the Jetson Orin Nano](https://github.com/madara-tribe/PX-v4.4-JetsonTracker).

## What this pattern achieved

- **Night-time tracking.** IR camera (ELP, `32e4:9230`) with YOLO11 instead of the Brio with YOLOv7-tiny, woken up by the PIR sensor through `watch_node`.
- **Fixed a camera regression.** PIR fired and px2 entered DETECT, but no frame was captured, so the system kept switching WATCH ↔ DETECT. The cause was in how px2 opened the camera, not the hardware: open with `cv::CAP_V4L2`, request MJPG, and re-apply the camera settings on entering DETECT. Report: [docs/dev-log/PIR_camera_issue_report.md](docs/dev-log/PIR_camera_issue_report.md).
- **Point1: track accurately and do not lose the target.** Fixed a bug where the accumulator moved `pos_deg` even inside the dead zone, retuned the dead zone (1.5° → 2.0°) and `max_step_deg`, and stopped `publishState()` from blocking on the ACK. Measured on the hardware: `max_step_deg` up to 3.0 stops at once but tracks slowly; 5.0 oscillates and settles in about 5 s; 8.0 does not settle. These fixes were then ported to Pattern-B. Report: [docs/dev-log/2026-08-06_point1/](docs/dev-log/2026-08-06_point1/px_point1_verification_report.md).
- **Stable device names.** A udev rule kit gives the IR camera a fixed name (`/dev/video/pir_camera`) and handles its second, metadata-only video node ([tools/pir_udev_kit/](tools/pir_udev_kit/README.md)).
- **Two AI code reviews** of the whole stack, with every Critical / High finding re-checked against the source ([docs/dev-log/](docs/dev-log/README.md)).

## Known limits (carried over to v4.4)

- The camera calibration is 1280×720 while the camera runs at 1920×1080, and it was not re-taken with the IR camera.
- The largest box is tracked, with no ID tracking, so the tracker can switch to another person.
- The PIR module needs 5–13 s before it can trigger again (found in Pattern-B).

## System

```
PIR (SB612B) ─▶ Arduino D2 ──Telemetrix──▶ px3 ──/pir/state──▶ watch_node ──/px_wakeup──▶ px2
IR camera (/dev/video/pir_camera) ──────────────────────────────────────────────────────▶ px2: WATCH ↔ DETECT_TRACK
px2 (YOLO11 → PD) ──inference──▶ px3 ──Telemetrix──▶ Arduino D10 / D9 ─▶ pan / tilt servos
```

Hardware: Ubuntu PC (CPU inference), ROS 2 Foxy in Docker (Ubuntu 20.04), ELP IR USB camera, Arduino UNO
with Telemetrix4Arduino, two hobby servos, PIR sensor SB612B.

## Repository layout

| Path | Content |
|---|---|
| `SeamlessTrack/src/` | ROS 2 packages: `px2`, `px3` (with `watch_node`), `px3_launch`, `custom_msgs` |
| `SeamlessTrack/launch_px.sh` | Launch with the hardware settings (gains, `max_step_deg`, `conf_threshold`) |
| `SeamlessTrack/setup_serial.sh` | Opens `/dev/ttyACM0` for the container (run on the host) |
| `calibration/` | IR camera intrinsics, servo calibration, PIR check |
| `camera_calib_kit/` | Checkerboard capture and calibration scripts |
| `tools/pir_udev_kit/` | udev rule and scripts for the IR camera |
| `ci_checks/` | Parameter contract checker, its tests, `run_local.sh` |
| `simulation/` | MuJoCo model and tests used by CI ([README](simulation/README.md)) |
| `docs/` | [CI](docs/ci.md), [development log](docs/dev-log/README.md) |
| `Docker/` | Build and run environment |

## Run (for reference)

Model files are not included. Export YOLO11n to ONNX (640×640) as `SeamlessTrack/src/px2/weights/yolo11.onnx`.
YOLO11 is by Ultralytics (AGPL-3.0); its weights are not included here.

```bash
./SeamlessTrack/setup_serial.sh              # on the host
cd Docker && make
PX_WORKSPACE=/path/to/ros2_ws ./docker_enter.sh   # mounted at /ros2_ws in the container
# inside the container, in the SeamlessTrack folder
colcon build && source install/setup.bash
./launch_px.sh
```

## PX evolution

| Version | What changed | Hardware |
|---|---|---|
| v4.0 DeepTrack | First end-to-end pipeline: YOLOv7-tiny + MiDaS depth → 1-axis servo | PC, USB camera, Arduino |
| v4.1 SmoothTrack | Pixel-to-angle control (no depth model), SORT tracker, ACK handshake | PC, Logitech Brio, Arduino |
| v4.2 SeamlessTrack | 2-axis pan-tilt, servo node rewritten in C++, WATCH ↔ DETECT_TRACK state machine | PC, Logitech Brio, Arduino |
| **v4.3 SensorField (this repo)** | PIR wake-up, day/night patterns (A/B/C), CI and simulation tests | PC, Brio or IR camera, Arduino, PIR |
| v4.4 Jetson Tracker | Runs on Jetson Orin Nano, TensorRT FP16 (about 10 ms per frame) | Jetson Orin Nano, IR camera, Arduino, PIR |

## License

MIT. See [LICENSE](LICENSE). The Arduino runs Telemetrix4Arduino (GNU AGPL v3, https://github.com/MrYsLab/Telemetrix4Arduino), which is not included here.
