# PX v4.3 — SensorField / Pattern-A (day, motion wake-up)

> **Archived.** Branch `day/pattern-A` of PX v4.3, kept as a development log.
> Overview of v4.3 and its CI: [default branch (Pattern-B) README](https://github.com/madara-tribe/PX-v4.3-SensorField).
> Current version: **[PX v4.4 — Jetson Tracker](https://github.com/madara-tribe/PX-v4.4-JetsonTracker)**.

Pattern-A is the day pattern with **no extra sensor**: a single RGB camera (Logitech Brio) both watches for motion (frame differencing) and tracks the person (YOLOv7-tiny + PD control). It is the direct successor of v4.2, and the branch where the control problems of v4.2 were first fixed and CI was first added.

## Patterns (branches)

v4.3 was developed as three patterns that share one control core (px2 / px3). Each pattern is a branch.

| | **Pattern-A (`day/pattern-A`, this branch)** | [Pattern-B (`day/pattern-B`, default)](https://github.com/madara-tribe/PX-v4.3-SensorField) | [Pattern-C](https://github.com/madara-tribe/PX-v4.3-SensorField/tree/night/pattern-C) |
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

- **Stopped the pendulum oscillation.** With v4.2's settings the servo kept swinging around a still person. Six causes were found: PD gain and step so large that the output saturated (so the D term had no effect), no `dt` in the PD update, a derivative spike when DETECT starts, an ACK sent before the servo had moved, no dead zone, and the camera falling back to 5 fps. Fixes MA–ME were kept (dt-normalized D term, derivative reset, wait for servo arrival, 1.5° dead zone, smaller gains and step). The MJPEG change (MF) made detection worse and was dropped. Report: [docs/dev-log/px_pendulum_fix_report_en.md](docs/dev-log/px_pendulum_fix_report_en.md).
- **Cut the WATCH → DETECT delay from about 3 s.** A person stays in view for only 1–2 s, but switching from 320×240 to 1920×1080 re-initialized the camera (2–2.5 s). Now the resolution is set once at start-up and WATCH downscales with `cv::resize()`; `watch_fps` went from 2 to 10. The expected delay is under 100 ms. Report: [docs/dev-log/px_camera_delay_fix_report.md](docs/dev-log/px_camera_delay_fix_report.md).
- **First CI for PX.** clang-format, ruff and a checker that compares the launch file with every C++ `declare_parameter`. See [docs/ci.md](docs/ci.md).
- **Servo calibration tools.** `calibration/` measures the servo range, center and backlash; the results set the launch parameters.

## System

```
USB camera ─▶ px2: WATCH (frame differencing, downscaled) ↔ DETECT_TRACK (YOLOv7-tiny → PD) ──inference──▶ px3 ──Telemetrix──▶ Arduino ─▶ pan / tilt servos
```

px3 runs inside the px2 process. Hardware: Ubuntu PC (CPU inference), ROS 2 Foxy in Docker (Ubuntu 20.04),
Logitech Brio, Arduino UNO with Telemetrix4Arduino, two hobby servos (X = D10, Y = D9).

## Repository layout

| Path | Content |
|---|---|
| `SeamlessTrack/src/` | ROS 2 packages: `px2`, `px3`, `px3_launch`, `custom_msgs` |
| `SeamlessTrack/run.sh` | Launch with the hardware settings |
| `calibration/` | Servo calibration (single / dual / 360°) and backlash test |
| `ci_checks/` | Parameter contract checker, its tests, `run_local.sh` |
| `Docker/brio_setup_udev/` | udev rule and setup script for the Brio camera |
| `docs/` | [CI](docs/ci.md), [development log](docs/dev-log/README.md), draft colcon CI template |
| `Docker/` | Build and run environment |

## Run (for reference)

Model files are not included. Put `yolov7Tiny_640_640.onnx` in `SeamlessTrack/src/px2/weights/`.

```bash
cd Docker && make
PX_WORKSPACE=/path/to/ros2_ws ./run.sh     # mounted at /ros2_ws in the container
# inside the container, in the SeamlessTrack folder
colcon build && source install/setup.bash
./run.sh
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
