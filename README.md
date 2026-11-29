# PX v4.3 — SensorField

> **Archived.** This is an earlier version of the PX tracking system, kept as a development log.
> The current version is **[PX v4.4 — Jetson Tracker](https://github.com/madara-tribe/PX-v4.4-JetsonTracker)**.

PX v4.3 is a newer version of [v4.2 SeamlessTrack](https://github.com/madara-tribe/PX-v4.2-SeamlessTrack).
It adds a **PIR sensor** that wakes the tracker up, splits the work into **day and night patterns**,
and adds **CI and a MuJoCo simulation** so that settings and control behavior can be checked without
the hardware. Most of v4.3 was spent finding and fixing the causes of real tracking failures.

## Patterns (branches)

v4.3 was developed as three patterns that share one control core (px2 / px3). Each pattern is a branch.

| | [Pattern-A](https://github.com/madara-tribe/PX-v4.3-SensorField/tree/day/pattern-A) | **Pattern-B (`day/pattern-B`, default branch, this branch)** | [Pattern-C](https://github.com/madara-tribe/PX-v4.3-SensorField/tree/night/pattern-C) |
|---|---|---|---|
| Use | Day | Day | Night |
| Camera | Logitech Brio (RGB) | Logitech Brio (RGB) | ELP IR USB camera (`32e4:9230`) |
| Wake-up | Frame differencing in WATCH | **PIR sensor** (SB612B, `watch_node`) | PIR sensor |
| Detector | YOLOv7-tiny (ONNX, CPU) | YOLOv7-tiny (ONNX, CPU) | YOLO11 (ONNX, CPU) |
| Nodes | px2 + px3 | px2 + px3 + `watch_node` | px2 + px3 + `watch_node` |
| CI | format, lint, parameter contract | + MuJoCo simulation, colcon build | + MuJoCo simulation, colcon build |
| Main work | Pendulum fix, 3 s camera delay | PIR wake-up, re-tracking analysis, CI and simulation | Night detection, camera regression, Point1 control fixes |

Pattern-C continued as [v4.4 on the Jetson Orin Nano](https://github.com/madara-tribe/PX-v4.4-JetsonTracker).

## What improved over v4.2

| | v4.2 SeamlessTrack | v4.3 SensorField |
|---|---|---|
| Wake-up | Frame differencing only | PIR sensor through a dedicated `watch_node` (B, C); frame differencing kept in A |
| WATCH → DETECT delay | About 3 s (camera re-initialized at every switch) | Expected under 100 ms (resolution set once at start-up, WATCH at 10 fps) |
| PD control | Kp 0.6, Kd 0.6, 5° per frame: the servo swung around a still target | Kp 0.3, Kd 0.2, 3° per frame, `dt`-normalized D term, derivative reset on entering DETECT, dead zone (2.0°) |
| px2 ↔ px3 | px2 blocked while waiting for each ACK | Non-blocking publish; the servo node waits for physical arrival (30 ms) |
| False detections | Could keep the system in DETECT | `conf_threshold` (default 0.25) |
| Checks | Format and lint workflow drafts only | 5 GitHub Actions workflows: format, lint, launch ⇄ C++ parameter contract, MuJoCo tests, colcon build |
| Layout | Packages at the top of the workspace | Standard ROS 2 workspace (`SeamlessTrack/src/`), calibration tools, CI checks and simulation in their own folders |

## What this version achieved (Pattern-B)

- **PIR wake-up.** `watch_node` turns PIR reports from px3 (Telemetrix digital reports on D2) into a wake-up request for px2. The system now stays idle until a person is actually near.
- **Root-caused the re-tracking failure.** When a person left and came back within a few seconds, tracking did not restart. Raw `digitalRead` logs on the Arduino showed the PIR module's lock-out time (5–13 s). It is a hardware limit, not a software bug, so it was documented and accepted ([test2/05](docs/dev-log/test2/05_PIRtracking_issue_report.md)).
- **Found the "stuck in DETECT" cause.** YOLO false positives kept resetting the lost-frame counter. A confidence threshold fixed it.
- **Stopped the pendulum oscillation.** Six causes were found and five fixes kept, with the final gains chosen on the hardware.
- **CI that catches drift between settings.** A checker parses the launch file and every C++ `declare_parameter`, and a second test compares the values the simulation uses with the values that actually run. CI caught real mismatches, for example a `max_step_deg` default changed in C++ but not in the launch file. See [docs/ci.md](docs/ci.md).
- **MuJoCo simulation in CI.** Tracking with noise, dropouts, servo delay and clamping, and 9 state-machine tests run on every relevant push ([simulation/README.md](simulation/README.md)).

## CI

```
push / pull request
 ├─ cpp-ci ............... clang-format (C++)
 ├─ python-lint .......... ruff + unit tests
 ├─ px-parameter-contract  launch file ⇄ C++ declare_parameter
 ├─ sim-hil .............. sim parameters ⇄ real parameters, MuJoCo tracking tests, MuJoCo state-machine tests
 └─ colcon-build ......... full ROS 2 build
```

What each check verifies, and the drift it found: [docs/ci.md](docs/ci.md).
Run the same checks locally: `./ci_checks/run_local.sh`.

## System (Pattern-B)

```
PIR (SB612B) ─▶ Arduino D2 ──Telemetrix──▶ px3 ──/pir/state──▶ watch_node ──/px_wakeup──▶ px2
USB camera ─────────────────────────────────────────────────────────────────────────────▶ px2: WATCH ↔ DETECT_TRACK
px2 (YOLOv7-tiny → PD) ──inference──▶ px3 ──Telemetrix──▶ Arduino D10 / D9 ─▶ pan / tilt servos
```

Hardware: Ubuntu PC (CPU inference), ROS 2 Foxy in Docker (Ubuntu 20.04), Logitech Brio, Arduino UNO
with Telemetrix4Arduino, two hobby servos, PIR sensor SB612B.

## Repository layout

| Path | Content |
|---|---|
| `SeamlessTrack/src/px2` | Vision and control: camera, YOLO, PD controller, state machine |
| `SeamlessTrack/src/px3` | `Px3ServoNode` (servos, PIR reports) and `watch_node` |
| `SeamlessTrack/src/px3_launch` | `px3_system_launch.py` |
| `SeamlessTrack/src/custom_msgs` | `AbsResult.msg` |
| `SeamlessTrack/run.sh` | Launch with the hardware settings |
| `calibration/` | Servo calibration and PIR check scripts |
| `ci_checks/` | Parameter contract checker, its unit tests, `run_local.sh` |
| `simulation/` | MuJoCo model and tests used by CI |
| `docs/` | [CI](docs/ci.md), [development log](docs/dev-log/README.md) |
| `Docker/` | Build and run environment |

## Run (for reference)

Model files are not included. Put `yolov7Tiny_640_640.onnx` in `SeamlessTrack/src/px2/weights/`.

```bash
cd Docker && make                        # builds the image "test"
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
