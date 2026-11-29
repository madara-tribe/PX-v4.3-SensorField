# simulation/ — MuJoCo simulation for CI (Pattern-C)

The MuJoCo simulation built for Pattern-B, moved to Pattern-C (night, PIR + IR camera + YOLO11).
The `sim-hil.yaml` workflow runs it on every push.

## Differences from Pattern-B

| Item | Pattern-B | Pattern-C |
|---|---|---|
| Launch script | `run.sh` | `launch_px.sh` |
| `kp_yaw`, `kd_yaw`, `kp_pitch`, `kd_pitch`, `max_step_deg`, `conf_threshold` | Launch defaults | Overridden in `launch_px.sh` |
| Model (ONNX) | `yolov7Tiny_640_640.onnx` | `yolo11.onnx` |
| MuJoCo model | `models/pattern_b_integrated.xml` | `models/pattern_c_integrated.xml` |

`axis_pd_controller.hpp` and `px3_servo_node.h` are identical to Pattern-B, so the control tests
(Level 3 and 4) are reused without code changes. See the Pattern-B branch for the list of tests.

## Known open issues

- **`camera_calib.yaml` is not recalibrated for the IR camera.** `SeamlessTrack/src/px2/weights/calib_result.yaml` matches the Pattern-B (Brio, RGB) calibration exactly (same `calibration_date`, same list of capture images). The Brio values are most likely reused as a stopgap.
- **Resolution mismatch.** `launch_px.sh` opens the camera at 1920×1080, but the calibration file says 1280×720. The same mismatch exists in Pattern-B's `run.sh`, so it is not new in Pattern-C. CI does not check it (`camera_calib.yaml` is outside the contract test).
- **`models/parts/camera.xml` uses the Brio's size and mass** (70×30×30 mm, 50 g). The ELP-USBFHD05MT-KL36IR board camera has not been measured yet. The effect on the PD and joint-limit tests should be small.

Later in this branch, px2 was changed to read a separate `weights/calib_result_ir.yaml`, but that file is also 1280×720, so the resolution mismatch remains. Replace `camera_calib.yaml` after the IR camera is recalibrated at the resolution in use.

## Run locally

```bash
cd simulation
pip install -r requirements.txt

# The same checks as CI
python scripts/v3/run_level3_tracking_tests.py
python scripts/v4/run_level4_fsm_tests.py
```

Level 1 and 2 (`run_level1_static.py`, `run_level2_sweep.py`) are not in CI. They check that the
actuators and joints are physically valid, and are run by hand when needed.

## Background documents

[../docs/dev-log/simulation/](../docs/dev-log/simulation/) (Japanese) was written for Pattern-B,
but the control logic is the same, so it applies to Pattern-C too.
