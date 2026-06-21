# PX System — Pendulum Oscillation Fix Report


**Project:** PX System — Pattern-B-test1  
**Date:** 2026-05-26  
**Next Milestone:** Phase 2 GPU Inference (TensorRT)

---

## 1. Overview

This report documents the root cause analysis, applied fixes, and test results for the servo pendulum oscillation (Pendulum oscillation) observed in the PX Pattern-B tracking system.

Six fixes (MA–MF) were investigated. The best-performing configuration was:

> **Calibrated MA + MB + MC + MD + ME**

Pattern-B extends Pattern-A's 2-node architecture (px2 + px3) with an additional `watch_node` that handles PIR sensor wakeup, forming a 3-node system. The servo and PD control implementation is shared with Pattern-A, so fixes MA–ME apply directly.

---

## 2. Problem Description

During Pattern-B testing, the servo repeatedly oscillated left and right even when the target (a person) was stationary, failing to converge to the target position.

### Identified Root Causes

| Cause | Location | Description |
|---|---|---|
| A — Excessive PD gain / MAX_STEP | `inference.h` | Kp=0.6 and MAX_STEP=5° saturated control output. During saturation the Kd term provides no damping |
| B — PD update ignores dt | `axis_pd_controller.hpp` | Kd term was not normalized by elapsed time, making effective damping dependent on loop rate |
| C — Derivative spike on DETECT transition | `inference.cpp` | `reset(0)` sets `prev_err=0`; the first frame then produces an erroneously large derivative |
| D — ACK does not guarantee physical servo arrival | `px3_servo_node.cpp` | ACK was returned immediately after `servo_write()` while the servo was still moving |
| E — No dead zone | `inference.cpp` | Servo commands were issued continuously even for tiny errors, preventing convergence |
| F — Camera running at 5 fps | `cap_.open()` | V4L2 fps negotiation failed and fell back to 5 fps (264 ms/frame) despite a 30 fps request |

---

## 3. Applied Fixes

### MA — PD Gain / MAX_STEP Calibration + ROS Parameter Exposure

**Target files:**
- `inference.h` — update gain values, remove `const`
- `inference.cpp` — add 5 `declare_parameter` calls
- `px3_system_launch.py` — add 5 `DeclareLaunchArgument` / `ParameterValue` entries

| Item | Before | After |
|---|---|---|
| `MAX_STEP` | `const double 5.0` | `double 3.0` (`const` removed, ROS-parameterized) |
| `kp_yaw_` / `kp_pitch_` | `0.6` | `0.3` |
| `kd_yaw_` / `kd_pitch_` | `0.6` | `0.2` |

Added to `inference.cpp` constructor (just before axis controller setup):

```cpp
MAX_STEP  = declare_parameter<double>("max_step_deg", 3.0);
kp_yaw_   = declare_parameter<double>("kp_yaw",       0.3);
kd_yaw_   = declare_parameter<double>("kd_yaw",       0.2);
kp_pitch_ = declare_parameter<double>("kp_pitch",     0.3);
kd_pitch_ = declare_parameter<double>("kd_pitch",     0.2);
```

Added `DeclareLaunchArgument` entries in `px3_system_launch.py`:

```python
arg_max_step = DeclareLaunchArgument("max_step_deg", default_value="3.0")
arg_kp_yaw   = DeclareLaunchArgument("kp_yaw",       default_value="0.3")
arg_kd_yaw   = DeclareLaunchArgument("kd_yaw",       default_value="0.2")
arg_kp_pitch = DeclareLaunchArgument("kp_pitch",     default_value="0.3")
arg_kd_pitch = DeclareLaunchArgument("kd_pitch",     default_value="0.2")
```

Example usage after refactoring:

```bash
ros2 launch px3_launch px3_system_launch.py kp_yaw:=0.25 kd_yaw:=0.15
```

---

### MB — PD Normalization by Measured dt

**Target files:**
- `axis_pd_controller.hpp` — `updateFromErrorRad()` signature and Kd term
- `inference.h` — `computeYawDeg` / `computePitchDeg` signatures
- `inference.cpp` — add `t_prev` / `dt` measurement in `runPipelineLoop()`

| Item | Before | After |
|---|---|---|
| `updateFromErrorRad` signature | `(double err_rad)` | `(double err_rad, double dt = 1.0)` |
| Kd term | `Kd * d_err_deg` | `(dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0` |
| `computeYawDeg` / `computePitchDeg` signature | `(box)` | `(box, double dt)` |
| `runPipelineLoop` | no dt measurement | `t_prev` / `t_now` added; measured `dt` passed through |

Change in `axis_pd_controller.hpp`:

```cpp
// Before
double updateFromErrorRad(double err_rad) {
  const double d_err_deg = err_deg - prev_err_deg;
  double delta_deg = Kp * err_deg + Kd * d_err_deg;
  ...
}

// After
double updateFromErrorRad(double err_rad, double dt = 1.0) {
  // dt == 0.0 indicates the first frame after DETECT transition.
  // Skip Kd term to avoid derivative spike from reset(0).
  const double d_term = (dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0;
  double delta_deg = Kp * err_deg + d_term;
  ...
}
```

Added to `runPipelineLoop()` (outside loop for init, inside DETECT+TRACK block):

```cpp
auto t_prev = std::chrono::steady_clock::now(); // outside loop

// inside DETECT+TRACK block
const auto   t_now = std::chrono::steady_clock::now();
const double dt    = std::chrono::duration<double>(t_now - t_prev).count();
t_prev = t_now;
```

---

### MC — Skip Derivative on First Frame After DETECT Transition

**Target files:**
- `inference.h` — add `first_detect_frame_` member
- `inference.cpp` — 1 line added to `enterDetectTrackMode()`, `effective_dt` logic in `runPipelineLoop()`

| Item | Before | After |
|---|---|---|
| `first_detect_frame_` flag | absent | `bool first_detect_frame_{true}` added |
| `enterDetectTrackMode()` | `reset(0.0)` only | `first_detect_frame_ = true` added |
| `computeYaw` / `computePitch` call | raw `dt` passed | first frame uses `effective_dt = 0.0` to skip Kd |

```cpp
// enterDetectTrackMode() — added line
first_detect_frame_ = true;

// runPipelineLoop() DETECT block
const double effective_dt = first_detect_frame_ ? 0.0 : dt;
first_detect_frame_ = false;
computeYawDeg(box, effective_dt);
computePitchDeg(box, effective_dt);
```

---

### MD — ACK Timeout Extension + Servo Arrival Wait

**Target files:**
- `inference.h` — `kAckTimeoutMs` changed
- `px3_servo_node.h` — `SERVO_ARRIVAL_WAIT_MS` constant added
- `px3_servo_node.cpp` — `sleep_for` added to `on_angle()`

| Item | Before | After |
|---|---|---|
| `kAckTimeoutMs` | `10` ms | `50` ms (`SERVO_ARRIVAL_WAIT_MS 30ms` + ROS comm margin `20ms`) |
| `SERVO_ARRIVAL_WAIT_MS` constant | absent | `inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;` in `px3_servo_node.h` |
| `on_angle()` | immediate ACK publish | `sleep_for(SERVO_ARRIVAL_WAIT_MS)` before ACK publish |

Added to `px3_servo_node.h`:

```cpp
// Physical arrival time for MG996R to reach target angle (ms).
// kAckTimeoutMs (inference.h) = SERVO_ARRIVAL_WAIT_MS + ROS comm margin (20ms)
inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;
```

`px3_servo_node.cpp` — `on_angle()` change:

```cpp
void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
  if (board_) {
    if (msg->x_angle != 0.0f)
      board_->servo_write(SERVO_X_PIN, static_cast<int>(msg->x_angle));
    if (msg->y_angle != 0.0f)
      board_->servo_write(SERVO_Y_PIN, static_cast<int>(msg->y_angle));
    // Wait for servo to physically reach target angle
    std::this_thread::sleep_for(std::chrono::milliseconds(SERVO_ARRIVAL_WAIT_MS));
  }
  std_msgs::msg::Bool ack;
  ack.data = true;
  ack_pub_->publish(ack);
}
```

---

### ME — Dead Zone Addition

**Target files:**
- `inference.h` — `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` constants added
- `inference.cpp` — dead zone check added in `runPipelineLoop()`

| Item | Before | After |
|---|---|---|
| `kYawDeadZoneDeg` | absent | `static constexpr double kYawDeadZoneDeg = 1.5` |
| `kPitchDeadZoneDeg` | absent | `static constexpr double kPitchDeadZoneDeg = 1.5` |
| `publishState` call | always executed | skipped when both axes are within dead zone |

Dead zone check in `runPipelineLoop()`:

```cpp
computeYawDeg(box, effective_dt);
computePitchDeg(box, effective_dt);

const bool yaw_in_dead   = std::abs(yaw_axis_.prev_err_deg)   < kYawDeadZoneDeg;
const bool pitch_in_dead = std::abs(pitch_axis_.prev_err_deg) < kPitchDeadZoneDeg;
if (!yaw_in_dead || !pitch_in_dead) {
  publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
}
```

---

### MF — Camera FOURCC (MJPEG) Explicit Setting (**Not Applied**)

**Target:** `inference.cpp` — immediately after `cap_.open()`

| Item | Before | After (test only) |
|---|---|---|
| `CAP_PROP_FOURCC` | not set | `cv::VideoWriter::fourcc('M','J','P','G')` |

> **Note:** MF was excluded from production after testing. See Section 6 for details.

---

## 4. Test Results

| Configuration | Effect | Notes |
|---|---|---|
| MA (baseline) only | Baseline | MAX_STEP=5, Kp=0.6, Kd=0.6. Pendulum oscillation present |
| MA + MB + MC | **Improved** | Oscillation reduced; motion smoother. Both dt normalization and first-frame spike suppression contributed |
| MA + MB + MC + MD | **Further improved** | Even smoother. Servo arrival wait (30 ms) eliminated the issue of processing the next frame before the servo reached its target |
| MA + MB + MC + ME | Minor change | No notable change in pendulum, but adds stability near setpoint |
| **Calibrated MA + MB + MC + MD + ME** | **Best result** | MAX_STEP=3, Kp=0.3, Kd=0.2. Servo converged and held at target. Adopted for production |
| MA + MB + MC + MF (pre-calibration) | Degraded | fps improved 5→30 but erratic behaviour increased; no pendulum improvement |
| Calibrated MA + MB + MC + MF | Degraded | Same result. 1920×1080 MJPEG 30 fps destabilised detection. MF excluded |

**Adopted configuration: Calibrated MA + MB + MC + MD + ME**

---

## 5. Final Parameter Values (Production)

| Parameter | Value | Location |
|---|---|---|
| `MAX_STEP` | `3.0` deg | `inference.h` |
| `kp_yaw_` / `kp_pitch_` | `0.3` | `inference.h` |
| `kd_yaw_` / `kd_pitch_` | `0.2` | `inference.h` |
| `kAckTimeoutMs` | `50` ms | `inference.h` |
| `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` | `1.5` deg | `inference.h` |
| `SERVO_ARRIVAL_WAIT_MS` | `30` ms | `px3_servo_node.h` |
| `on_angle()` servo wait | `30` ms | `px3_servo_node.cpp` |
| dt measurement | `steady_clock` | `inference.cpp` — `runPipelineLoop()` |
| MF (MJPEG) | **Not applied** | Excluded due to detection degradation |

---

## 6. Excluded Fix — MF (MJPEG FOURCC)

MF aimed to set `CAP_PROP_FOURCC` to MJPEG before `applyCameraSettingsToCap()` to raise the camera frame rate from 5 fps to 30 fps.

Both pre- and post-calibration tests resulted in increased erratic behaviour (false detections, abrupt bbox jumps) with no pendulum improvement.

**Estimated cause:** At 1920×1080 MJPEG 30 fps, CPU YOLO inference latency (~100–200 ms) caused a frame queue backlog, resulting in detections being processed against stale frames.

**Decision:** MF is **not merged**. The camera fps issue will be revisited after the planned Jetson Orin migration and GPU inference pipeline (TensorRT) implementation.

The following comment was left in `inference.cpp` in place of the removed code:

```cpp
// NOTE: MJPEG FOURCC (CAP_PROP_FOURCC) was tested to raise fps from 5 to 30,
// but caused misdetections and bbox instability due to CPU inference latency
// (frame queue build-up at 30fps). Excluded from production.
// Re-evaluate after Jetson + TensorRT migration. (2026-05-26)
```

---

## 7. Changed Files Summary

| File | Fixes | Changes |
|---|---|---|
| `inference.h` | MA / MC / MD / ME / MB | Gain values updated, `const` removed, `first_detect_frame_` added, `kAckTimeoutMs` → 50 ms, dead zone constants added, `computeYaw/Pitch` signatures changed |
| `inference.cpp` | MA / MB / MC / ME | 5 `declare_parameter` calls added, `t_prev`/`dt` measurement added, 1 line added to `enterDetectTrackMode()`, dead zone check added |
| `axis_pd_controller.hpp` | MB | `dt` argument added to `updateFromErrorRad()`; Kd term dt-normalized |
| `px3_servo_node.h` | MD | `SERVO_ARRIVAL_WAIT_MS = 30` constant added |
| `px3_servo_node.cpp` | MD | `sleep_for(SERVO_ARRIVAL_WAIT_MS)` added to `on_angle()` |
| `px3_system_launch.py` | MA | 5-parameter `DeclareLaunchArgument` / `ParameterValue` / `LaunchDescription` entries added |
| `watch_node.h / watch_node.cpp` | — | **No changes** (PIR relay logic is independent of servo control) |

---

## 8. GitHub Commit Message

```
fix(pendulum): apply MA-ME to Pattern-B; exclude MF

MA: calibrate PD gains (Kp=0.3, Kd=0.2, MAX_STEP=3deg)
    + expose as ROS params (max_step_deg, kp/kd_yaw/pitch)
MB: normalize Kd term by dt (steady_clock measurement)
MC: skip derivative on first DETECT frame (first_detect_frame_ flag)
MD: add SERVO_ARRIVAL_WAIT_MS=30ms in on_angle(); kAckTimeoutMs=50ms
ME: add dead zone 1.5deg on both axes; skip publishState if in zone

MF (MJPEG FOURCC for 30fps): tested but degraded detection.
Root cause: 30fps MJPEG + CPU YOLO inference causes frame queue
build-up and stale detections. Will be revisited after Jetson
migration with TensorRT inference pipeline.
```
