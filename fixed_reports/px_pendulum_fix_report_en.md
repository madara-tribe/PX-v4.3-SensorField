# PX System — Pendulum Fix Test Report

**Project:** PX System — Pattern-A  
**Date:** 2026-05-26  
**Next milestone:** Phase 2 GPU inference (TensorRT)

---

## 1. Overview

This report documents the root-cause analysis, applied fixes, and test results for the servo pendulum oscillation observed in the PX Pattern-A tracking system.

Six modifications (MA–MF) were investigated. The best-performing configuration was:

> **Calibrated MA + MB + MC + MD + ME**

---

## 2. Problem Statement

During Pattern-A testing, the servo exhibited persistent left-right pendulum oscillation even when the target (human) was stationary. The servo swung past the target position repeatedly, failing to converge.

### Root Causes Identified

| Cause | Location | Description |
|---|---|---|
| A — PD gain / MAX_STEP over-tuned | `inference.h` | Kp=0.6, MAX_STEP=5° caused saturation; Kd had no damping effect while saturated |
| B — No dt in PD update | `axis_pd_controller.hpp` | Kd term was not normalised by elapsed time; effective damping depended on loop rate |
| C — Derivative spike at DETECT entry | `inference.cpp` | `reset(0)` set `prev_err=0`; first frame derivative was large and incorrect |
| D — ACK ≠ servo arrival | `px3_servo_node.cpp` | ACK was published immediately after `servo_write()`; servo was still in motion |
| E — No dead zone | `inference.cpp` | Micro-errors always generated commands, preventing settling |
| F — Camera running at 5 fps | `cap_.open()` | Requested 30 fps; V4L2 negotiation failed and fell back to 5 fps (264 ms/frame) |

---

## 3. Applied Modifications

### MA — PD Gain & MAX_STEP Calibration

**Location:** `inference.h` lines 119–123

| Item | Before | After |
|---|---|---|
| `MAX_STEP` | `5.0` deg | `3.0` deg |
| `kp_yaw` / `kp_pitch` | `0.6` | `0.3` |
| `kd_yaw` / `kd_pitch` | `0.6` | `0.2` |

---

### MB — dt-normalised PD update

**Location:** `axis_pd_controller.hpp` — `updateFromErrorRad()`, `inference.cpp` — `runPipelineLoop()`

| Item | Before | After |
|---|---|---|
| `updateFromErrorRad` signature | `double err_rad` | `double err_rad, double dt = 1.0` |
| Kd term | `Kd * d_err_deg` | `Kd * d_err_deg / dt` (skip if `dt == 0`) |
| `runPipelineLoop` | no dt measurement | `t_now` / `t_prev` added; `dt` passed to `computeYawDeg` / `computePitchDeg` |

---

### MC — Skip derivative on first DETECT frame

**Location:** `inference.h` (`first_detect_frame_`), `inference.cpp` — `enterDetectTrackMode()`

| Item | Before | After |
|---|---|---|
| `first_detect_frame_` flag | not present | `bool first_detect_frame_{true}` |
| `enterDetectTrackMode()` | `reset(0.0)` only | `first_detect_frame_ = true` added |
| `computeYaw` / `computePitch` call | `dt` passed directly | `effective_dt = 0.0` on first frame |

---

### MD — ACK timeout + servo arrival wait

**Location:** `inference.h` (`kAckTimeoutMs`), `px3_servo_node.cpp` — `on_angle()`

| Item | Before | After |
|---|---|---|
| `kAckTimeoutMs` | `10` ms | `50` ms |
| `on_angle()` | ACK published immediately | `sleep_for(30 ms)` before ACK publish |

---

### ME — Dead zone guard

**Location:** `inference.h` (`kYawDeadZoneDeg` / `kPitchDeadZoneDeg`), `inference.cpp`

| Item | Before | After |
|---|---|---|
| `kYawDeadZoneDeg` | not present | `1.5` deg |
| `kPitchDeadZoneDeg` | not present | `1.5` deg |
| `publishState` call | always executed | skipped if both axes inside dead zone |

---

### MF — Camera FOURCC MJPEG explicit

**Location:** `inference.cpp` — after `cap_.open()`

| Item | Before | After |
|---|---|---|
| `CAP_PROP_FOURCC` | not set | `cv::VideoWriter::fourcc('M','J','P','G')` |

> **Note:** MF was tested but excluded. See Section 6.

---

## 4. Test Results

| Combination | Effect | Notes |
|---|---|---|
| MA (initial values) only | Baseline | MAX_STEP=5, Kp=0.6, Kd=0.6. Pendulum present. |
| MA + MB + MC | **Improved** | Pendulum motion reduced. Movement became smoother. dt-normalisation and derivative spike removal both contributed. |
| MA + MB + MC + MD | **Further improved** | Additional smoothness. `servo_write` arrival wait (30 ms) eliminated premature next-frame processing. |
| MA + MB + MC + ME | Marginal | No visible change in pendulum. Dead zone added for future stability near setpoint. |
| **Calibrated MA + MB + MC + MD + ME** | **Best result** | MAX_STEP=3, Kp=0.3, Kd=0.2. Servo converges and holds target. Selected as production config. |
| MA + MB + MC + MF (pre-calib) | Degraded | fps improved 5→30 but abnormal behaviour increased. Pendulum not reduced. |
| Calibrated MA + MB + MC + MF | Degraded | Same result. MJPEG at 1920×1080 30 fps caused detection instability. MF excluded. |

**Selected configuration: Calibrated MA + MB + MC + MD + ME**

---

## 5. Final Parameter Values (Production)

| Parameter | Value | Location |
|---|---|---|
| `MAX_STEP` | `3.0` deg | `inference.h` |
| `kp_yaw` | `0.3` | `inference.h` |
| `kd_yaw` | `0.2` | `inference.h` |
| `kp_pitch` | `0.3` | `inference.h` |
| `kd_pitch` | `0.2` | `inference.h` |
| `kAckTimeoutMs` | `50` ms | `inference.h` |
| `kYawDeadZoneDeg` | `1.5` deg | `inference.h` |
| `kPitchDeadZoneDeg` | `1.5` deg | `inference.h` |
| Servo arrival wait | `30` ms | `px3_servo_node.cpp` — `on_angle()` |
| dt measurement | `steady_clock` | `inference.cpp` — `runPipelineLoop()` |
| MF (MJPEG) | **NOT APPLIED** | Degraded detection; excluded from production |

---

## 6. Excluded Modification — MF (MJPEG FOURCC)

MF set `CAP_PROP_FOURCC` to MJPEG before calling `applyCameraSettingsToCap()`, aiming to raise the camera frame rate from 5 fps to 30 fps.

Both pre-calibration and post-calibration test runs showed increased abnormal behaviour (misdetections, bbox jumps) without any reduction in pendulum oscillation.

**Likely cause:** At 1920×1080 MJPEG 30 fps, YOLO inference latency (~100–200 ms on CPU) caused heavy frame queue build-up, leading to stale detections being processed out of order.

**Decision:** MF is **not merged**. The camera fps issue will be revisited as part of the planned Jetson Orin migration and GPU-accelerated inference pipeline.

The following comment was left in `inference.cpp` in place of the removed code:

```cpp
// NOTE: MJPEG FOURCC (CAP_PROP_FOURCC) was tested to raise fps from 5 to 30,
// but caused misdetections and bbox instability due to CPU inference latency
// (frame queue build-up at 30fps). Excluded from production.
// Re-evaluate after Jetson + TensorRT migration. (2026-05-26)
```

---

## 7. Post-fix Refactoring (Q2)

After confirming the best configuration, the following refactoring was applied before merging to GitHub.

### MA — Control parameters as ROS parameters

**Motivation:** Avoid recompilation for every calibration run.

**Changes:**

- `inference.h` line 119: `const double MAX_STEP` → `double MAX_STEP` (remove `const`)
- `inference.cpp` constructor: add `declare_parameter` for `max_step_deg`, `kp_yaw`, `kd_yaw`, `kp_pitch`, `kd_pitch` before axis controller setup
- `px3_system_launch.py`: add `DeclareLaunchArgument` and `ParameterValue` entries for all five parameters

**Usage after refactoring:**

```bash
ros2 launch px3_launch px3_system_launch.py kp_yaw:=0.25 kd_yaw:=0.15
```

---

### MD — `SERVO_ARRIVAL_WAIT_MS` constant

**Motivation:** Magic number `30` in `on_angle()` had no self-documenting relationship to `kAckTimeoutMs`.

**Changes:**

- `px3_servo_node.h`: add `inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;` with comment linking it to `kAckTimeoutMs`
- `px3_servo_node.cpp` line 230: replace literal `30` with `SERVO_ARRIVAL_WAIT_MS`
- `inference.h` line 116: update `kAckTimeoutMs` comment to reference `SERVO_ARRIVAL_WAIT_MS + ROS comm margin`

---

### ME — Dead zone naming

**Decision:** `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` names are already self-documenting. No rename required. Promoted to ROS parameters alongside MA gains for field tunability.

---

### MF — Not merged; recorded in commit message

```
fix(pendulum): apply MA-ME; exclude MF

MF (MJPEG FOURCC for 30fps): tested but degraded detection.
Root cause: 30fps MJPEG + CPU YOLO inference causes frame queue
build-up and stale detections. Will be revisited after Jetson
migration with TensorRT inference pipeline.
```
