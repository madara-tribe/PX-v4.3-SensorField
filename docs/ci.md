# CI in PX v4.3

v4.3 is the first PX version with CI. Its main job is to catch **settings that silently drift
apart** between the launch file, the C++ nodes, the launch scripts and the simulation. In PX, one
setting (for example `max_step_deg`) can be written in four places, and a mismatch does not cause a
build error. It just changes how the hardware behaves.

## Structure

```
push / pull request
 ├─ cpp-ci ............... clang-format check on SeamlessTrack/src (C++)
 ├─ python-lint .......... ruff format + ruff check + unit tests (calibration/, ci_checks/, px3_launch)
 ├─ px-parameter-contract  launch file  ⇄  C++ declare_parameter   (ci_checks/check_px_parameter_contract.py)
 ├─ sim-hil
 │   ├─ param-contract ... run.sh + launch defaults + inference.h  ⇄  simulation/data/params/control_params.yaml
 │   ├─ level3-tracking .. MuJoCo: PD tracking tests (test1–4)
 │   └─ level4-fsm ....... MuJoCo: state machine tests (test5a–5i)
 └─ colcon-build ......... full ROS 2 build in ros:humble-ros-base-jammy, with the ONNX Runtime SDK
```

`sim-hil` and `colcon-build` run only when the related paths change (path filters in the workflow files).

## What each check verifies

| Workflow | Check | What it catches |
|---|---|---|
| `cpp-ci.yaml` | `clang-format --dry-run --Werror` | C++ formatting drift (`.clang-format` at the repository root) |
| `python-lint.yaml` | `ruff format --check`, `ruff check`, unit tests in `ci_checks/tests/` | Python style and lint errors, and regressions in the checker itself |
| `px-parameter-contract.yml` | `check_px_parameter_contract.py` | Parses `px3_system_launch.py` (Python AST) and every C++ `declare_parameter<T>("name", default)` in px2, px3 and `watch_node`, then compares them. Error codes include `DEFAULT_VALUE_MISMATCH` (launch default ≠ C++ default), `MISSING_PUBLIC_PARAMETERS` (declared in C++ but not exposed in launch), `UNKNOWN_LAUNCH_PARAMETERS` (passed by launch but never declared), `PARAMETER_NOT_ROUTED_TO_OWNER` / `PARAMETER_ROUTED_TO_WRONG_NODE` (a parameter is passed to the wrong node), `DUPLICATE_CPP_PARAMETER`, `UNUSED_LAUNCH_ARGUMENT`. The report is added to the job summary and uploaded as an artifact |
| `sim-hil.yaml` / param-contract | `test_sim_hil_param_contract.py` | Builds the **effective** value of each control parameter (launch default, overridden by `run.sh`), plus the constants in `inference.h`, and compares them with the values the simulation uses. Also checks that min < center < max for each axis |
| `sim-hil.yaml` / level3, level4 | MuJoCo tests | The controller still tracks with noise, dropouts, servo delay and clamping, and the state machine still returns to WATCH correctly. See [../simulation/README.md](../simulation/README.md) |
| `colcon-build.yaml` | `colcon build` | The ROS 2 packages still compile together |

Known exceptions are passed explicitly:

- `--allow-embedded-route "px2:px3=serial_port,baudrate,x_center_deg,y_center_deg"`: px3 runs inside the px2 process, so these px3 parameters are passed through px2 on purpose.
- `--allow-default-override px2.device_path` and `px2.max_step_deg`: the launch default is intentionally different from the C++ default (see example 1).

Run the same checks locally with [`ci_checks/run_local.sh`](../ci_checks/run_local.sh).
Note that it also auto-formats files (`clang-format -i`, `ruff --fix`).

## Drift that CI found

**1. `max_step_deg` default (Pattern-B, `DEFAULT_VALUE_MISMATCH`).**
When the Point1 control fixes were ported from Pattern-C, the C++ default of `max_step_deg` was
changed from 3.0 to 1.2, but the launch default stayed at 3.0. The contract check failed. Because
the launch value is the one that actually runs on the hardware, the difference was kept on purpose
and recorded with `--allow-default-override px2.max_step_deg`, instead of being hidden.
The check also explained an earlier surprise: in Pattern-C the same C++ change had no effect on the
hardware, because `launch_px.sh` overrode the value with 3.0.

**2. `dead_zone_deg` between code and simulation (Pattern-C, sim-hil param-contract).**
The dead zone in `inference.h` was widened from 1.5° to 2.0°, but
`simulation/data/params/control_params.yaml` still said 1.5°. The simulation would have kept
testing the old controller. `test_sim_hil_param_contract.py` failed, and the YAML was synced.

Details: [dev-log/point1/06_pattern_b_point1_verification_report.md](dev-log/point1/06_pattern_b_point1_verification_report.md)
(Pattern-B) and the Pattern-C branch's `docs/dev-log/2026-08-06_point1/`.
