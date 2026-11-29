# CI in Pattern-C

Pattern-C uses the same CI as the default branch (Pattern-B, `day/pattern-B`). The full description — structure, what
each check verifies, and examples of drift that CI found — is on the default branch:
[docs/ci.md](https://github.com/madara-tribe/PX-v4.3-SensorField/blob/day/pattern-B/docs/ci.md).

## Differences from Pattern-B

| Item | Pattern-B | Pattern-C |
|---|---|---|
| Launch script read by the sim-hil contract test | `SeamlessTrack/run.sh` | `SeamlessTrack/launch_px.sh` (detected automatically) |
| Parameters overridden at launch | Few (most are launch defaults) | `kp_yaw`, `kd_yaw`, `kp_pitch`, `kd_pitch`, `max_step_deg`, `conf_threshold` |
| `--allow-default-override` | `px2.device_path`, `px2.max_step_deg` | `px2.device_path`, `px2.max_step_deg` (see below) |
| MuJoCo model | `pattern_b_integrated.xml` | `pattern_c_integrated.xml` |

## Drift that CI found in Pattern-C

When the Point1 fixes were applied, the dead zone in `inference.h` was widened from 1.5° to 2.0°,
but `simulation/data/params/control_params.yaml` still said 1.5°. The sim-hil contract test
failed, and the YAML was synced. Details:
[dev-log/2026-08-06_point1/px_point1_verification_report.md](dev-log/2026-08-06_point1/px_point1_verification_report.md).

**`max_step_deg` default.** The C++ default is 1.2 and the launch default is 3.0 (and `launch_px.sh`
also sets 3.0), so the contract check reported `DEFAULT_VALUE_MISMATCH` and this branch's CI
failed. As on the default branch (Pattern-B), the difference is intentional, so it is now allowed explicitly with
`--allow-default-override px2.max_step_deg`.

Run the checks locally with [`ci_checks/run_local.sh`](../ci_checks/run_local.sh).
