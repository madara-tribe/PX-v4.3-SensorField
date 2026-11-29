# Development log (v4.3, Pattern-B)

Fix reports and analyses from Pattern-B development, kept as they were written (Japanese).
Several were written with the help of AI assistants. This page summarizes each one in English.

## test1 (2026-05-26 – 06-09)

| File | Summary |
|---|---|
| [test1/01_pendulum_fix_report.md](test1/01_pendulum_fix_report.md) | The servo swung left and right around a still target. Six causes were found (PD gain and step too large, no `dt` in the PD update, a derivative spike on entering DETECT, ACK sent before the servo arrived, no dead zone, camera stuck at 5 fps). Best result: fixes MA–ME with Kp 0.3, Kd 0.2, max step 3°, dead zone 1.5°, 30 ms servo arrival wait. MJPEG (MF) made detection worse and was dropped |
| [test1/02_dualservo_calibration_changes.md](test1/02_dualservo_calibration_changes.md) | Applied the `dual_calibrate.py` results: Y home 60° → 90°, X range 180° → 350°, detection target `clock` → `person`, pulse width types fixed |
| [test1/03_modifications_summary_merged.md](test1/03_modifications_summary_merged.md) | WATCH → DETECT took about 3 s. Fix: set the camera resolution once at start-up (no V4L2 re-initialization) and raise `watch_fps` from 2 to 10. Also: detection logging, removal of the rule-of-thirds setpoint, refactoring of `watch_node` |
| [test1/04_pir_reset_fix_report.md](test1/04_pir_reset_fix_report.md) | After returning to WATCH, a person entering again was ignored: px3 published PIR changes only on edges, and the PIR output was still HIGH. Fix MG resets the PIR state and re-triggers reporting when WATCH resumes |

## test2 (2026-06-11 – 06-26)

| File | Summary |
|---|---|
| [test2/01_docA_tracking_failure_analysis.md](test2/01_docA_tracking_failure_analysis.md) | "A person is in view but tracking does not start." Timeline from the hardware log, and eight candidate causes checked one by one (camera fps, PIR edge loss, `lost_max_frames`, wake-up delay, PD `dt`, a default value regression, a latched QoS value firing at start-up, silently dropped 0° commands) |
| [test2/02_cleanup_report_lowrisk.md](test2/02_cleanup_report_lowrisk.md) | Clean-up that does not change behavior: include guards, unused members, renames (`MAX_STEP` → `max_step_deg_`), stale comments |
| [test2/03_refactor_report_high_risk.md](test2/03_refactor_report_high_risk.md) | Structural refactoring: one `computeAxisDeg` for both axes (`Axis` enum), local PD gains, an `unpadCoord` helper, a shared SET_PIN_MODE builder, unused `watch_width/height` removed |
| [test2/04_conf_threshold_report.md](test2/04_conf_threshold_report.md) | The real cause of "stuck in DETECT": YOLO false positives kept resetting the lost-frame counter. Added a `conf_threshold` launch parameter (default 0.25), applied in `postprocess` |
| [test2/05_PIRtracking_issue_report.md](test2/05_PIRtracking_issue_report.md) | If the target left and came back within about 2–7 s, tracking did not restart. Raw `digitalRead` logs showed the PIR module's lock-out time (5.0 / 12.4 / 13.2 s between fall and next rise). This is a hardware limit, not a software bug, so it was accepted and work moved to Pattern-C |

## Point1 port (2026-08)

| File | Summary |
|---|---|
| [point1/06_pattern_b_point1_code_fixes_before_after.md](point1/06_pattern_b_point1_code_fixes_before_after.md) | Before / after code of the Point1 fixes ported from Pattern-C: accumulator / dead-zone bug, dead zone 1.5° → 2.0°, non-blocking `publishState()`, removal of the dead ACK-wait code |
| [point1/06_pattern_b_point1_verification_report.md](point1/06_pattern_b_point1_verification_report.md) | Hardware check with Kp 0.3 / Kd 0.2: the servo stops when the target stops for `max_step_deg` 1.2 and 3.0, and hunts slightly at 5.0 and 8.0. Also the CI failure that this port caused (see [../ci.md](../ci.md)) |

## Other

| File | Summary |
|---|---|
| [00_consolidation_note.md](00_consolidation_note.md) | How the test1 / test2 reports were merged and renamed |
| [simulation/](simulation/) | Background documents for the MuJoCo simulation (see [../../simulation/README.md](../../simulation/README.md)) |
