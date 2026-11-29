# Development log (v4.3, Pattern-C)

Fix reports and reviews from Pattern-C development, kept as they were written. Several were
written with the help of AI assistants; the two review files are AI code reviews.

| File | Summary |
|---|---|
| [PIR_camera_issue_report.md](PIR_camera_issue_report.md) (Japanese) | PIR fired and px2 entered DETECT, but no frame was ever captured, so the system looped WATCH ↔ DETECT. Not a hardware fault: a regression in how px2 opened the camera. Three fixes: open with `cv::CAP_V4L2` explicitly, request MJPG, and re-apply the camera settings on entering DETECT. Also the side bugs found while fixing it, and lessons learned |
| [2026-08-06_point1/px_point1_code_fixes_before_after.md](2026-08-06_point1/px_point1_code_fixes_before_after.md) (Japanese) | Before / after code for "Point1: track the target accurately and do not lose it": the accumulator updated `pos_deg` even inside the dead zone; dead zone and `max_step_deg` retuned; `publishState()` no longer blocks on the ACK |
| [2026-08-06_point1/px_point1_verification_report.md](2026-08-06_point1/px_point1_verification_report.md) (Japanese) | Timeline of applying the fixes (two build errors, then a sim-hil CI failure from a dead-zone mismatch). With Kp 0.4 / Kd 0.5 the servo stops when the target stops. `max_step_deg` 1.2 and 3.0: stops at once but tracks slowly; 5.0: oscillates, then settles in about 5 s; 8.0: does not settle within 20 s |
| [PatternC_ai_review_by_claude.md](PatternC_ai_review_by_claude.md) (English) | AI code review (2026-07-19) of the whole Pattern-C stack, with an independent re-check of every Critical / High finding. Verdict: a credible prototype for supervised tests, not yet for unattended use |
| [PatternC_ai_review_by_chappy.md](PatternC_ai_review_by_chappy.md) (Japanese) | Second AI code review at the end of the test phase (three rounds): fixed items and remaining issues. Verdict: the test phase is complete |
| [simulation/](simulation/) (Japanese) | Background documents for the MuJoCo simulation (see [../../simulation/README.md](../../simulation/README.md)) |
