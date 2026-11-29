# Development log (v4.3, Pattern-A)

Fix reports from Pattern-A development, kept as they were written. Several were written with the
help of AI assistants.

| File | Summary |
|---|---|
| [px_pendulum_fix_report_en.md](px_pendulum_fix_report_en.md) (English) / [px_pendulum_fix_report_ja.md](px_pendulum_fix_report_ja.md) (Japanese) | The servo swung left and right around a still target. Causes: PD gain and step too large (output saturated, so the D term did nothing), no `dt` in the PD update, a derivative spike on entering DETECT, ACK sent before the servo arrived, no dead zone, camera stuck at 5 fps. Best result: fixes MA–ME with Kp 0.3, Kd 0.2, max step 3° |
| [px_camera_delay_fix_report.md](px_camera_delay_fix_report.md) (Japanese) | WATCH → DETECT took about 3 s, longer than a person stays in view (1–2 s). Fix S-1: set the camera resolution once at start-up and downscale with `cv::resize()` in WATCH, instead of re-initializing V4L2 (2–2.5 s). Fix S-2: `watch_fps` 2 → 10. Expected total delay: about 3 s → under 100 ms |
| [ci_introduction_note.md](ci_introduction_note.md) (Japanese) | How the first CI was added (see [../ci.md](../ci.md)) |
| [elp_camera_udev_memo.txt](elp_camera_udev_memo.txt) (Japanese) | Steps to collect the IDs and formats of the ELP IR camera before writing its udev rule. The rule itself was built in Pattern-C |
