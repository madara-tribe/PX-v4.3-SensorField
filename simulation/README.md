# simulation/ — MuJoCo simulation for CI (Pattern-B)

A MuJoCo model of the PX pan-tilt head, used to test the control logic (PD control and the
WATCH / DETECT_TRACK state machine) without hardware. The `sim-hil.yaml` workflow runs it on every
push. The assets were moved here from a separate repository (`px-mujoco-main`).

## Tests

| Level | Script | In CI | What it checks |
|---|---|---|---|
| 1 | `scripts/v3/run_level1_static.py` | No | The actuators and joints are physically valid (static check) |
| 2 | `scripts/v3/run_level2_sweep.py` | No | Joint sweep over the servo range |
| 3 | `scripts/v3/run_level3_tracking_tests.py` | **Yes** | PD tracking. test1: constant-speed target at several speeds (baseline). test2: detection noise and dropouts. test3: servo write delay (`SERVO_ARRIVAL_WAIT_MS`, 30 ms). test4: target moving at the servo limits (clamping) |
| 4 | `scripts/v4/run_level4_fsm_tests.py` | **Yes** | State machine. test5a–5i: reset order, `dt = 0`, WATCH transition consistency, auto-return to WATCH after lost frames, lost-frame counter reset on detection, no tracking in WATCH, move / stop / resume |

Each test has a pass / fail criterion. On failure it logs the time step, the axis and how far the
threshold was exceeded.

**Change from the original repository.** The Level 3 and 4 scripts only printed PASS / FAIL and
always exited with code 0, so CI could not fail. Their `__main__` blocks now exit with code 1 when
any test fails.

## Run locally

```bash
cd simulation
pip install -r requirements.txt

# The same checks as CI
python scripts/v3/run_level3_tracking_tests.py
python scripts/v4/run_level4_fsm_tests.py

# Physical sanity checks (not in CI, run when needed)
python scripts/v3/run_level1_static.py
python scripts/v3/run_level2_sweep.py
```

With uv, from the repository root: `uv sync --group simulation`.

## Background documents

Two working documents (Japanese) are in [../docs/dev-log/simulation/](../docs/dev-log/simulation/):

- `01_behavior_source_reference.md` — the 23 behaviors seen on the real hardware, and which of them are tested in MuJoCo and which only on hardware.
- `04_future_problem_prediction.md` — pitfalls found or expected while building the simulation: unit mismatches, rounding direction of the integer servo command, steady-state offset, and others.

Read them before extending the simulation or changing CI thresholds.
