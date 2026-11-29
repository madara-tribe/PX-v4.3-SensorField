# CI in Pattern-A

Pattern-A is where CI was first added to PX. It has three blocking checks:

| Workflow | Check | Scope |
|---|---|---|
| `cpp-ci.yaml` | `clang-format --dry-run --Werror` | C++ files under `SeamlessTrack/src` |
| `python-lint.yaml` | `ruff format --check`, `ruff check`, unit tests | `calibration/`, `ci_checks/`, `SeamlessTrack/src/px3_launch` |
| `px-parameter-contract.yml` | `ci_checks/check_px_parameter_contract.py` | Launch file ⇄ C++ `declare_parameter` (names, defaults, which node gets each parameter) |

A full ROS 2 `colcon build` was left for a second phase, after the CI environment for ONNX Runtime,
OpenCV and serial dependencies was ready. [cpp-ros2-build-test.yaml.template](cpp-ros2-build-test.yaml.template)
is the draft for it. The default branch (Pattern-B, `day/pattern-B`) later added `colcon-build` and the MuJoCo
simulation tests (`sim-hil`): see [docs/ci.md on the default branch](https://github.com/madara-tribe/PX-v4.3-SensorField/blob/day/pattern-B/docs/ci.md).

The original setup note (Japanese) is [dev-log/ci_introduction_note.md](dev-log/ci_introduction_note.md).
Run the checks locally with [`ci_checks/run_local.sh`](../ci_checks/run_local.sh).
