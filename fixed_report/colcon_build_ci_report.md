# Colcon Build CI 導入 Report

## 1. Folder 構成

今回の `colcon build` CI では、GitHub repository 上の `SeamlessTrack` を ROS2 workspace root として扱う。

local Ubuntu PC / Docker runtime では、実際の workspace は以下のような対応関係になる。

```text
Local Docker runtime:
  /ros2_ws/work

GitHub Actions:
  SeamlessTrack
```

つまり、local で以下を実行している場合、

```bash
cd /ros2_ws/work
colcon build
```

GitHub Actions では以下に置き換える。

```bash
cd SeamlessTrack
colcon build
```

今回の CI 対象 folder structure は以下。

```text
.
├── .github
│   └── workflows
│       └── colcon-build.yaml
│
├── SeamlessTrack
│   └── src
│       ├── custom_msgs
│       │   ├── CMakeLists.txt
│       │   ├── package.xml
│       │   └── msg
│       │       └── AbsResult.msg
│       │
│       ├── px2
│       │   ├── CMakeLists.txt
│       │   ├── package.xml
│       │   ├── src
│       │   │   ├── inference.cpp
│       │   │   └── yolo_inference.cpp
│       │   ├── include
│       │   │   ├── inference.h
│       │   │   ├── yolo_inference.h
│       │   │   ├── control
│       │   │   │   └── axis_pd_controller.hpp
│       │   │   └── vision
│       │   │       ├── bbox_geometry.hpp
│       │   │       ├── camera_calibration.hpp
│       │   │       └── capture_settings.hpp
│       │   └── weights
│       │       ├── calib_result.yaml
│       │       └── yolov7Tiny_640_640.onnx
│       │
│       ├── px3
│       │   ├── CMakeLists.txt
│       │   ├── package.xml
│       │   ├── src
│       │   │   ├── px3_servo_node.cpp
│       │   │   └── watch_node.cpp
│       │   └── include
│       │       └── px3
│       │           ├── px3_servo_node.h
│       │           └── watch_node.h
│       │
│       └── px3_launch
│           ├── package.xml
│           ├── setup.py
│           ├── setup.cfg
│           ├── launch
│           │   └── px3_system_launch.py
│           └── px3_launch
│               └── __init__.py
│
├── Docker
│   ├── Dockerfile
│   ├── install_apps_dependencies.bash
│   ├── install_latest_cmake.bash
│   ├── install_onnx_runtime.bash
│   ├── ros_entrypoint.sh
│   └── run.sh
│
├── ci_checks
│   ├── check_px_parameter_contract.py
│   └── tests
│       └── test_check_px_parameter_contract.py
│
├── pyproject.toml
├── README.md
└── uv.lock
```

`colcon build` の直接対象は以下の 4 package。

| Package | 役割 |
|---|---|
| `custom_msgs` | ROS2 custom message generation |
| `px2` | camera / YOLO / inference node |
| `px3` | servo node / watch node |
| `px3_launch` | ROS2 launch package |

`Docker/`, `ci_checks/`, `calibration/`, `fixed_report/` は今回の `colcon build` の直接対象ではない。

---

## 2. Colcon Build CI の仕組み

新規に `.github/workflows/colcon-build.yaml` を作成し、GitHub Actions 上で ROS2 workspace の compile check を行う。

### CI の目的

この CI の目的は、C++ / ROS2 package が実際に build できるかを確認することである。

既存の `cpp-ci.yaml` は `clang-format` による format check であり、compile は確認しない。  
そのため、別 workflow として `colcon-build.yaml` を追加した。

### Trigger 条件

対象 branch は以下。

```yaml
branches: [main, day/pattern-A, day/pattern-B, night/pattern-C]
```

対象 path は以下。

```yaml
paths:
  - "SeamlessTrack/src/**"
  - ".github/workflows/colcon-build.yaml"
```

つまり、ROS2 package 配下または workflow 自体が変更されたときに CI が走る。

### CI 実行環境

GitHub Actions では以下の container を使う。

```yaml
container:
  image: ros:humble-ros-base-jammy
```

local の Dockerfile / run.sh は実機 runtime 用であり、camera device, Arduino device, X11, privileged Docker などが必要になる。  
GitHub Actions ではそれらの device は存在しないため、CI では runtime script を実行せず、compile check のみを行う。

### CI の step

`colcon-build.yaml` の処理順は以下。

| Step | 内容 |
|---:|---|
| 1 | repository checkout |
| 2 | build tools install |
| 3 | ONNX Runtime binary SDK install |
| 4 | ONNX Runtime install verification |
| 5 | rosdep dependency install |
| 6 | `colcon build` |
| 7 | `colcon test` / `colcon test-result` |

### Workspace path

CI では以下を環境変数として定義する。

```yaml
env:
  WORKSPACE_DIR: "SeamlessTrack"
```

そのため、`rosdep`, `colcon build`, `colcon test` はすべて以下のように実行する。

```bash
cd "${WORKSPACE_DIR}"
```

local の `/ros2_ws/work` と GitHub の `SeamlessTrack` を対応させるためである。

---

## 3. 変更 / 作成した file

今回作成・変更した file は以下。

| File | 種別 | 目的 |
|---|---|---|
| `.github/workflows/colcon-build.yaml` | 新規作成 | ROS2 workspace build CI |
| `SeamlessTrack/src/px2/CMakeLists.txt` | 修正 | ONNX Runtime / OpenCV / ROS2 dependency を CI build に対応 |
| `SeamlessTrack/src/px2/package.xml` | 推奨修正 | `std_msgs`, `ament_index_cpp` dependency を明示するため |
| `Docker/install_onnx_runtime.bash` | 変更なし | CI では使わない |
| `Docker/Dockerfile` | 変更なし | CI では使わない |
| `Docker/run.sh` | 変更なし | 実機 runtime 用のため CI では使わない |

---

## 4. 変更 / 作成した内容の説明と理由

### 4.1 `.github/workflows/colcon-build.yaml`

#### 作成理由

既存の C++ CI は `clang-format` のみであり、C++ compile / ROS2 package build を確認できなかった。  
そのため、ROS2 workspace を実際に `colcon build` する CI を追加した。

#### 主な内容

```yaml
name: colcon-build
```

この workflow は `SeamlessTrack/src/**` の変更時に起動する。

```yaml
branches: [main, day/pattern-A, day/pattern-B, night/pattern-C]
```

Pattern-A, Pattern-B, Pattern-C の branch に対応する。

```yaml
env:
  WORKSPACE_DIR: "SeamlessTrack"
  ONNXRUNTIME_VERSION: "1.14.1"
```

GitHub Actions 上では `SeamlessTrack` を workspace root として扱う。  
ONNX Runtime は binary SDK を直接 download して install する。

#### ONNX Runtime binary SDK install

`px2` の `yolo_inference.h` は以下の include path を期待している。

```cpp
#include <onnxruntime/core/session/onnxruntime_cxx_api.h>
```

そのため、CI では ONNX Runtime SDK を download した後、以下の path を作る。

```text
/usr/local/include/onnxruntime/core/session/onnxruntime_cxx_api.h
```

これにより、CMake から以下の header を検出できる。

```text
onnxruntime/core/session/onnxruntime_cxx_api.h
```

#### Dockerfile を使わない理由

Dockerfile / run.sh は local 実機 runtime 用である。  
camera, Arduino, X11, privileged container が前提になるため、GitHub Actions には適さない。

また、`Docker/install_onnx_runtime.bash` は ONNX Runtime source build 用であり、CI の compile check には重い。  
そのため、CI では source build ではなく binary SDK install を採用した。

---

### 4.2 `SeamlessTrack/src/px2/CMakeLists.txt`

#### 修正理由

前回の `colcon build` failure は `px2` の CMake configure で ONNX Runtime header / library が見つからなかったことが原因だった。

そのため、`px2/CMakeLists.txt` を ONNX Runtime binary SDK の配置に合わせて修正した。

#### ONNX Runtime 探索修正

以下のように、ONNX Runtime header と library を `/usr/local` から探すようにした。

```cmake
find_path(
  ONNX_RUNTIME_INCLUDE_DIR
  NAMES onnxruntime/core/session/onnxruntime_cxx_api.h
  HINTS
    /usr/local/include
    /usr/include
)

find_library(
  ONNX_RUNTIME_LIB
  NAMES onnxruntime
  HINTS
    /usr/local/lib
    /usr/local/lib64
    /usr/lib
    /usr/lib/x86_64-linux-gnu
)
```

見つからない場合は明示的に CMake error を出す。

```cmake
if(NOT ONNX_RUNTIME_INCLUDE_DIR)
  message(FATAL_ERROR "ONNX Runtime header not found: onnxruntime/core/session/onnxruntime_cxx_api.h")
endif()

if(NOT ONNX_RUNTIME_LIB)
  message(FATAL_ERROR "ONNX Runtime library not found: libonnxruntime.so")
endif()
```

これにより、ONNX Runtime が入っていない場合に原因がすぐ分かる。

#### include path 修正

以前は以下のような workspace 依存の path を使っていた。

```cmake
${CMAKE_SOURCE_DIR}/include
```

これは package 単位では不安定なので、以下に変更した。

```cmake
${CMAKE_CURRENT_SOURCE_DIR}/include
```

これにより、local の `/ros2_ws/work` と GitHub の `SeamlessTrack` の path 差分に依存しない。

#### OpenCV dependency 修正

OpenCV を 2 回 `find_package()` していたため、1 回に統一した。

```cmake
find_package(OpenCV REQUIRED COMPONENTS
  core
  imgproc
  imgcodecs
  videoio
  highgui
  dnn
  video
  tracking
)
```

`px2` は camera capture, image processing, YOLO preprocessing を使うため、`videoio`, `imgcodecs`, `dnn` を明示した。

#### ROS2 dependency 修正

`std_msgs` と `image_transport` を明示した。

```cmake
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
```

`ament_target_dependencies()` にも追加した。

```cmake
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  std_msgs
  sensor_msgs
  cv_bridge
  image_transport
  ament_index_cpp
  custom_msgs
  px3
)
```

---

### 4.3 `SeamlessTrack/src/px2/package.xml`

#### 修正理由

`px2` は `std_msgs` と `ament_index_cpp` を使うため、`package.xml` にも依存を明示するのが望ましい。

推奨修正は以下。

```xml
<depend>rclcpp</depend>
<depend>std_msgs</depend>
<depend>sensor_msgs</depend>
<depend>cv_bridge</depend>
<depend>image_transport</depend>
<depend>ament_index_cpp</depend>
<depend>custom_msgs</depend>
<depend>px3</depend>
```

`package.xml` が正しくないと、`rosdep install --from-paths src --ignore-src` で dependency が正しく解決されない可能性がある。

---

## 5. 今回の failure と対応

### 失敗内容

`colcon build` は以下のように進んだ。

| Package | 結果 |
|---|---|
| `px3_launch` | success |
| `custom_msgs` | success |
| `px3` | success |
| `px2` | failed |

`px2` の失敗原因は以下。

```text
ONNX Runtime header not found:
onnxruntime/core/session/onnxruntime_cxx_api.h
```

### 対応

`colcon-build.yaml` に ONNX Runtime binary SDK install step を追加し、次の header path を作るようにした。

```text
/usr/local/include/onnxruntime/core/session/onnxruntime_cxx_api.h
```

さらに `CMakeLists.txt` で `/usr/local/include` と `/usr/local/lib` を探索するようにした。

---

## 6. 最終構成

最終的な責務分担は以下。

| Workflow | 役割 |
|---|---|
| `cpp-ci.yaml` | C/C++ format check |
| `python-lint.yaml` | Python format / lint / unit test |
| `px-parameter-contract.yml` | launch parameter と C++ parameter の整合性 check |
| `colcon-build.yaml` | ROS2 workspace build / test check |

`colcon-build.yaml` は以下を検出できる。

| Check | 検出できる内容 |
|---|---|
| C++ compile | include error, type error |
| Link | missing library, unresolved symbol |
| ROS2 dependency | `package.xml`, `CMakeLists.txt` の dependency 不整合 |
| custom message generation | `custom_msgs/msg/AbsResult.msg` の生成失敗 |
| package install | launch package / executable install failure |
| basic test | `colcon test` failure |

---

## 7. 残タスク

今回の主修正は `px2` の ONNX Runtime build failure 対応である。  
ただし、以下は別途修正候補として残る。

| File | 内容 | Priority |
|---|---|---:|
| `px3/src/watch_node.cpp` | `RCLCPP_DEBUG` の format warning 修正 | 中 |
| `px3_launch/setup.cfg` | `script-dir` / `install-scripts` warning 修正 | 低 |
| `px2/package.xml` | `std_msgs`, `ament_index_cpp` dependency 追加 | 中 |
| `colcon-build.yaml` | 初回安定までは `Verify ONNX Runtime install` step を残す | 中 |
| `colcon-build.yaml` | build 安定後、必要なら `colcon test` を separate job に分離 | 低 |

---

## 8. まとめ

今回の作業では、ROS2 workspace を GitHub Actions 上で build するために、`colcon-build.yaml` を新規作成した。

重要な前提は、local Docker の `/ros2_ws/work` が GitHub 上では `SeamlessTrack` に対応すること。  
そのため、CI では `WORKSPACE_DIR=SeamlessTrack` として `cd SeamlessTrack` 後に `rosdep`, `colcon build`, `colcon test` を実行する。

また、`px2` は ONNX Runtime C++ API に依存しているため、CI では ONNX Runtime binary SDK を install し、`yolo_inference.h` が期待する nested include path を明示的に作る構成にした。

この構成により、`custom_msgs`, `px2`, `px3`, `px3_launch` の ROS2 package build を GitHub Actions 上で検証できる。
