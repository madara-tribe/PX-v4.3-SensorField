# Colcon Build CI 導入 Report

## 0. Executive Summary

この report は、ROS2 workspace に対して `colcon build` を GitHub Actions 上で実行する CI を追加した内容をまとめたものです。

今回の主目的は以下です。

| 目的 | 内容 |
|---|---|
| Build CI 追加 | `.github/workflows/colcon-build.yaml` を作成し、ROS2 package を CI 上で build する |
| GitHub / local path 差分の吸収 | local の `/ros2_ws/work` を、GitHub 上では `SeamlessTrack` として扱う |
| `px2` build failure 修正 | ONNX Runtime C++ SDK を CI 内で install し、`px2` の CMake が header/library を見つけられるようにする |
| warning / dependency 整理 | `watch_node.cpp`, `setup.cfg`, `px2/package.xml` の残 warning / dependency を整理する |

---

## 1. Folder 構成

### 1.1 Workspace path 対応

| 環境 | Workspace root | Build command |
|---|---|---|
| Local Ubuntu / Docker runtime | `/ros2_ws/work` | `cd /ros2_ws/work && colcon build` |
| GitHub Actions | `SeamlessTrack` | `cd SeamlessTrack && colcon build` |

GitHub Actions では `WORKSPACE_DIR=SeamlessTrack` を使い、`rosdep`, `colcon build`, `colcon test` をすべて `SeamlessTrack` 配下で実行する。

### 1.2 CI 対象 package

```text
SeamlessTrack
└── src
    ├── custom_msgs
    ├── px2
    ├── px3
    └── px3_launch
```

| Package | 役割 | CI build 対象 |
|---|---|---:|
| `custom_msgs` | ROS2 custom message generation | Yes |
| `px2` | camera / YOLO / inference node | Yes |
| `px3` | servo node / watch node | Yes |
| `px3_launch` | ROS2 launch package | Yes |

### 1.3 関連 file

```text
.
├── .github
│   └── workflows
│       └── colcon-build.yaml
│
├── SeamlessTrack
│   └── src
│       ├── custom_msgs
│       ├── px2
│       ├── px3
│       └── px3_launch
│
├── Docker
│   ├── Dockerfile
│   ├── install_onnx_runtime.bash
│   └── run.sh
│
└── ci_checks
    └── check_px_parameter_contract.py
```

`Docker/` 配下は local 実機 runtime 用であり、今回の GitHub Actions build CI では直接使わない。

---

## 2. Colcon Build CI の仕組み

### 2.1 追加した workflow

```text
.github/workflows/colcon-build.yaml
```

この workflow は、ROS2 workspace を GitHub Actions 上で build / test するための CI である。

### 2.2 Trigger

```yaml
on:
  push:
    branches: [main, day/pattern-A, day/pattern-B, night/pattern-C]
    paths:
      - "SeamlessTrack/src/**"
      - ".github/workflows/colcon-build.yaml"

  pull_request:
    branches: [main, day/pattern-A, day/pattern-B, night/pattern-C]
    paths:
      - "SeamlessTrack/src/**"
      - ".github/workflows/colcon-build.yaml"
```

| Trigger | 意味 |
|---|---|
| `push.branches` | 指定 branch に push されたときに実行 |
| `pull_request.branches` | PR の target branch が指定 branch のときに実行 |
| `paths` | ROS2 package または workflow 自体が変更された場合だけ実行 |

### 2.3 実行環境

```yaml
container:
  image: ros:humble-ros-base-jammy
```

GitHub Actions では `ros:humble-ros-base-jammy` container を使う。  
local の `Dockerfile` / `run.sh` は camera device, Arduino device, X11, privileged container を前提にするため、GitHub Actions では使わない。

### 2.4 CI flow

```text
checkout
  ↓
install build tools
  ↓
install ONNX Runtime binary SDK
  ↓
verify ONNX Runtime install
  ↓
rosdep install
  ↓
colcon build
  ↓
colcon test
  ↓
colcon test-result
```

| Step | 内容 | 目的 |
|---:|---|---|
| 1 | checkout | repository を取得 |
| 2 | install build tools | compiler, rosdep, colcon, OpenCV などを install |
| 3 | install ONNX Runtime SDK | `px2` が必要とする ONNX Runtime C++ header/library を install |
| 4 | verify ONNX Runtime install | header/library の配置を CI log に出す |
| 5 | rosdep install | ROS2 package dependency を解決 |
| 6 | colcon build | ROS2 workspace を build |
| 7 | colcon test | package test を実行 |
| 8 | colcon test-result | test result を出力 |

---

## 3. Failure → Cause → Fix

### 3.1 発生していた failure

| Package | 結果 |
|---|---|
| `custom_msgs` | success |
| `px3_launch` | success |
| `px3` | success |
| `px2` | failed |

`px2` は CMake configure 段階で以下の error により失敗していた。

```text
ONNX Runtime header not found:
onnxruntime/core/session/onnxruntime_cxx_api.h
```

### 3.2 原因

| 原因 | 説明 |
|---|---|
| ONNX Runtime SDK が CI container に存在しない | `ros:humble-ros-base-jammy` には ONNX Runtime C++ SDK が入っていない |
| `px2` が ONNX Runtime C++ API を include している | `yolo_inference.h` が `onnxruntime/core/session/onnxruntime_cxx_api.h` を要求 |
| Dockerfile の ONNX install は CI で使っていない | local Dockerfile は runtime 用であり、GitHub Actions の workflow とは別環境 |
| CMake の ONNX 探索先が CI install 先と合っていなかった | `/usr/local/include`, `/usr/local/lib` を明示する必要があった |

### 3.3 Fix

| Fix | 内容 |
|---|---|
| `colcon-build.yaml` に ONNX Runtime binary SDK install step を追加 | source build ではなく prebuilt SDK を使う |
| nested include path を作成 | `/usr/local/include/onnxruntime/core/session/onnxruntime_cxx_api.h` を作る |
| `px2/CMakeLists.txt` を修正 | `/usr/local/include`, `/usr/local/lib` から ONNX Runtime を探す |
| install verification step を追加 | header/library の存在を CI log で確認する |

---

## 4. 変更 / 作成した file

| File | 種別 | 変更内容 | 理由 |
|---|---|---|---|
| `.github/workflows/colcon-build.yaml` | 新規作成 / 修正 | ROS2 workspace build CI を追加 | C++ compile / link / ROS2 dependency を CI で検証するため |
| `SeamlessTrack/src/px2/CMakeLists.txt` | 修正 | ONNX Runtime / OpenCV / ROS2 dependency を整理 | `px2` の build failure を解消するため |
| `SeamlessTrack/src/px3/src/watch_node.cpp` | 修正 | `RCLCPP_DEBUG` の format warning を修正 | build warning を減らし、将来の `-Werror` に備えるため |
| `SeamlessTrack/src/px3_launch/setup.cfg` | 修正 | `script-dir` / `install-scripts` を underscore 形式に変更 | setuptools deprecation warning を解消するため |
| `SeamlessTrack/src/px2/package.xml` | 修正 | `std_msgs`, `ament_index_cpp` dependency を追加 | CMake と package metadata の整合性を取るため |
| `Docker/Dockerfile` | 変更なし | CI では使用しない | 実機 runtime 用であり、GitHub Actions には device がないため |
| `Docker/install_onnx_runtime.bash` | 変更なし | CI では使用しない | source build は CI には重いため |
| `Docker/run.sh` | 変更なし | CI では使用しない | camera / Arduino / X11 / privileged Docker 前提のため |

---

## 5. 変更内容の詳細

### 5.1 `.github/workflows/colcon-build.yaml`

#### 追加した主な設定

```yaml
env:
  WORKSPACE_DIR: "SeamlessTrack"
  ONNXRUNTIME_VERSION: "1.14.1"
```

| 設定 | 理由 |
|---|---|
| `WORKSPACE_DIR=SeamlessTrack` | GitHub 上の ROS2 workspace root を明示するため |
| `ONNXRUNTIME_VERSION=1.14.1` | Dockerfile 側の ONNX Runtime version と合わせるため |

#### ONNX Runtime binary SDK install

CI 内で以下を作成する。

```text
/usr/local/include/onnxruntime/core/session/onnxruntime_cxx_api.h
/usr/local/lib/libonnxruntime.so
```

`px2` の source は nested include path を要求するため、binary SDK の header を `/usr/local/include/onnxruntime/core/session/` に配置する。

#### Verify ONNX Runtime install step

初回安定までは以下の確認 step を残す。

```bash
find /usr/local/include -name 'onnxruntime_cxx_api.h' -print
find /usr/local/include -name 'onnxruntime_c_api.h' -print
find /usr/local/lib -name 'libonnxruntime*' -print
ldconfig -p | grep onnxruntime || true
```

理由は、GitHub Actions 上で ONNX Runtime の header/library 配置を log から確認できるようにするためである。  
build が安定した後は、この step は簡略化または削除できる。

#### `colcon test` の扱い

現在は `Build ROS2 workspace` の後に `Test ROS2 workspace` を同一 job 内で実行する。  
build が安定した後、CI 時間や failure の切り分けを良くしたい場合は、`colcon test` を separate job に分離できる。

---

### 5.2 `SeamlessTrack/src/px2/CMakeLists.txt`

#### ONNX Runtime 探索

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

| 修正 | 理由 |
|---|---|
| `/usr/local/include` を探索 | CI が ONNX Runtime header をここに入れるため |
| `/usr/local/lib` を探索 | CI が `libonnxruntime.so` をここに入れるため |
| `FATAL_ERROR` を追加 | ONNX Runtime が見つからない場合に原因を明確にするため |

#### include path 修正

```cmake
target_include_directories(${PROJECT_NAME} PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${ONNX_RUNTIME_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)
```

`${CMAKE_SOURCE_DIR}/include` ではなく `${CMAKE_CURRENT_SOURCE_DIR}/include` を使う。  
これにより、local の `/ros2_ws/work` と GitHub の `SeamlessTrack` の path 差分に依存しない。

#### OpenCV dependency 整理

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

OpenCV の `find_package()` を 1 回に統一し、`px2` が使う component を明示した。

#### ROS2 dependency 整理

```cmake
find_package(std_msgs REQUIRED)
find_package(image_transport REQUIRED)
```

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

`px2` の include / source で使う dependency を CMake 側に明示した。

---

### 5.3 `SeamlessTrack/src/px3/src/watch_node.cpp`

#### 修正内容

`RCLCPP_DEBUG` の format warning を修正した。

Before:

```cpp
RCLCPP_DEBUG(get_logger(), "watch_node: PIR debounce (PRId64 ms < %dms)", elapsed_ms,
             pir_debounce_ms_);
```

After:

```cpp
#include <cinttypes>

RCLCPP_DEBUG(get_logger(), "watch_node: PIR debounce (%" PRId64 " ms < %d ms)",
             static_cast<int64_t>(elapsed_ms), pir_debounce_ms_);
```

#### 理由

`elapsed_ms` が `long int` / `int64_t` 系の値であるのに、format string 側で正しく扱えていなかった。  
その結果、以下の warning が発生していた。

| Warning | 原因 |
|---|---|
| `%d expects int` | `elapsed_ms` の型と format specifier が一致していない |
| `too many arguments for format` | `PRId64` が macro として展開されず、文字列として扱われていた |

`<cinttypes>` と `%" PRId64 "` を使うことで、`int64_t` に対応した format string に修正した。

---

### 5.4 `SeamlessTrack/src/px3_launch/setup.cfg`

#### 修正内容

setuptools の deprecation warning を解消した。

| Before | After |
|---|---|
| `script-dir` | `script_dir` |
| `install-scripts` | `install_scripts` |

#### 理由

dash-separated key は将来の setuptools で非対応になる warning が出る。  
underscore 形式に変更することで warning を解消し、将来の互換性を上げる。

---

### 5.5 `SeamlessTrack/src/px2/package.xml`

#### 修正内容

`px2` の dependency を整理し、以下を追加した。

```xml
<depend>std_msgs</depend>
<depend>ament_index_cpp</depend>
```

最終的な dependency は以下。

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

#### 理由

`px2` の CMake / source 側で `std_msgs` と `ament_index_cpp` を使うため、`package.xml` にも明示する必要がある。  
これにより、`rosdep install --from-paths src --ignore-src` と CMake dependency の整合性が取れる。

---

## 6. Design Decisions

### 6.1 Dockerfile を CI で使わない

| 判断 | 理由 |
|---|---|
| Dockerfile を CI で直接 build しない | OpenCV / ONNX Runtime の source build が重く、CI 時間が長くなるため |
| `run.sh` を CI で使わない | camera, Arduino, X11, privileged container が必要な実機 runtime script のため |
| `install_onnx_runtime.bash` を CI で使わない | source build 前提であり、CI の compile check には過剰なため |

### 6.2 ONNX Runtime binary SDK を使う

| 判断 | 理由 |
|---|---|
| binary SDK を download する | CI で高速に ONNX Runtime header/library を用意できる |
| `/usr/local/include/onnxruntime/core/session` を作る | `yolo_inference.h` の include path と一致させるため |
| `/usr/local/lib` に library を置く | CMake の `find_library()` で見つけやすくするため |

### 6.3 `colcon test` は現時点では同一 job に置く

| 判断 | 理由 |
|---|---|
| build 後に同一 job で `colcon test` を実行 | 最初の CI としては構成が単純で分かりやすい |
| 安定後に separate job 化を検討 | build failure と test failure の切り分けを良くできるため |

---

## 7. 最終構成

最終的な CI の責務分担は以下。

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

## 8. まとめ

今回の作業では、ROS2 workspace を GitHub Actions 上で build / test するために、`colcon-build.yaml` を新規作成した。

重要な前提は、local Docker の `/ros2_ws/work` が GitHub 上では `SeamlessTrack` に対応すること。  
そのため、CI では `WORKSPACE_DIR=SeamlessTrack` として `cd SeamlessTrack` 後に `rosdep`, `colcon build`, `colcon test` を実行する。

また、`px2` は ONNX Runtime C++ API に依存しているため、CI では ONNX Runtime binary SDK を install し、`yolo_inference.h` が期待する nested include path を明示的に作る構成にした。

追加で、以下の残 warning / dependency 整理も反映した。

| File | 反映内容 |
|---|---|
| `px3/src/watch_node.cpp` | `RCLCPP_DEBUG` format warning 修正 |
| `px3_launch/setup.cfg` | `script-dir` / `install-scripts` warning 修正 |
| `px2/package.xml` | `std_msgs`, `ament_index_cpp` dependency 追加 |
| `colcon-build.yaml` | 初回安定までは `Verify ONNX Runtime install` step を残す |
| `colcon-build.yaml` | build 安定後、必要なら `colcon test` separate job 化を検討 |

この構成により、`custom_msgs`, `px2`, `px3`, `px3_launch` の ROS2 package build を GitHub Actions 上で検証できる。
