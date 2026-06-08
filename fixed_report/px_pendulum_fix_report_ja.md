# PX システム — 振り子現象 修正テストレポート

**プロジェクト:** PX System — Pattern-B-test1  
**実施日:** 2026-05-26  
**次のマイルストーン:** Phase 2 GPU推論（TensorRT）

---

## 1. 概要

本レポートは、PX Pattern-B トラッキングシステムで発生したサーボの振り子現象（Pendulum oscillation）に対する原因分析・修正内容・テスト結果をまとめたものである。

6つの修正（MA〜MF）を調査した。最も良好な結果を示した構成は以下の通り：

> **Calibrated MA + MB + MC + MD + ME**

Pattern-B は Pattern-A の2ノード構成（px2 + px3）に対し、PIR センサーによる wakeup を担う `watch_node` を加えた3ノード構成である。サーボ制御・PD制御の実装は Pattern-A と共通であるため、MA〜ME の修正はそのまま適用可能である。

---

## 2. 問題の内容

Pattern-B のテスト中、ターゲット（人間）が静止しているにもかかわらず、サーボが左右に振り子運動を繰り返し、目標位置に収束しない現象が発生した。

### 特定された根本原因

| 原因 | 場所 | 説明 |
|---|---|---|
| A — PDゲイン / MAX_STEP の過大設定 | `inference.h` | Kp=0.6、MAX_STEP=5° により制御出力が飽和。飽和中はKd項が機能せず制動が効かない |
| B — PD更新にdtを考慮していない | `axis_pd_controller.hpp` | Kd項が経過時間で正規化されておらず、実効制動力がループレートに依存していた |
| C — DETECT遷移直後の微分スパイク | `inference.cpp` | `reset(0)` で `prev_err=0` にリセットされるため、初回フレームで不正な大きな微分値が発生 |
| D — ACKがサーボの物理的到達を保証しない | `px3_servo_node.cpp` | `servo_write()` 直後にACKが返されており、サーボはまだ移動中だった |
| E — Dead zoneがない | `inference.cpp` | 微小誤差でも常にサーボコマンドが発行され続け、停止できなかった |
| F — カメラが5fpsで動作 | `cap_.open()` | 30fps要求に対し、V4L2のfps交渉が失敗して5fps（264ms/frame）にフォールバックしていた |

---

## 3. 適用した修正

### MA — PDゲイン・MAX_STEPのキャリブレーション＋ROSパラメータ化

**対象ファイル:**
- `inference.h` — ゲイン値変更・`const` 除去
- `inference.cpp` — `declare_parameter` 5行追加
- `px3_system_launch.py` — `DeclareLaunchArgument` / `ParameterValue` 5パラメータ追加

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `MAX_STEP` | `const double 5.0` | `double 3.0`（`const` 除去・ROSパラメータ化） |
| `kp_yaw_` / `kp_pitch_` | `0.6` | `0.3` |
| `kd_yaw_` / `kd_pitch_` | `0.6` | `0.2` |

`inference.cpp` コンストラクタの `y_center_deg_` 宣言直後に以下を追加：

```cpp
MAX_STEP  = declare_parameter<double>("max_step_deg", 3.0);
kp_yaw_   = declare_parameter<double>("kp_yaw",       0.3);
kd_yaw_   = declare_parameter<double>("kd_yaw",       0.2);
kp_pitch_ = declare_parameter<double>("kp_pitch",     0.3);
kd_pitch_ = declare_parameter<double>("kd_pitch",     0.2);
```

`px3_system_launch.py` に追加した `DeclareLaunchArgument`:

```python
arg_max_step = DeclareLaunchArgument("max_step_deg", default_value="3.0")
arg_kp_yaw   = DeclareLaunchArgument("kp_yaw",       default_value="0.3")
arg_kd_yaw   = DeclareLaunchArgument("kd_yaw",       default_value="0.2")
arg_kp_pitch = DeclareLaunchArgument("kp_pitch",     default_value="0.3")
arg_kd_pitch = DeclareLaunchArgument("kd_pitch",     default_value="0.2")
```

リファクタリング後の使用例：

```bash
ros2 launch px3_launch px3_system_launch.py kp_yaw:=0.25 kd_yaw:=0.15
```

---

### MB — dt実測値によるPD正規化

**対象ファイル:**
- `axis_pd_controller.hpp` — `updateFromErrorRad()` シグネチャ・Kd項変更
- `inference.h` — `computeYawDeg` / `computePitchDeg` シグネチャ変更
- `inference.cpp` — `t_prev` / `dt` 計測追加、`runPipelineLoop()` 変更

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `updateFromErrorRad` シグネチャ | `(double err_rad)` | `(double err_rad, double dt = 1.0)` |
| Kd項 | `Kd * d_err_deg` | `(dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0` |
| `computeYawDeg` / `computePitchDeg` シグネチャ | `(box)` | `(box, double dt)` |
| `runPipelineLoop` | dt計測なし | `t_prev` / `t_now` を追加し実測 `dt` を計算 |

`axis_pd_controller.hpp` の変更：

```cpp
// 修正前
double updateFromErrorRad(double err_rad) {
  const double d_err_deg = err_deg - prev_err_deg;
  double delta_deg = Kp * err_deg + Kd * d_err_deg;
  ...
}

// 修正後
double updateFromErrorRad(double err_rad, double dt = 1.0) {
  // dt==0.0 は初回フレームを示す。Kd項をスキップして微分スパイクを防ぐ。
  const double d_term = (dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0;
  double delta_deg = Kp * err_deg + d_term;
  ...
}
```

`runPipelineLoop()` への追加（DETECT+TRACK ブロック先頭）：

```cpp
auto t_prev = std::chrono::steady_clock::now(); // ループ外で初期化

// DETECT+TRACK ブロック内
const auto   t_now = std::chrono::steady_clock::now();
const double dt    = std::chrono::duration<double>(t_now - t_prev).count();
t_prev = t_now;
```

---

### MC — DETECT遷移直後の初回フレームで微分をスキップ

**対象ファイル:**
- `inference.h` — `first_detect_frame_` メンバ変数追加
- `inference.cpp` — `enterDetectTrackMode()` に1行追加、`runPipelineLoop()` に `effective_dt` 計算追加

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `first_detect_frame_` フラグ | なし | `bool first_detect_frame_{true}` を追加 |
| `enterDetectTrackMode()` | `reset(0.0)` のみ | `first_detect_frame_ = true` を追加 |
| `computeYaw` / `computePitch` 呼び出し | `dt` をそのまま渡す | 初回フレームは `effective_dt = 0.0` で Kd 項スキップ |

```cpp
// enterDetectTrackMode() に追加
first_detect_frame_ = true;

// runPipelineLoop() の DETECT ブロック内
const double effective_dt = first_detect_frame_ ? 0.0 : dt;
first_detect_frame_ = false;
computeYawDeg(box, effective_dt);
computePitchDeg(box, effective_dt);
```

---

### MD — ACKタイムアウト拡大・サーボ到達待ち追加

**対象ファイル:**
- `inference.h` — `kAckTimeoutMs` 変更
- `px3_servo_node.h` — `SERVO_ARRIVAL_WAIT_MS` 定数追加
- `px3_servo_node.cpp` — `on_angle()` に `sleep_for` 追加

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `kAckTimeoutMs` | `10` ms | `50` ms（`SERVO_ARRIVAL_WAIT_MS 30ms` + ROS通信マージン `20ms`） |
| `SERVO_ARRIVAL_WAIT_MS` 定数 | なし | `px3_servo_node.h` に `inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;` 追加 |
| `on_angle()` | ACKを即時 publish | `sleep_for(SERVO_ARRIVAL_WAIT_MS)` 後に ACK publish |

`px3_servo_node.h` への追加：

```cpp
// MG996R が目標角度に物理的に到達するまでの待機時間（ms）
// kAckTimeoutMs (inference.h) = SERVO_ARRIVAL_WAIT_MS + ROS通信マージン(20ms)
inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;
```

`px3_servo_node.cpp` — `on_angle()` の変更：

```cpp
void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
  if (board_) {
    if (msg->x_angle != 0.0f)
      board_->servo_write(SERVO_X_PIN, static_cast<int>(msg->x_angle));
    if (msg->y_angle != 0.0f)
      board_->servo_write(SERVO_Y_PIN, static_cast<int>(msg->y_angle));
    // サーボが物理的に目標角度に到達するまで待機
    std::this_thread::sleep_for(std::chrono::milliseconds(SERVO_ARRIVAL_WAIT_MS));
  }
  std_msgs::msg::Bool ack;
  ack.data = true;
  ack_pub_->publish(ack);
}
```

---

### ME — Dead zone（不感帯）の追加

**対象ファイル:**
- `inference.h` — `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` 定数追加
- `inference.cpp` — `runPipelineLoop()` に dead zone チェック追加

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `kYawDeadZoneDeg` | なし | `static constexpr double kYawDeadZoneDeg = 1.5` |
| `kPitchDeadZoneDeg` | なし | `static constexpr double kPitchDeadZoneDeg = 1.5` |
| `publishState` 呼び出し | 常に実行 | 両軸ともdead zone内の場合はスキップ |

`runPipelineLoop()` の dead zone チェック：

```cpp
computeYawDeg(box, effective_dt);
computePitchDeg(box, effective_dt);

const bool yaw_in_dead   = std::abs(yaw_axis_.prev_err_deg)   < kYawDeadZoneDeg;
const bool pitch_in_dead = std::abs(pitch_axis_.prev_err_deg) < kPitchDeadZoneDeg;
if (!yaw_in_dead || !pitch_in_dead) {
  publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
}
```

---

### MF — カメラFOURCC（MJPEG）の明示設定（**適用しない**）

**対象:** `inference.cpp` — `cap_.open()` の直後

| 項目 | 修正前 | 修正後（テストのみ） |
|---|---|---|
| `CAP_PROP_FOURCC` | 設定なし | `cv::VideoWriter::fourcc('M','J','P','G')` |

> **注記:** MFはテストの結果、本番環境への適用を見送り。詳細はセクション6参照。

---

## 4. テスト結果

| 組み合わせ | 効果 | 備考 |
|---|---|---|
| MA（初期値）のみ | ベースライン | MAX_STEP=5、Kp=0.6、Kd=0.6。振り子現象あり |
| MA + MB + MC | **改善** | 振り子運動が低減。動作がスムーズになった。dt正規化と初回微分スパイク除去の両方が寄与 |
| MA + MB + MC + MD | **さらに改善** | さらにスムーズになった。`servo_write` 到達待ち（30ms）により、サーボが目標角度に到達する前に次のフレームを処理する問題が解消 |
| MA + MB + MC + ME | 微小な変化 | 振り子への目立った変化はないが、setpoint付近での安定性向上のため追加 |
| **Calibrated MA + MB + MC + MD + ME** | **最良結果** | MAX_STEP=3、Kp=0.3、Kd=0.2。サーボがターゲット位置に収束・保持できた。本番構成として採用 |
| MA + MB + MC + MF（キャリブ前） | 悪化 | fpsは5→30に改善したが、変な挙動が増加。振り子への改善なし |
| Calibrated MA + MB + MC + MF | 悪化 | 同様の結果。1920×1080 MJPEG 30fpsにより検出が不安定化。MFを除外 |

**採用構成：Calibrated MA + MB + MC + MD + ME**

---

## 5. 最終パラメータ値（本番環境）

| パラメータ | 値 | 場所 |
|---|---|---|
| `MAX_STEP` | `3.0` 度 | `inference.h` |
| `kp_yaw_` / `kp_pitch_` | `0.3` | `inference.h` |
| `kd_yaw_` / `kd_pitch_` | `0.2` | `inference.h` |
| `kAckTimeoutMs` | `50` ms | `inference.h` |
| `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` | `1.5` 度 | `inference.h` |
| `SERVO_ARRIVAL_WAIT_MS` | `30` ms | `px3_servo_node.h` |
| `on_angle()` サーボ到達待ち | `30` ms | `px3_servo_node.cpp` |
| dt計測 | `steady_clock` | `inference.cpp` — `runPipelineLoop()` |
| MF（MJPEG） | **適用しない** | 検出が悪化したため本番から除外 |

---

## 6. 除外した修正 — MF（MJPEG FOURCC）

MFは `applyCameraSettingsToCap()` の前に `CAP_PROP_FOURCC` をMJPEGに設定し、カメラのフレームレートを5fpsから30fpsに引き上げることを目的としていた。

キャリブレーション前・後の2パターンでテストした結果、いずれも異常な挙動（誤検出、bboxの急激な跳躍）が増加し、振り子運動への改善効果は見られなかった。

**推定原因:** 1920×1080 MJPEG 30fps 環境では、CPU上でのYOLO推論レイテンシ（約100〜200ms）によりフレームキューが蓄積し、古いフレームに対する検出結果が処理されていた。

**判断:** MFは**マージしない**。カメラfpsの問題は、計画中のJetson Orin移行とGPU推論パイプライン（TensorRT）実装後に改めて検討する。

除去したコードの代わりに、以下のコメントを `inference.cpp` に残した：

```cpp
// NOTE: MJPEG FOURCC (CAP_PROP_FOURCC) was tested to raise fps from 5 to 30,
// but caused misdetections and bbox instability due to CPU inference latency
// (frame queue build-up at 30fps). Excluded from production.
// Re-evaluate after Jetson + TensorRT migration. (2026-05-26)
```

---

## 7. 変更ファイルサマリー

| ファイル | 修正 | 変更内容 |
|---|---|---|
| `inference.h` | MA / MC / MD / ME / MB | ゲイン値変更・`const`除去、`first_detect_frame_` 追加、`kAckTimeoutMs` 50ms、dead zone定数追加、`computeYaw/Pitch` シグネチャ変更 |
| `inference.cpp` | MA / MB / MC / ME | `declare_parameter` 5行追加、`t_prev`/`dt`計測追加、`enterDetectTrackMode()` 1行追加、dead zoneチェック追加 |
| `axis_pd_controller.hpp` | MB | `updateFromErrorRad()` に `dt` 引数追加、Kd項をdt正規化 |
| `px3_servo_node.h` | MD | `SERVO_ARRIVAL_WAIT_MS = 30` 定数追加 |
| `px3_servo_node.cpp` | MD | `on_angle()` に `sleep_for(SERVO_ARRIVAL_WAIT_MS)` 追加 |
| `px3_system_launch.py` | MA | 5パラメータの `DeclareLaunchArgument` / `ParameterValue` / `LaunchDescription` 追加 |
| `watch_node.h / watch_node.cpp` | — | **変更なし**（PIR仲介ロジックはサーボ制御と独立） |

---

## 8. GitHub反映コミットメッセージ

```
fix(pendulum): apply MA-ME to Pattern-B; exclude MF

MA: calibrate PD gains (Kp=0.3, Kd=0.2, MAX_STEP=3deg)
    + expose as ROS params (max_step_deg, kp/kd_yaw/pitch)
MB: normalize Kd term by dt (steady_clock measurement)
MC: skip derivative on first DETECT frame (first_detect_frame_ flag)
MD: add SERVO_ARRIVAL_WAIT_MS=30ms in on_angle(); kAckTimeoutMs=50ms
ME: add dead zone 1.5deg on both axes; skip publishState if in zone

MF (MJPEG FOURCC for 30fps): tested but degraded detection.
Root cause: 30fps MJPEG + CPU YOLO inference causes frame queue
build-up and stale detections. Will be revisited after Jetson
migration with TensorRT inference pipeline.
```
