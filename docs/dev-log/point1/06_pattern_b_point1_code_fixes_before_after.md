# Point1修正のPattern-Bへの適用 Before/After（適用済み）

## 0. まとめ：Pattern-Cで行ったPoint1修正のおさらい

| # | 内容 | 対象 |
|---|---|---|
| ① | accumulator/dead-zone不整合バグの解消（`errorDeg()`/`commit()`分離） | axis_pd_controller.hpp, inference.h/cpp |
| ② | dead zone 1.5→2.0deg、max_step_deg 3.0→1.2（C++デフォルト値） | inference.h/cpp |
| ③ | publishState()のACK待ち非同期化、QoS `KeepLast(1)`化 | inference.cpp |
| ④ | 不要になったACK待ち機構(dead code)の削除＋CI契約テスト/yamlの同期 | inference.h/cpp, ci_checks, control_params.yaml |

Pattern-Bにも①②③④を移植し、実機検証まで完了した（検証結果は`px_pattern_b_point1_verification_report.md`参照）。以下、実際に適用した変更内容を記録する。

## 1. 適用方針・スコープ（適用時の判断根拠）

- ①③④は無条件で適用（実機で有効性が確認済みの構造修正）
- ②のうち**dead zone拡大(1.5→2.0)は適用**。①③との組み合わせで有効性が確認済み
- ②のうち**max_step_degは要注意**: Pattern-Cでも`launch_px.sh`が`max_step_deg:=3.0`を明示上書きしていたためC++側デフォルト変更(1.2)は実運用に反映されていなかった。Pattern-Bも同様の構造で、`run.sh`はmax_step_degを上書きしておらず、実効値は`px3_system_launch.py`の`DeclareLaunchArgument("max_step_deg", default_value="3.0")`（49行目）で決まる。かつ検証レポートの通りmax_step_degの最終推奨値は**保留中**のため、**C++側のデフォルト値のみ1.2に変更し、`px3_system_launch.py`側は変更しなかった**（＝Pattern-Bの実運用速度は3.0のまま）
- kp_yaw=0.4/kd_yaw=0.5のようなPattern-C固有の実機チューニング値はPattern-Bには持ち込まず、デフォルト値(kp_yaw=0.3/kd_yaw=0.2)のまま検証した（検証結果は`px_pattern_b_point1_verification_report.md`参照）
- YOLO11モデルへの換装・カメラfps再適用・`CAP_V4L2`明示指定は、Point1修正とは無関係なPattern-C独自の差分のため**対象外**（必要なら別タスクとして扱う）

---

## 2. 修正①: axis_pd_controller.hpp

### Before
```cpp
double updateFromErrorRad(double err_rad, double dt = 1.0) {
  const double err_deg = err_rad * 180.0 / PX_PI;

  const double d_term = (dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0;

  double delta_deg = Kp * err_deg + d_term;
  delta_deg = std::clamp(delta_deg, -max_step_deg, max_step_deg);

  pos_deg += delta_deg;
  prev_err_deg = err_deg;
  const double servo = center_deg + pos_deg;
  return std::clamp(servo, min_deg, max_deg);
}
```

### After
```cpp
// 「誤差計算(副作用なし)」と「状態コミット(副作用あり)」を分離
double errorDeg(double err_rad) const {
  return err_rad * 180.0 / PX_PI;
}

// dead zone外と判定した時だけ呼ぶ。pos_deg/prev_err_degを実際に進める。
double commit(double err_deg, double dt = 1.0) {
  const double d_term = (dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0;

  double delta_deg = Kp * err_deg + d_term;
  delta_deg = std::clamp(delta_deg, -max_step_deg, max_step_deg);

  pos_deg += delta_deg; // ← dead zone内では呼ばれない = 実送信角度と一致し続ける
  prev_err_deg = err_deg;
  const double servo = center_deg + pos_deg;
  return std::clamp(servo, min_deg, max_deg);
}
```

併せて、`updateFromErrorRad()`を参照していた古いコメント(`validate()`の説明文)も`errorDeg() / commit()`に更新した（適用中に発見した追加修正）。

---

## 3. 修正①②④: inference.h

### Before
```cpp
// --- Standard library ---
#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
```
### After
```cpp
// --- Standard library ---
#include <atomic>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>
```
（`ack_mtx_`/`ack_cv_`が無くなるため`<mutex>`/`<condition_variable>`は不要）

---

### Before
```cpp
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;
  std::atomic<bool> wakeup_requested_{false};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ack_sub_;
  rclcpp::CallbackGroup::SharedPtr ack_group_;
  std::mutex ack_mtx_;
  std::condition_variable ack_cv_;
  bool ack_ready_ = false;

  // ===== Config / resources =====
```
### After
```cpp
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;
  std::atomic<bool> wakeup_requested_{false};

  // ===== Config / resources =====
```
（④: ACK待ち機構一式を削除。Pattern-Cで一度`last_ack_time_`を追加してから削除する回り道をしたが、Pattern-Bでは最初から削除後の最終形で適用した）

---

### Before
```cpp
  bool first_detect_frame_{true}; // DETECT遷移直後の初回フレームフラグ
  static constexpr double kMinBoxArea = 1.0;
  static constexpr double kTargetYRatio = 0.5;
  // SERVO_ARRIVAL_WAIT_MS (30ms, px3_servo_node.h) + ROS通信マージン (20ms)
  static constexpr int kAckTimeoutMs = 50;
  static constexpr double kYawDeadZoneDeg = 1.5;
  static constexpr double kPitchDeadZoneDeg = 1.5;
```
### After
```cpp
  bool first_detect_frame_{true}; // DETECT遷移直後の初回フレームフラグ
  static constexpr double kMinBoxArea = 1.0;
  static constexpr double kTargetYRatio = 0.5;
  static constexpr double kYawDeadZoneDeg = 2.0;   // 1.5 → 2.0
  static constexpr double kPitchDeadZoneDeg = 2.0; // 1.5 → 2.0
```
（②: dead zone拡大／④: `kAckTimeoutMs`削除）

---

### Before
```cpp
  void publishWakeup(bool on);
  bool wait_for_ack_ms(int timeout_ms);
  // 軸指定でPD制御を計算（yaw/pitch共通処理）
  void computeAxisDeg(Axis axis, const cv::Rect2d& box, double dt);
```
### After
```cpp
  void publishWakeup(bool on);
  // 軸指定でPD制御を計算（yaw/pitch共通処理）
  double computeAxisErrorDeg(Axis axis, const cv::Rect2d& box); // 戻り値: err_deg（副作用なし）
```
（①: `computeAxisDeg`→`computeAxisErrorDeg`に変更、戻り値を返す形に／④: `wait_for_ack_ms`宣言を削除）

---

## 4. 修正①②③④: inference.cpp

### 4-1. max_step_degのデフォルト値（②、1節の注意点を参照）
Before:
```cpp
  const double max_step_deg = declare_parameter<double>("max_step_deg", 3.0);
```
After:
```cpp
  const double max_step_deg = declare_parameter<double>(
      "max_step_deg", 1.2); // 3.0 → 1.2（dead zone未満に抑制。実効値はpx3_system_launch.py側の
                            // デフォルト(3.0)がrun.shで上書きされず優先されるため、この変更単体では
                            // 実運用速度は変わらない。詳細は本ドキュメント1節参照）
```

### 4-2. publisher QoS（③の付随対応）
Before:
```cpp
  {
    rclcpp::QoS qos(10);
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }
```
After:
```cpp
  {
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }
```

### 4-3. ACK購読ブロックの削除（④）
Before:
```cpp
  ack_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  px3_ack_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (!m->data)
          return;
        {
          std::lock_guard<std::mutex> lk(ack_mtx_);
          ack_ready_ = true;
        }
        ack_cv_.notify_one();
      },
      opts);

  {
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
```
After:
```cpp
  {
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
```
（ブロックごと削除。この直後の`px3_ready_sub_`購読はそのまま残す）

### 4-4. wait_for_ack_ms()の削除（④）
Before:
```cpp
bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms) {
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [this] { return ack_ready_; });
}

// 軸指定でPD制御を計算する。YAW/PITCHで対象軸・誤差関数・サーボ変数を切り替える。
```
After:
```cpp
// 軸指定でPD制御を計算する。YAW/PITCHで対象軸・誤差関数・サーボ変数を切り替える。
```

### 4-5. computeAxisDeg → computeAxisErrorDeg（①）
Before:
```cpp
void OnnxInferenceNode::computeAxisDeg(Axis axis, const cv::Rect2d& box, double dt) {
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);

  if (axis == Axis::YAW) {
    // 目標は画像中央X、Yは現在位置を維持（横方向のみ補正）
    const cv::Point2f p_tgt(static_cast<float>(active_width_ / 2.0), p_meas.y);
    const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
    servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad, dt);
    RCLCPP_INFO(get_logger(), "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f", yaw_rad,
                yaw_axis_.prev_err_deg, servo_x_deg_);
  } else {
    // 目標は画像高さ*kTargetYRatio、Xは現在位置を維持（縦方向のみ補正）
    const cv::Point2f p_tgt(p_meas.x, static_cast<float>(active_height_ * kTargetYRatio));
    const double pitch_rad = control::pitchErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
    servo_y_deg_ = pitch_axis_.updateFromErrorRad(pitch_rad, dt);
    RCLCPP_INFO(get_logger(), "pitch_rad=%.3f | err_deg=%.2f | servo_y_deg_=%.2f", pitch_rad,
                pitch_axis_.prev_err_deg, servo_y_deg_);
  }
}
```
After:
```cpp
double OnnxInferenceNode::computeAxisErrorDeg(Axis axis, const cv::Rect2d& box) {
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);

  if (axis == Axis::YAW) {
    const cv::Point2f p_tgt(static_cast<float>(active_width_ / 2.0), p_meas.y);
    const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
    const double err_deg = yaw_axis_.errorDeg(yaw_rad);
    RCLCPP_INFO(get_logger(), "yaw_rad=%.3f | err_deg=%.2f", yaw_rad, err_deg);
    return err_deg;
  } else {
    const cv::Point2f p_tgt(p_meas.x, static_cast<float>(active_height_ * kTargetYRatio));
    const double pitch_rad = control::pitchErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
    const double err_deg = pitch_axis_.errorDeg(pitch_rad);
    RCLCPP_INFO(get_logger(), "pitch_rad=%.3f | err_deg=%.2f", pitch_rad, err_deg);
    return err_deg;
  }
}
```

### 4-6. publishState()（③④）
Before:
```cpp
void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg) {
  {
    std::lock_guard<std::mutex> lk(ack_mtx_);
    ack_ready_ = false;
  }

  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(get_logger(), "px2: publishState X=%.2f Y=%.2f", m.x_angle, m.y_angle);
  pub_abs_->publish(m);

  if (!wait_for_ack_ms(kAckTimeoutMs))
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
}
```
After:
```cpp
void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg) {
  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(get_logger(), "px2: publishState X=%.2f Y=%.2f", m.x_angle, m.y_angle);
  pub_abs_->publish(m);
}
```

### 4-7. runPipelineLoop()内のdead zone判定（①）
Before:
```cpp
      computeAxisDeg(Axis::YAW, box, effective_dt);
      computeAxisDeg(Axis::PITCH, box, effective_dt);
      // 両軸ともdead zone内ならサーボコマンドを発行しない
      const bool yaw_in_dead = std::abs(yaw_axis_.prev_err_deg) < kYawDeadZoneDeg;
      const bool pitch_in_dead = std::abs(pitch_axis_.prev_err_deg) < kPitchDeadZoneDeg;
      if (!yaw_in_dead || !pitch_in_dead) {
        publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
      }
```
After:
```cpp
      const double yaw_err_deg = computeAxisErrorDeg(Axis::YAW, box);
      const double pitch_err_deg = computeAxisErrorDeg(Axis::PITCH, box);
      const bool yaw_in_dead = std::abs(yaw_err_deg) < kYawDeadZoneDeg;
      const bool pitch_in_dead = std::abs(pitch_err_deg) < kPitchDeadZoneDeg;

      if (!yaw_in_dead) {
        servo_x_deg_ = yaw_axis_.commit(yaw_err_deg, effective_dt);
      }
      if (!pitch_in_dead) {
        servo_y_deg_ = pitch_axis_.commit(pitch_err_deg, effective_dt);
      }
      if (!yaw_in_dead || !pitch_in_dead) {
        publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
      }
```

---

## 5. 修正④: sim-hil契約テスト / yamlの同期（Pattern-B独自ファイル）

Pattern-Bは`control_params.yaml`と`test_sim_hil_param_contract.py`をPattern-Cとは別に持っている（`source: run.sh`）。dead zone拡大とkAckTimeoutMs削除に合わせて、こちらも同期した。

### 5-1. `ci_checks/tests/test_sim_hil_param_contract.py`
Before:
```python
INFERENCE_H_MAPPING: list[tuple[str, str]] = [
    ("future_params.dead_zone_deg.yaw", "kYawDeadZoneDeg"),
    ("future_params.dead_zone_deg.pitch", "kPitchDeadZoneDeg"),
    ("future_params.ack_timeout_ms", "kAckTimeoutMs"),
]
```
After:
```python
INFERENCE_H_MAPPING: list[tuple[str, str]] = [
    ("future_params.dead_zone_deg.yaw", "kYawDeadZoneDeg"),
    ("future_params.dead_zone_deg.pitch", "kPitchDeadZoneDeg"),
]
```

### 5-2. `simulation/data/params/control_params.yaml`
Before:
```yaml
future_params:
  dead_zone_deg:
    yaw: 1.5      # kYawDeadZoneDeg
    pitch: 1.5    # kPitchDeadZoneDeg
  lost_max_frames: 30          # run.sh実運用値 (inference.hデフォルトは15)
  conf_threshold: 0.25         # YOLO confidence閾値
  ack_timeout_ms: 50           # kAckTimeoutMs
  watch_fps: 2.0               # run.sh実運用値
  active_fps: 30.0
  max_step_deg: 3.0            # レート制限、ペンデュラム抑制の実体
```
After:
```yaml
future_params:
  dead_zone_deg:
    yaw: 2.0      # kYawDeadZoneDeg
    pitch: 2.0    # kPitchDeadZoneDeg
  lost_max_frames: 30          # run.sh実運用値 (inference.hデフォルトは15)
  conf_threshold: 0.25         # YOLO confidence閾値
  watch_fps: 2.0               # run.sh実運用値
  active_fps: 30.0
  max_step_deg: 3.0            # レート制限、ペンデュラム抑制の実体（実効値。1節の通り変更していないためそのまま）
```
（`ack_timeout_ms`行を削除。`max_step_deg`は1節の方針により**据え置き**）

---

## 6. 修正⑤: パラメータcontract CI（Pattern-B独自）

Pattern-Bには`test_sim_hil_param_contract.py`とは別に、launch⇔C++の`declare_parameter`定義そのものを突き合わせる`check_px_parameter_contract.py`（`.github/workflows/px-parameter-contract.yml`から実行、`day/pattern-B`ブランチ限定）が存在する。4-1で`max_step_deg`のC++デフォルトを1.2に変更したが、`px3_system_launch.py`側は3.0のまま据え置いたため、`DEFAULT_VALUE_MISMATCH`としてこのCIが検出した。

`device_path`と同じ「意図的な相違を明示的に許可する」仕組みがすでに用意されているため、それを使って解消した。

### `.github/workflows/px-parameter-contract.yml`
Before:
```yaml
          uv run python ci_checks/check_px_parameter_contract.py \
            --repo-root . \
            --allow-embedded-route "px2:px3=serial_port,baudrate,x_center_deg,y_center_deg" \
            --allow-default-override px2.device_path \
            --report /tmp/px-parameter-contract-report.md
```
After:
```yaml
          uv run python ci_checks/check_px_parameter_contract.py \
            --repo-root . \
            --allow-embedded-route "px2:px3=serial_port,baudrate,x_center_deg,y_center_deg" \
            --allow-default-override px2.device_path \
            --allow-default-override px2.max_step_deg \
            --report /tmp/px-parameter-contract-report.md
```
（`--allow-default-override`は複数指定可（`action="append"`）。デフォルト値の一致チェックのみを免除し、ルーティング等の他チェックは引き続き有効）

---

## 7. 適用順序（実施記録）
1. axis_pd_controller.hpp（修正①）
2. inference.h（修正①②④）
3. inference.cpp（修正①②③④）— ここまででビルド確認
4. ci_checks/tests/test_sim_hil_param_contract.py、control_params.yaml（修正④、sim-hil CI確認）
5. .github/workflows/px-parameter-contract.yml（修正⑤、パラメータcontract CI確認）
6. 実機でtarget静止時のservo挙動を確認 — 結果は`px_pattern_b_point1_verification_report.md`参照
