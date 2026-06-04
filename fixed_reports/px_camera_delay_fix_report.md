# PX System — 3秒カメラ遅延修正レポート（案S-1 / 案S-2）

**対象ブランチ:** Pattern-A  
**作成日:** 2026-05-26

---

## 概要

Watch mode から Detect mode への遷移に約3秒かかっており、Humanがカメラ視野内に
いる時間（約1〜2秒）以内にDetect modeへ移行できなかった。

### 遅延の内訳

| ステップ | 推定時間 | 原因 |
|---|---|---|
| Watch modeの検知待ち | 最大 500ms | `watch_fps_ = 2.0` → フレーム間隔500ms |
| `applyCameraSettings()` 実行 | 約2〜2.5秒 | V4L2解像度変更（320×240 → 1920×1080）+ カメラ再初期化 |
| バッファフラッシュ | 数百ms | 解像度切替後の無効フレーム読み捨て |

### 解決方針

| 修正 | 方針 |
|---|---|
| **S-1** | カメラ解像度を起動時に一度だけ設定し、モード遷移中は変更しない。Watch mode のフレーム差分処理は `cv::resize()` でダウンスケールして実施 |
| **S-2** | `watch_fps_` を `2.0` → `10.0` に変更し、モーション検知の最大遅延を 500ms → 100ms に短縮 |

---

## 変更ファイル一覧

| ファイル | 変更の種類 |
|---|---|
| `inference.h` | 変数のデフォルト値変更・変数削除・関数宣言削除 |
| `inference.cpp` | 関数呼び出し変更・変数削除・関数実装削除 |
| `px3_system_launch.py` | パラメータデフォルト値変更 |

---

## inference.h

### 変更1：`watch_fps_` デフォルト値変更（S-2）

**行番号:** 79

```cpp
// Before
double watch_fps_ = 2.0;

// After
double watch_fps_ = 10.0;
```

---

### 変更2：`active_fps_` メンバ変数を削除（S-1）

**行番号:** 83（削除前）

```cpp
// Before（83行目に存在していた）
double active_fps_ = 30.0;

// After
// 削除。inference.cpp コンストラクタ内のローカル変数 active_fps に格下げ
```

---

### 変更3：`applyCameraSettings()` 関数宣言を削除（S-1）

**行番号:** 155付近（削除前、helpers セクション内）

```cpp
// Before（helpers セクションに存在していた）
bool applyCameraSettings(int width, int height, double fps);

// After
// 削除。コンストラクタで vision::capture::applyCameraSettingsToCap() を直接呼ぶ形にインライン化
```

---

## inference.cpp

### 変更4：`watch_fps_` パラメータ宣言のデフォルト値変更（S-2）

**行番号:** 26

```cpp
// Before
watch_fps_ = declare_parameter<double>("watch_fps", 2.0);

// After
watch_fps_ = declare_parameter<double>("watch_fps", 10.0);
```

---

### 変更5：`active_fps_` をメンバ変数からローカル変数に変更（S-1）

**行番号:** 30

```cpp
// Before
active_fps_ = declare_parameter<double>("active_fps", 30.0);

// After
const double active_fps = declare_parameter<double>("active_fps", 30.0);
```

**理由:** `active_fps_` はコンストラクタ内でカメラ初期化に一度だけ使用する値であり、
メンバ変数として保持する必要がなくなったため。

---

### 変更6：コンストラクタのカメラ初期化をactive解像度固定に変更（S-1）

**行番号:** 108〜110（変更後の状態）

```cpp
// Before（コンストラクタ内カメラ初期化部分）
// カメラをWatch解像度（低解像度）で初期化していた
applyCameraSettings(watch_width_, watch_height_, watch_fps_);

// After（108〜110行目）
// NOTE: MJPEG FOURCC (CAP_PROP_FOURCC) was tested to raise fps from 5 to 30,
// but caused misdetections and bbox instability due to CPU inference latency
// (frame queue build-up at 30fps). Excluded from production.
// Re-evaluate after Jetson + TensorRT migration. (2026-05-26)
vision::capture::applyCameraSettingsToCap(cap_, get_logger(), active_width_, active_height_, active_fps);
```

**ポイント:** 起動時に一度だけ active 解像度（1920×1080 @30fps）で初期化する。
以降モード遷移中はカメラ設定を変更しない。

---

### 変更7：`enterWatchMode()` からカメラ設定変更を削除（S-1）

**行番号:** 195〜203（変更後の状態）

```cpp
// Before
void OnnxInferenceNode::enterWatchMode() {
  mode_ = Mode::WATCH;
  no_det_frames_ = 0;
  motion_streak_ = 0;
  prev_watch_gray_.release();
  applyCameraSettings(watch_width_, watch_height_, watch_fps_);  // ← この行を削除
  publishWakeup(false);
  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}

// After（195〜203行目）
void OnnxInferenceNode::enterWatchMode() {
  mode_ = Mode::WATCH;
  no_det_frames_ = 0;
  motion_streak_ = 0;
  prev_watch_gray_.release();
  // applyCameraSettings() 呼び出しなし
  publishWakeup(false);
  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}
```

---

### 変更8：`enterDetectTrackMode()` からカメラ設定変更を削除（S-1）

**行番号:** 205〜214（変更後の状態）

```cpp
// Before
void OnnxInferenceNode::enterDetectTrackMode() {
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);
  applyCameraSettings(active_width_, active_height_, active_fps_);  // ← この行を削除（遅延3秒の主因）
  publishWakeup(true);
  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

// After（205〜214行目）
void OnnxInferenceNode::enterDetectTrackMode() {
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  first_detect_frame_ = true;
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);
  // applyCameraSettings() 呼び出しなし
  publishWakeup(true);
  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}
```

**ここが主因。** `applyCameraSettings()` によるV4L2解像度変更が約2〜2.5秒かかっており、
これを削除することで遷移時間がほぼゼロになる。

---

### 変更9：`applyCameraSettings()` 関数実装を削除（S-1）

**行番号:** 265付近（削除前に存在していた実装）

```cpp
// Before（265行目付近に存在していた）
bool OnnxInferenceNode::applyCameraSettings(int width, int height, double fps) {
  return vision::capture::applyCameraSettingsToCap(cap_, get_logger(), width, height, fps);
}

// After
// 削除。1行のラッパー関数であり、呼び出し元が1箇所（コンストラクタ）のみになったため
// コンストラクタで直接 vision::capture::applyCameraSettingsToCap() を呼ぶ形にインライン化
```

---

### 変更10：Watch mode フレームレートスロットリングの動作確認（S-2）

**行番号:** 319〜324（変更なし・動作確認）

```cpp
// この処理は変更なし。watch_fps_ の値変更（2.0 → 10.0）により自動的に
// sleep 時間が 500ms → 100ms に短縮される
const double fps = (watch_fps_ > 0.0 ? watch_fps_ : 2.0);
const auto period = std::chrono::duration<double>(1.0 / fps);
const auto dt = std::chrono::steady_clock::now() - t0;
if (dt < period)
  std::this_thread::sleep_for(period - dt);
```

**補足:** カメラは常時 active_fps（30fps）で動作し続け、Watch mode 中は
`watch_fps_` レートでスロットリングする。`detectMotionByFrameDiff()` 内の
`cv::resize()` により取得した高解像度フレームを差分処理用に自動ダウンスケールする。

---

## px3_system_launch.py

### 変更11：`watch_fps` デフォルト値変更（S-2）

**行番号:** 21

```python
# Before
arg_watch_f = DeclareLaunchArgument("watch_fps", default_value="2.0")

# After
arg_watch_f = DeclareLaunchArgument("watch_fps", default_value="10.0")
```

---

## 変更サマリー

### 削除した関数

| 関数名 | ファイル | 理由 |
|---|---|---|
| `applyCameraSettings(int width, int height, double fps)` | inference.h（宣言）/ inference.cpp（実装） | モード遷移中のカメラ解像度切替が不要になったため。呼び出し元がコンストラクタの1箇所のみになり、インライン化 |

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `active_fps_` | `double` | inference.h | コンストラクタ内で1回しか参照されなくなったため、ローカル変数 `active_fps` に格下げ |

### 変更した変数

| 変数名 | ファイル | 行 | 変更前 | 変更後 |
|---|---|---|---|---|
| `watch_fps_`（デフォルト値） | inference.h | 79 | `2.0` | `10.0` |
| `watch_fps_`（declare_parameter） | inference.cpp | 26 | `2.0` | `10.0` |
| `active_fps_` | inference.cpp | 30 | `active_fps_ = declare_parameter<double>(...)` | `const double active_fps = declare_parameter<double>(...)` |
| `watch_fps`（launch） | px3_system_launch.py | 21 | `"2.0"` | `"10.0"` |

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `OnnxInferenceNode()`（コンストラクタ） | inference.cpp | `applyCameraSettings(watch_...)` → `vision::capture::applyCameraSettingsToCap(active_...)` にインライン化 |
| `enterWatchMode()` | inference.cpp | `applyCameraSettings(watch_width_, watch_height_, watch_fps_)` 呼び出しを削除 |
| `enterDetectTrackMode()` | inference.cpp | `applyCameraSettings(active_width_, active_height_, active_fps_)` 呼び出しを削除（遅延3秒の主因） |

---

## 修正後の期待される効果

| 項目 | 修正前 | 修正後 |
|---|---|---|
| WATCH→DETECT 遷移時間 | 約3秒 | ほぼ0秒（フラグ切替のみ） |
| カメラ解像度切替コスト | 約2〜2.5秒 | なし（起動時1回のみ） |
| Watch mode 最大検知遅延 | 500ms（2fps） | 100ms（10fps） |
| 合計レイテンシ改善 | — | 約3秒 → 100ms 以下 |
