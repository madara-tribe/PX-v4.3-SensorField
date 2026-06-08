# PX System — 修正内容まとめレポート

**プロジェクト:** PX System — Pattern-A  
**作成日:** 2026-05-26  
**次のマイルストーン:** Phase 2 GPU推論（TensorRT）

---

## 修正カテゴリ一覧

| # | 修正カテゴリ | 対象ファイル |
|---|---|---|
| 1 | 案S-1 + 案S-2：カメラ遅延（3秒問題）への対処 | inference.cpp / inference.h / px3_system_launch.py |
| 2 | Detection mode ログ・可視化の追加 | inference.cpp |
| 3 | コメント・コード整理（Refactoring） | inference.h / inference.cpp / px3_servo_node.h / px3_servo_node.cpp |
| 4 | 振り子現象（Pendulum）への修正 | inference.h / inference.cpp / px3_servo_node.h / px3_servo_node.cpp / axis_pd_controller.hpp / px3_system_launch.py |

---

## 1. 案S-1 + 案S-2：カメラ遅延（3秒問題）への対処

### 修正する理由

Watch mode から Detect mode への遷移に約3秒かかっており、テスト環境でHumanがカメラに映ってから消えるまでの1〜2秒以内に Detect mode へ移行できず、人物を追跡できなかった。

### 背景にある原因

遅延の主因はカメラ解像度の切替（320×240 → 1920×1080）による V4L2 の再初期化コスト（約2〜2.5秒）。また Watch mode の fps が 2.0fps であり、モーション検知の最大遅延が500ms あったことも複合的に影響していた。

### どのような修正を行ったか

| 修正 | 変更前 | 変更後 |
|---|---|---|
| S-1: カメラ解像度を常時固定 | WATCHモードに入るとき `applyCameraSettings(320×240)` を呼び出し。DETECTモードに入るとき `applyCameraSettings(1920×1080)` を呼び出し | 起動時に一度だけ `applyCameraSettingsToCap()` を呼び出す（active解像度で固定）。WATCHモードのフレーム差分処理は `cv::resize()` でダウンスケールして実施 |
| S-2: watch_fps を 2.0 → 10.0 に変更 | `watch_fps_ = 2.0`（最大検知遅延 500ms） | `watch_fps_ = 10.0`（最大検知遅延 100ms） |

### 削除した関数

| 関数名 | ファイル | 理由 |
|---|---|---|
| `applyCameraSettings(int w, int h, double fps)` | inference.h（宣言）/ inference.cpp（実装） | カメラ解像度切替が不要になったため。コンストラクタで `vision::capture::applyCameraSettingsToCap()` を直接呼ぶ形にインライン化 |

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `active_fps_` | `double` | inference.h | コンストラクタ内でのみ使用。メンバ変数からローカル変数 `active_fps` に格下げ |

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `enterWatchMode()` | inference.cpp | `applyCameraSettings()` 呼び出しを削除 |
| `enterDetectTrackMode()` | inference.cpp | `applyCameraSettings()` 呼び出しを削除 |
| `OnnxInferenceNode()`（コンストラクタ） | inference.cpp | `applyCameraSettings(watch_...)` → `vision::capture::applyCameraSettingsToCap(cap_, get_logger(), active_width_, active_height_, active_fps)` にインライン化 |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `watch_fps_`（デフォルト値） | inference.cpp / px3_system_launch.py | `2.0` | `10.0` |
| `active_fps_` | inference.cpp | `double active_fps_ = 30.0;`（メンバ変数） | `const double active_fps = declare_parameter<double>("active_fps", 30.0);`（ローカル変数） |

### その他の変更内容

カメラが常時 active_fps（30fps）で動作し続けるようになったため、WATCHループ内のスロットリング処理（`watch_fps_` による sleep）は引き続き有効。既存の `detectMotionByFrameDiff()` 内の resize 処理がそのまま機能するため変更不要。

### 修正後に期待される効果

| 項目 | 修正前 | 修正後 |
|---|---|---|
| WATCH→DETECT 遷移時間 | 約3秒 | ほぼ0秒（フラグ切替のみ） |
| モーション検知の最大遅延 | 500ms（2fps） | 100ms（10fps） |
| カメラ解像度切替コスト | 約2〜2.5秒 | なし（起動時1回のみ） |

---

## 2. Detection mode ログ・可視化の追加

### 修正する理由

Detection mode 実行中の動作を検証・デバッグするために、保存画像のファイル名と bbox 中心・画像中心間の距離をログに出力したかった。

### 背景にある原因

既存コードには保存時のログがなく、どの画像が保存されたか確認する手段がなかった。また bbox と画像中心のズレ量が数値として見えなかったため、サーボの追尾精度を定量的に評価できなかった。

### どのような修正を行ったか

| 追加場所 | 追加内容 |
|---|---|
| `saveThirdsOverlayIfNeeded()` — `cv::imwrite()` の直後 | `RCLCPP_INFO` でファイルパスをログ出力 |
| `runPipelineLoop()` — `publishState()` 呼び出しの直後 | `bbox_center`・`img_center`・`dist` を計算し `RCLCPP_INFO` でログ出力 |

### 削除した関数 / 削除した変数

なし。既存の関数・変数は変更なし。

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `saveThirdsOverlayIfNeeded()` | inference.cpp | `imwrite()` 直後に保存パスをログ出力する `RCLCPP_INFO` を追加 |
| `runPipelineLoop()` | inference.cpp | `bbox_center` / `img_center` / `dist` の計算とログ出力を追加 |

### 変更した変数

追加したローカル変数: `bbox_center`（`cv::Point2f`）、`img_center`（`cv::Point2f`）、`dist`（`float`）。いずれも `runPipelineLoop()` のスコープ内のみ。

### 修正後に期待される効果

| 項目 | 効果 |
|---|---|
| 保存画像の追跡 | どのフレームが保存されたかをログから即座に確認可能 |
| 追尾精度の定量評価 | dist（px）の時系列をログから読み取り、収束具合を数値で評価可能 |
| デバッグ効率 | 画像ファイルとログが対応するため、問題フレームの特定が容易 |

---

## 3. コメント・コード整理（Refactoring）

### 修正する理由

Pattern-A → Pattern-B 移行時の履歴コメント（`[追加]` マーカー、Before/After 説明）がコード内に残っており、現状の動作と乖離していた。また不要・未使用の変数が残留していた。

### 背景にある原因

設計の段階的変更に伴いコメントが蓄積・陳腐化した。リファクタリングの機会がなく、コードの可読性が低下していた。

### どのような修正を行ったか

| ファイル | 修正内容 |
|---|---|
| inference.h | 3つのサブスクリプションコールバックのコメントを「呼ばれるタイミング」等の詳細説明から1行の機能説明に整理。`watch_*` / `active_*` 変数に現状の役割を示すコメントを追加 |
| inference.cpp | コンストラクタ内の `[変更]` タグ付きコメントブロックを削除し購読目的を示す1行コメントに置き換え。各コールバック先頭の履歴説明コメントを機能説明コメントに置き換え |
| px3_servo_node.h | ファイル冒頭の「変更点 (Pattern-A → Pattern-B)」ブロックを削除しクラスの現状を説明するコメントに置き換え。全 `[追加]` / `[変更]` インラインマーカーを削除 |
| px3_servo_node.cpp | `x_plus_min/max` を `const uint16_t x_pulse_min/max` に改名・型明示。Arduinoリセット待ち・`transient_local` の意図コメントを追加 |

### 削除した関数

なし。

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `preproc_enable_` | `bool` | inference.h / inference.cpp | `declare_parameter` で代入されるのみ、参照箇所が存在しなかった |
| `target_x` | `double` | inference.h | `computeYawDeg()` 内でのみ使用。メンバ変数である必要がないためローカル変数化 |
| `target_y` | `double` | inference.h | `computePitchDeg()` 内の `target_y_local` が実際に使われており、`target_y` への代入は無駄なコードだったため削除 |

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `stop_drain_thread()` | px3_servo_node.cpp | `stop_read_loop()` に改名（Pattern-B 対応でスレッドの役割が変わったため） |
| `shutdown()` | px3_servo_node.cpp | `stop_drain_thread()` 呼び出しを `stop_read_loop()` に更新 |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `x_plus_min` / `x_plus_max` / `y_plus_min` / `y_plus_max` | px3_servo_node.cpp | `double x_plus_min = 544;` | `const uint16_t x_pulse_min = 544;`（命名・型ともに整理） |

### 修正後に期待される効果

| 項目 | 効果 |
|---|---|
| コードの可読性 | 現状の動作に対応したコメントになり、誤解が生じにくくなる |
| デッドコードの除去 | 不要な変数・無駄な代入が消え、静的解析の警告が減少 |
| 保守性 | 将来のPattern-B移行や他の修正時にコンテキストの混乱がなくなる |

---

## 4. 振り子現象（Pendulum）への修正

### 修正する理由

静止したターゲット（人間）に対してサーボが左右に振り子運動を繰り返し、目標位置に収束しない現象が発生していた。理想的にはターゲットが静止している場合、サーボもその位置で静止するべきである。

### 背景にある原因

複数の原因が複合して発生していた。

| # | 原因 | 場所 |
|---|---|---|
| 1 | `MAX_STEP=5°` によりPDコントローラーが長期飽和し Kd 項が機能しなかった | inference.h |
| 2 | PD更新にdtを考慮しておらず、実効制動力がループレートに依存していた | axis_pd_controller.hpp |
| 3 | DETECT遷移直後の `reset(0)` により初回フレームで不正な大きな微分スパイクが発生した | inference.cpp |
| 4 | ACKがサーボの物理的到達ではなくコマンド送信完了のみを示していた | px3_servo_node.cpp |
| 5 | Dead zone がなく、微小誤差でも常にサーボコマンドが発行され続けた | inference.cpp |
| 6 | カメラが5fps（264ms/frame）で動作しており、フィードバック遅延が全修正の障害になっていた | cap_.open() |

### どのような修正を行ったか（MA〜MF）

| 修正 | 対象ファイル | 変更内容 |
|---|---|---|
| **MA** PD ゲインキャリブレーション | inference.h / inference.cpp / px3_system_launch.py | `MAX_STEP`: 5.0 → 3.0°。`kp_yaw` / `kp_pitch`: 0.6 → 0.3。`kd_yaw` / `kd_pitch`: 0.6 → 0.2。これら5つを `declare_parameter` でROSパラメータとして外部設定可能に変更 |
| **MB** dt 正規化 | axis_pd_controller.hpp / inference.cpp | `updateFromErrorRad()` シグネチャに `double dt = 1.0` を追加。Kd 項を `Kd * d_err / dt` に変更（`dt==0.0` の場合は Kd 項をスキップ）。`runPipelineLoop()` に `t_prev` を追加し実測 dt を計測して渡す |
| **MC** 初回微分スキップ | inference.h / inference.cpp | `first_detect_frame_` フラグ（bool）を追加。`enterDetectTrackMode()` で `first_detect_frame_ = true` にセット。初回フレームは `effective_dt = 0.0` を渡し Kd 項をスキップ |
| **MD** ACKタイムアウト・到達待ち | inference.h / px3_servo_node.h / px3_servo_node.cpp | `kAckTimeoutMs`: 10ms → 50ms。`px3_servo_node.h` に `SERVO_ARRIVAL_WAIT_MS = 30` 定数を追加。`on_angle()` の `servo_write` 後に `sleep_for(SERVO_ARRIVAL_WAIT_MS)` を追加 |
| **ME** Dead zone 追加 | inference.h / inference.cpp | `kYawDeadZoneDeg = 1.5°` / `kPitchDeadZoneDeg = 1.5°` を追加。`runPipelineLoop()` で両軸ともdead zone 内の場合は `publishState()` をスキップ |
| **MF** MJPEG FOURCC（除外） | inference.cpp | `cap_.set(CAP_PROP_FOURCC, MJPEG)` を追加してテスト。5fps→30fps に改善したが誤検出・bbox跳躍が増加して悪化。コードには含めず NOTE コメントとして理由を記録 |

### 削除した関数

なし。

### 削除した変数

なし。ただし MA の ROSパラメータ化に伴い、inference.h の `const double MAX_STEP = 5.0` を `double MAX_STEP = 3.0` に変更（`const` 除去・値変更）。メンバ変数としては残存。

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `updateFromErrorRad(err_rad)` | axis_pd_controller.hpp | シグネチャに `dt` 追加。Kd 項を `dt` 正規化。`dt==0` でスキップ |
| `computeYawDeg(box)` | inference.h / inference.cpp | シグネチャ変更: `computeYawDeg(box, dt)`。`updateFromErrorRad` に `dt` を渡す |
| `computePitchDeg(box)` | inference.h / inference.cpp | シグネチャ変更: `computePitchDeg(box, dt)`。`updateFromErrorRad` に `dt` を渡す |
| `enterDetectTrackMode()` | inference.cpp | `first_detect_frame_ = true` を追加 |
| `runPipelineLoop()` | inference.cpp | `t_prev` 追加、`dt` 計測、`effective_dt` 計算（初回は `0.0`）、dead zone チェック（両軸が zone 内なら `publishState` スキップ） |
| `on_angle()` | px3_servo_node.cpp | `servo_write` 後に `sleep_for(SERVO_ARRIVAL_WAIT_MS)` を追加 |
| `OnnxInferenceNode()`（コンストラクタ） | inference.cpp | MA の5パラメータを `declare_parameter` で宣言し、axis controller 設定前に読み込む形に変更 |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `MAX_STEP` | inference.h | `const double 5.0` | `double 3.0`（`const` 除去・ROSパラメータ化） |
| `kp_yaw_` | inference.h | `double 0.6` | `double 0.3`（ROSパラメータ化） |
| `kd_yaw_` | inference.h | `double 0.6` | `double 0.2`（ROSパラメータ化） |
| `kp_pitch_` | inference.h | `double 0.6` | `double 0.3`（ROSパラメータ化） |
| `kd_pitch_` | inference.h | `double 0.6` | `double 0.2`（ROSパラメータ化） |
| `kAckTimeoutMs` | inference.h | `int 10` | `int 50` |

### その他の変更内容

| 対象 | 内容 |
|---|---|
| inference.h（追加変数） | `first_detect_frame_`（bool）、`kYawDeadZoneDeg`（double 1.5）、`kPitchDeadZoneDeg`（double 1.5）を追加 |
| px3_servo_node.h（追加定数） | `SERVO_ARRIVAL_WAIT_MS = 30` を追加。`kAckTimeoutMs`（50ms）= `SERVO_ARRIVAL_WAIT_MS`（30ms）+ ROS通信マージン（20ms）の関係をコメントで明示 |
| px3_system_launch.py（追加パラメータ） | `max_step_deg` / `kp_yaw` / `kd_yaw` / `kp_pitch` / `kd_pitch` の `DeclareLaunchArgument`、`ParameterValue`、`LaunchDescription` リストへの追加 |
| inference.cpp（MF除外コメント） | `cap_.set(CAP_PROP_FOURCC)` を削除し、テスト結果・除外理由・再評価タイミングを NOTE コメントとして記録 |

### 修正後に期待される効果

| 修正 | 期待される効果 |
|---|---|
| MA（ゲイン調整） | サーボの1ステップ移動量が小さくなり、行き過ぎを抑制 |
| MB（dt 正規化） | 実際のループレートに応じた正確な微分制動が得られる |
| MC（初回スキップ） | DETECT遷移直後の不正なサーボキック（初回スパイク）を排除 |
| MD（到達待ち） | サーボが物理的に目標角度に到達してから次のフレームを処理 |
| ME（Dead zone） | 目標付近での微小振動を抑制し、収束後の停止を安定化 |
| **総合効果** | **静止したターゲットに対してサーボが収束・保持できるようになった。Best構成: Calibrated MA + MB + MC + MD + ME** |
