# PX System — 修正内容まとめレポート

**プロジェクト:** PX System — Pattern-B-test1  
**作成日:** 2026-06-06  
**次のマイルストーン:** Phase 2 GPU推論（TensorRT）

---

## 修正カテゴリ一覧

| # | 修正カテゴリ | 対象ファイル |
|---|---|---|
| 1 | 案S-1 + 案S-2：カメラ遅延（3秒問題）への対処 | inference.cpp / inference.h / px3_system_launch.py |
| 2 | Detection mode ログ・可視化の追加 | inference.cpp |
| 3 | コメント・コード整理（Refactoring） | inference.h / inference.cpp / px3_servo_node.h / px3_servo_node.cpp / watch_node.h / watch_node.cpp |

---

## 1. 案S-1 + 案S-2：カメラ遅延（3秒問題）への対処

### 修正する理由

Watch mode から Detect mode への遷移に約3秒かかっており、テスト環境でHumanがカメラに映ってから消えるまでの1〜2秒以内に Detect mode へ移行できず、人物を追跡できなかった。

### 背景にある原因

遅延の主因はカメラ解像度の切替（320×240 → 1920×1080）による V4L2 の再初期化コスト（約2〜2.5秒）。また Watch mode の fps が 2.0fps であり、PIR 検知後の遷移最大遅延が 500ms あったことも複合的に影響していた。

### どのような修正を行ったか

| 修正 | 変更前 | 変更後 |
|---|---|---|
| S-1: カメラ解像度を常時固定 | `enterWatchMode()` 時に `applyCameraSettings(320×240)`、`enterDetectTrackMode()` 時に `applyCameraSettings(1920×1080)` を呼び出し | 起動時に一度だけ `applyCameraSettingsToCap()` を呼び出す（active 解像度で固定）。モード遷移時の解像度切替なし |
| S-2: watch_fps を 2.0 → 10.0 に変更 | `watch_fps_ = 2.0`（最大遷移遅延 500ms） | `watch_fps_ = 10.0`（最大遷移遅延 100ms） |

### 削除した関数

| 関数名 | ファイル | 理由 |
|---|---|---|
| `applyCameraSettings(int w, int h, double fps)` | inference.h（宣言）/ inference.cpp（実装） | カメラ解像度切替が不要になったため。コンストラクタで `vision::capture::applyCameraSettingsToCap()` を直接呼ぶ形にインライン化 |

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `active_fps_` | `double` | inference.h | コンストラクタ内でのみ使用。メンバ変数からローカル変数 `const double active_fps_` に格下げ |

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `enterWatchMode()` | inference.cpp | `applyCameraSettings()` 呼び出しを削除 |
| `enterDetectTrackMode()` | inference.cpp | `applyCameraSettings()` 呼び出しを削除 |
| `OnnxInferenceNode()`（コンストラクタ） | inference.cpp | `applyCameraSettings(watch_...)` → `vision::capture::applyCameraSettingsToCap(cap_, get_logger(), active_width_, active_height_, active_fps_)` にインライン化 |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `watch_fps_`（デフォルト値） | inference.cpp / px3_system_launch.py | `2.0` | `10.0` |
| `active_fps_` | inference.cpp | `double active_fps_ = 30.0;`（メンバ変数） | `const double active_fps_ = declare_parameter<double>("active_fps", 30.0);`（ローカル変数） |

### その他の変更内容

Pattern-B では WATCH mode でのフレーム差分処理がなく、PIR wakeup のみで遷移するため、カメラを常時 active 解像度（1920×1080）・active_fps（30fps）で動作させることに問題はない。WATCHループ内のスロットリング（`watch_fps_` による sleep）は引き続き有効。

### 修正後に期待される効果

| 項目 | 修正前 | 修正後 |
|---|---|---|
| WATCH→DETECT 遷移時間 | 約3秒 | ほぼ0秒（フラグ切替のみ） |
| PIR 検知後の最大遷移遅延 | 500ms（2fps） | 100ms（10fps） |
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
| `saveFrameIfNeeded()` — `cv::imwrite()` の直後 | `RCLCPP_INFO` でファイルパスをログ出力 |
| `runPipelineLoop()` — `publishState()` 呼び出しの直後 | `bbox_center`・`img_center`・`dist` を計算し `RCLCPP_INFO` でログ出力 |

### 削除した関数 / 削除した変数

なし。既存の関数・変数は変更なし。

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `saveFrameIfNeeded()` | inference.cpp | `imwrite()` 直後に保存パスをログ出力する `RCLCPP_INFO` を追加（※関数名はリファクタリングにより変更済み） |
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

Pattern-A → Pattern-B 移行時の履歴コメント（`[追加]` / `[変更]` マーカー、Before/After 説明、`pir_watch_node.cpp との違い` 等）がコード内に残っており、現状の動作と乖離していた。また不要・未使用の変数や型の不一致が残留していた。

### 背景にある原因

設計の段階的変更に伴いコメントが蓄積・陳腐化した。リファクタリングの機会がなく、コードの可読性が低下していた。

### どのような修正を行ったか

| ファイル | 修正内容 |
|---|---|
| inference.h | ファイルヘッダーを現状説明2行に置換。frame diff 削除コメントブロック削除。`[削除] detectMotionByFrameDiff` コメント削除。`watch_*` / `active_*` 変数に役割コメント追記。`saveThirdsOverlayIfNeeded()` → `saveFrameIfNeeded()` にリネーム |
| inference.cpp | ファイルヘッダーを現状説明2行に置換。frame diff パラメータコメントブロック削除。`[削除] detectMotionByFrameDiff` コメントブロック削除。各関数コメントを機能説明に整理。`runPipelineLoop` ヘッダー Before/After 比較ブロック削除。`main` コメントの `px_pir_cpp` → `px3` 訂正。`saveThirdsOverlayIfNeeded()` → `saveFrameIfNeeded()` にリネーム、呼び出し引数 `"detect_thirds_"` → `"detect_"` に変更 |
| px3_servo_node.h | ファイルヘッダーを現状説明2行に置換。全 `[追加]` / `[変更]` / `Pattern-A と同じ` インラインマーカー削除。クラスコメントを現状説明に置換。`y_center_deg_` 初期値を `60.0` → `90.0` に修正 |
| px3_servo_node.cpp | ファイルヘッダーを1行に置換。各関数ヘッダーの履歴コメント全削除。`x_plus_min/max` を `const uint16_t x_pulse_min/max` に改名・型明示 |
| watch_node.h | ファイルヘッダーから `Pattern-B 新規追加` / 設計方針ブロックを削除し現状説明に置換。`last_wakeup_t_{}` に初回デバウンスpass の意図コメントを追加 |
| watch_node.cpp | ファイルヘッダーから `Pattern-B 新規追加` / `pir_watch_node.cpp との違い` 比較ブロックを削除。`using namespace std::chrono_literals;` 削除（未使用）。各関数ヘッダーブロックコメントを1行の機能説明に圧縮。`on_pir_state` 内の重複インラインコメント削除。3段ガードを明示 |

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `preproc_enable_` | `bool` | inference.h / inference.cpp | `declare_parameter` で代入されるのみ、参照箇所が存在しなかった |

### 変更した関数

| 関数名 | ファイル | 変更内容 |
|---|---|---|
| `saveThirdsOverlayIfNeeded()` | inference.h / inference.cpp | `saveFrameIfNeeded()` にリネーム（thirds_target 削除後の命名整合） |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `x_plus_min` / `x_plus_max` / `y_plus_min` / `y_plus_max` | px3_servo_node.cpp | `const double x_plus_min = 544;` | `const uint16_t x_pulse_min = 544;`（命名・型ともに整理） |
| `y_center_deg_`（メンバ初期値） | px3_servo_node.h | `60.0` | `90.0`（constructor での上書き値と統一） |
| `elapsed_ms` の型 | watch_node.cpp | `auto`（暗黙 `long long`） | `int64_t`（明示） |

### 修正後に期待される効果

| 項目 | 効果 |
|---|---|
| コードの可読性 | 現状の動作に対応したコメントになり、誤解が生じにくくなる |
| デッドコードの除去 | 不要な変数・無駄な代入が消え、静的解析の警告が減少 |
| 型安全性 | `uint16_t` 明示・`int64_t` 明示・`PRId64` により環境依存の警告を排除 |
| 保守性 | 履歴コメントが消え、将来の修正時にコンテキストの混乱がなくなる |
