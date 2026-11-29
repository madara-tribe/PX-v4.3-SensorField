# PX System — 修正内容まとめレポート（統合版）

**作成日**: 2026-06-06  
**対象ブランチ**: Pattern-B-test1

> **統合に関する注記**: 本レポートは `px_modifications_report_pattern_b.md`（正本）、`pattern_b_modifications.md`（内容重複のため吸収）、`thirds_target_removal_report_v2.docx`（thirds_target削除の詳細を全文統合）の3点を1つに統合したものである。

---

## 修正カテゴリ一覧

| # | 修正カテゴリ | 対象ファイル |
|---|---|---|
| 1 | 案S-1 + 案S-2：カメラ遅延（3秒問題）への対処 | inference.cpp / inference.h / px3_system_launch.py |
| 2 | Detection mode ログ・可視化の追加 | inference.cpp |
| 3 | vision/thirds_target.hpp 完全削除 | inference.h / inference.cpp |
| 4 | コメント・コード整理（Refactoring） | inference.h / inference.cpp / px3_servo_node.h / px3_servo_node.cpp |
| 5 | watch_node Refactoring | watch_node.h / watch_node.cpp |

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
| `saveFrameIfNeeded()` | inference.cpp | `imwrite()` 直後に保存パスをログ出力する `RCLCPP_INFO` を追加（※関数名はセクション3のリネームにより変更済み） |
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

## 3. vision/thirds_target.hpp 完全削除

### 3.1 目的・削除対象

`thirds_target.hpp` は画面を三分割し、追跡目標を左/中央/右に寄せるオフセット計算を提供するヘッダー。Pattern-B では常にbboxセンターを目標点とするため、thirds_target に依存するすべての箇所を削除する。

**削除対象ファイル**: `px2/src/inference.h`、`px2/src/inference.cpp`

**削除対象シンボル**:
- `#include "vision/thirds_target.hpp"`
- `vision::thirds::ThirdsTarget`（型）
- `vision::thirds::parseThirdsTarget()`（パラメータ初期化）
- `vision::thirds::thirdsX()`（X目標座標計算）
- `vision::thirds::drawThirdsOverlayXY()`（デバッグ描画）
- メンバ変数: `thirds_target_` / `target_x` / `target_y`
- メソッド宣言・実装: `saveThirdsOverlayIfNeeded()`（thirds依存部分）

### 3.2 削除箇所一覧

| ファイル | 削除シンボル | 行番号 | 操作 |
|---|---|---|---|
| inference.h | `#include "vision/thirds_target.hpp"` | 49 | 行削除 |
| inference.h | `vision::thirds::ThirdsTarget thirds_target_` | 134 | 行削除 |
| inference.h | `double target_x` | 136 | 行削除 |
| inference.h | `double target_y` | 137 | 行削除 |
| inference.h | `saveThirdsOverlayIfNeeded()` 宣言 | 165–166 | **削除→saveFrameIfNeeded()に変更** |
| inference.cpp | `vision::thirds::parseThirdsTarget(...)` | 65–66 | 2行削除 |
| inference.cpp | `vision::thirds::thirdsX(...)` | 214 | 行削除 |
| inference.cpp | `const cv::Point2f p_tgt((float)target_x, …)` | 215 | **置換 →センター追従** |
| inference.cpp | `target_y = target_y_local` | 227 | 行削除 |
| inference.cpp | `saveThirdsOverlayIfNeeded()` 実装全体 | 253–270 | **18行削除→OpenCV描画に置換** |
| inference.cpp | `saveThirdsOverlayIfNeeded(…"detect_thirds_")` | 346 | **saveFrameIfNeeded(…"detect_")に変更** |

> `saveThirdsOverlayIfNeeded()` は関数本体が OpenCV 描画に置換済みのうえ、関数名・呼び出し引数も `saveFrameIfNeeded()` / `"detect_"` にリネーム済み。thirds_target.hpp への依存はゼロ。

### 3.3 主要変更 Before / After

#### inference.h — #include 削除（行49）

| Before | `#include "vision/thirds_target.hpp"   // ← 削除` |
|---|---|
| After | （行ごと削除） |

#### inference.h — メンバ変数削除（行134 / 136 / 137）

| Before | `vision::thirds::ThirdsTarget thirds_target_ = vision::thirds::ThirdsTarget::CENTER;`<br>`double target_x = -1.0;`<br>`double target_y = -1.0;` |
|---|---|
| After | （3行ともに削除） |

#### inference.cpp — パラメータ宣言削除（行65–66）

| Before | `thirds_target_ = vision::thirds::parseThirdsTarget(declare_parameter<std::string>("thirds_target", "center"));` |
|---|---|
| After | （2行削除 — "thirds_target" パラメータごと廃止） |

#### inference.cpp — computeYawDeg() の目標点計算

thirds依存の `thirdsX()` を削除し、`target_x` を画面中央 (`active_width_ / 2.0`) に固定するローカル変数に変更。メンバ変数 `target_x` / `thirds_target_` は削除済み。

| Before | ```cpp\nvoid OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box) {\n  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);\n  target_x = vision::thirds::thirdsX(active_width_, thirds_target_, p_meas.x);\n  const cv::Point2f p_tgt((float)target_x, p_meas.y);\n  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);\n  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);\n  ...\n}\n``` |
|---|---|
| After | ```cpp\nvoid OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box) {\n  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);\n  const double target_x = active_width_ / 2.0;         // 画面中央に固定\n  const cv::Point2f p_tgt((float)target_x, p_meas.y);  // thirdsX()を廃止\n  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);\n  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);\n  ...\n}\n``` |

#### inference.cpp — saveThirdsOverlayIfNeeded() 実装置換（行253–270, 旧実装）

| Before | ```cpp\ncv::Mat vis = frame.clone();\nvision::thirds::drawThirdsOverlayXY(\n    vis, (target_x >= 0 ? … : -1),\n    (target_y >= 0 ? … : -1), …);\ncv::rectangle(vis, roi_img, {0,255,0}, 2);\ncv::imwrite(out.string(), vis);\n``` |
|---|---|
| After | ```cpp\n// drawThirdsOverlayXY を除去し、純粋なOpenCV描画に置換\nconst int center_x = roi_img.x + roi_img.width  / 2;\nconst int center_y = roi_img.y + roi_img.height / 2;\ncv::Mat vis = frame.clone();\ncv::drawMarker(vis, …);  // クロスマーカー\ncv::line(vis, …);        // 垂直線\ncv::line(vis, …);        // 水平線\ncv::rectangle(vis, roi_img, …);\ncv::imwrite(out.string(), vis);\n``` |

### 3.4 関数名・呼び出し引数のリネーム

`saveThirdsOverlayIfNeeded` という関数名と `"detect_thirds_"` という保存ファイル名プレフィックスが thirds_target 削除後も残存していたため、現状の実装と命名を一致させるためにリネームを実施した。

**inference.h — 関数宣言**

| Before | `void saveThirdsOverlayIfNeeded(const cv::Mat &frame, const cv::Rect2d &roi_img, int frame_id, const std::string &name_prefix);` |
|---|---|
| After | `void saveFrameIfNeeded(const cv::Mat &frame, const cv::Rect2d &roi_img, int frame_id, const std::string &name_prefix);` |

**inference.cpp — 関数定義**

| Before | `void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat &frame, const cv::Rect2d &roi_img, int frame_id, const std::string &name_prefix) { … }` |
|---|---|
| After | `void OnnxInferenceNode::saveFrameIfNeeded(const cv::Mat &frame, const cv::Rect2d &roi_img, int frame_id, const std::string &name_prefix) { … }` |

**inference.cpp — 呼び出し引数 `"detect_thirds_"`**

| Before | `saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_");` |
|---|---|
| After | `saveFrameIfNeeded(frame, box, frame_id, "detect_");` |

### 3.5 削除後の検証結果

`grep -n "thirds" inference.cpp inference.h` による残存チェックを実施。

| 削除シンボル | ファイル | 結果 |
|---|---|---|
| `#include "vision/thirds_target.hpp"` | inference.h | ✅ 削除済み |
| `vision::thirds::ThirdsTarget thirds_target_` | inference.h | ✅ 削除済み |
| `double target_x` / `target_y` | inference.h | ✅ 削除済み |
| `saveThirdsOverlayIfNeeded()` 宣言 | inference.h | ✅ saveFrameIfNeeded() にリネーム |
| `vision::thirds::parseThirdsTarget()` | inference.cpp | ✅ 削除済み |
| `vision::thirds::thirdsX()` | inference.cpp | ✅ 削除済み |
| `vision::thirds::drawThirdsOverlayXY()` | inference.cpp | ✅ 削除済み |
| `target_x = …` / `target_y = …` 代入 | inference.cpp | ✅ 削除済み |
| `saveThirdsOverlayIfNeeded()` 実装 | inference.cpp | ✅ saveFrameIfNeeded() にリネーム |
| `"detect_thirds_"` ファイル名プレフィックス | inference.cpp | ✅ `"detect_"` に変更済み |

コンパイルエラー原因となるシンボルは0件。関数名・ファイル名プレフィックスともにリネーム完了。thirds_target.hpp への依存はコード全体で完全にゼロとなった。

### 3.6 備考

- `px3_system_launch.py` に `"thirds_target"` パラメータが残る場合は合わせて削除すること（declare_parameter が存在しないため ROS2 が警告を出す）。
- `saveFrameIfNeeded()` 関数内の保存ファイル名プレフィックスは `"detect_"` に変更済み。フレームIDが付与されるため一意性は保たれる。
- `computeYawDeg()` の `target_x` を `active_width_ / 2.0`（画面中央）に固定した。bboxセンターと画面中央のピクセル誤差から `yaw_rad` を算出するため、サーボは画面中央に向き続ける正常なセンター追従動作となる。thirds オフセットは削除済み。

---

## 4. コメント・コード整理（Refactoring）

### 修正する理由

Pattern-A → Pattern-B 移行時の履歴コメント（`[追加]` / `[変更]` マーカー、Before/After 説明、`pir_watch_node.cpp との違い` 等）がコード内に残っており、現状の動作と乖離していた。また不要・未使用の変数や型の不一致が残留していた。

### 背景にある原因

設計の段階的変更に伴いコメントが蓄積・陳腐化した。リファクタリングの機会がなく、コードの可読性が低下していた。

### どのような修正を行ったか

| ファイル | 修正内容 |
|---|---|
| inference.h | ファイルヘッダーを現状説明2行に置換。frame diff 削除コメントブロック削除。`[削除] detectMotionByFrameDiff` コメント削除。`watch_*` / `active_*` 変数に役割コメント追記 |
| inference.cpp | ファイルヘッダーを現状説明2行に置換。frame diff パラメータコメントブロック削除。各関数コメントを機能説明に整理。`runPipelineLoop` ヘッダー Before/After 比較ブロック削除。`main` コメントの `px_pir_cpp` → `px3` 訂正 |
| px3_servo_node.h | ファイルヘッダーを現状説明2行に置換。全 `[追加]` / `[変更]` / `Pattern-A と同じ` インラインマーカー削除。クラスコメントを現状説明に置換。`y_center_deg_` 初期値を `60.0` → `90.0` に修正 |
| px3_servo_node.cpp | ファイルヘッダーを1行に置換。各関数ヘッダーの履歴コメント全削除。`x_plus_min/max` を `const uint16_t x_pulse_min/max` に改名・型明示 |

### 削除した変数

| 変数名 | 型 | ファイル | 理由 |
|---|---|---|---|
| `preproc_enable_` | `bool` | inference.h / inference.cpp | `declare_parameter` で代入されるのみ、参照箇所が存在しなかった |

### 変更した変数

| 変数名 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `x_plus_min` / `x_plus_max` / `y_plus_min` / `y_plus_max` | px3_servo_node.cpp | `const double x_plus_min = 544;` | `const uint16_t x_pulse_min = 544;`（命名・型ともに整理、`static_cast` 不要に） |
| `y_center_deg_`（メンバ初期値） | px3_servo_node.h | `60.0` | `90.0`（constructor での上書き値と統一） |

### 修正後に期待される効果

| 項目 | 効果 |
|---|---|
| コードの可読性 | 現状の動作に対応したコメントになり、誤解が生じにくくなる |
| デッドコードの除去 | 不要な変数・無駄な代入が消え、静的解析の警告が減少 |
| 保守性 | 履歴コメントが消え、将来の修正時にコンテキストの混乱がなくなる |

---

## 5. watch_node Refactoring

### 修正する理由

`watch_node.cpp / watch_node.h` に Pattern-B 移行時の履歴コメント（`Pattern-B 新規追加`、`pir_watch_node.cpp との違い`）が残存し、未使用宣言・型の不一致・意図不明な初期値が含まれていた。

### どのような修正を行ったか

| ファイル | 修正内容 |
|---|---|
| watch_node.h | ファイルヘッダーから `Pattern-B 新規追加` / 設計方針ブロックを削除し現状説明に置換。`last_wakeup_t_{}` に初回デバウンスpass の意図コメントを追加 |
| watch_node.cpp | ファイルヘッダーから `Pattern-B 新規追加` / `pir_watch_node.cpp との違い` 比較ブロックを削除。`using namespace std::chrono_literals;` 削除（未使用）。各関数ヘッダーブロックコメントを1行の機能説明に圧縮。`on_pir_state` 内の重複インラインコメント削除。3段ガードを `ガード1` / `ガード2` / `ガード3` で明示 |

### 変更した変数・型

| 項目 | ファイル | 変更前 | 変更後 |
|---|---|---|---|
| `elapsed_ms` の型 | watch_node.cpp | `auto`（暗黙 `long long`） | `int64_t`（明示） |
| デバウンス比較 | watch_node.cpp | `elapsed_ms < pir_debounce_ms_` | `elapsed_ms < static_cast<int64_t>(pir_debounce_ms_)` |
| `%ld` フォーマット | watch_node.cpp | `%ld` | `PRId64`（環境依存警告を排除） |

### 修正後に期待される効果

| 項目 | 効果 |
|---|---|
| コードの可読性 | 現状に対応したコメント・命名になり、誤解が生じにくい |
| 型安全性 | `int64_t` 明示と `PRId64` により環境依存の警告を排除 |
| 3段ガードの明示 | `on_pir_state` の制御フローが一目でわかり、バグ混入リスクが下がる |
