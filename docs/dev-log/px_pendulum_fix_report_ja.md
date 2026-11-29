# PX システム — 振り子現象 修正テストレポート

**プロジェクト:** PX System — Pattern-A  
**実施日:** 2026-05-26  
**次のマイルストーン:** Phase 2 GPU推論（TensorRT）

---

## 1. 概要

本レポートは、PX Pattern-A トラッキングシステムで発生したサーボの振り子現象（Pendulum oscillation）に対する原因分析・修正内容・テスト結果をまとめたものである。

6つの修正（MA〜MF）を調査した。最も良好な結果を示した構成は以下の通り：

> **Calibrated MA + MB + MC + MD + ME**

---

## 2. 問題の内容

Pattern-A のテスト中、ターゲット（人間）が静止しているにもかかわらず、サーボが左右に振り子運動を繰り返し、目標位置に収束しない現象が発生した。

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

### MA — PDゲイン・MAX_STEPのキャリブレーション

**対象:** `inference.h` 119〜123行目

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `MAX_STEP` | `5.0` 度 | `3.0` 度 |
| `kp_yaw` / `kp_pitch` | `0.6` | `0.3` |
| `kd_yaw` / `kd_pitch` | `0.6` | `0.2` |

---

### MB — dt実測値によるPD正規化

**対象:** `axis_pd_controller.hpp` — `updateFromErrorRad()`、`inference.cpp` — `runPipelineLoop()`

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `updateFromErrorRad` シグネチャ | `double err_rad` | `double err_rad, double dt = 1.0` |
| Kd項 | `Kd * d_err_deg` | `Kd * d_err_deg / dt`（`dt == 0` の場合はスキップ） |
| `runPipelineLoop` | dtの計測なし | `t_now` / `t_prev` を追加し、`dt` を `computeYawDeg` / `computePitchDeg` に渡す |

---

### MC — DETECT遷移直後の初回フレームで微分をスキップ

**対象:** `inference.h`（`first_detect_frame_`）、`inference.cpp` — `enterDetectTrackMode()`

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `first_detect_frame_` フラグ | なし | `bool first_detect_frame_{true}` を追加 |
| `enterDetectTrackMode()` | `reset(0.0)` のみ | `first_detect_frame_ = true` を追加 |
| `computeYaw` / `computePitch` 呼び出し | `dt` をそのまま渡す | 初回フレームは `effective_dt = 0.0` |

---

### MD — ACKタイムアウト拡大・サーボ到達待ち追加

**対象:** `inference.h`（`kAckTimeoutMs`）、`px3_servo_node.cpp` — `on_angle()`

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `kAckTimeoutMs` | `10` ms | `50` ms |
| `on_angle()` | ACKを即時publish | ACK publishの前に `sleep_for(30 ms)` を追加 |

---

### ME — Dead zone（不感帯）の追加

**対象:** `inference.h`（`kYawDeadZoneDeg` / `kPitchDeadZoneDeg`）、`inference.cpp`

| 項目 | 修正前 | 修正後 |
|---|---|---|
| `kYawDeadZoneDeg` | なし | `1.5` 度 |
| `kPitchDeadZoneDeg` | なし | `1.5` 度 |
| `publishState` 呼び出し | 常に実行 | 両軸ともdead zone内の場合はスキップ |

---

### MF — カメラFOURCC（MJPEG）の明示設定

**対象:** `inference.cpp` — `cap_.open()` の直後

| 項目 | 修正前 | 修正後 |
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
| `kp_yaw` | `0.3` | `inference.h` |
| `kd_yaw` | `0.2` | `inference.h` |
| `kp_pitch` | `0.3` | `inference.h` |
| `kd_pitch` | `0.2` | `inference.h` |
| `kAckTimeoutMs` | `50` ms | `inference.h` |
| `kYawDeadZoneDeg` | `1.5` 度 | `inference.h` |
| `kPitchDeadZoneDeg` | `1.5` 度 | `inference.h` |
| サーボ到達待ち | `30` ms | `px3_servo_node.cpp` — `on_angle()` |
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

## 7. GitHub反映前のリファクタリング（Q2）

最良構成を確認した後、GitHub反映前に以下のリファクタリングを実施した。

### MA — 制御パラメータのROSパラメータ化

**目的:** キャリブレーションのたびに再ビルドが不要になる。

**変更内容:**

- `inference.h` 119行目: `const double MAX_STEP` → `double MAX_STEP`（`const` を除去）
- `inference.cpp` コンストラクタ: axis controller設定の直前に `declare_parameter` を5行追加（`max_step_deg`、`kp_yaw`、`kd_yaw`、`kp_pitch`、`kd_pitch`）
- `px3_system_launch.py`: 上記5パラメータに対応する `DeclareLaunchArgument` と `ParameterValue` を追加

**リファクタリング後の使用例:**

```bash
ros2 launch px3_launch px3_system_launch.py kp_yaw:=0.25 kd_yaw:=0.15
```

---

### MD — `SERVO_ARRIVAL_WAIT_MS` 定数化

**目的:** `on_angle()` 内のマジックナンバー `30` に意味を持たせ、`kAckTimeoutMs` との関係を明示する。

**変更内容:**

- `px3_servo_node.h`: `inline constexpr int SERVO_ARRIVAL_WAIT_MS = 30;` を追加し、`kAckTimeoutMs` との関係をコメントで説明
- `px3_servo_node.cpp` 230行目: リテラル `30` を `SERVO_ARRIVAL_WAIT_MS` に置き換え
- `inference.h` 116行目: `kAckTimeoutMs` のコメントを `SERVO_ARRIVAL_WAIT_MS (30ms) + ROS通信マージン (20ms)` に更新

---

### ME — Dead zoneの命名

**判断:** `kYawDeadZoneDeg` / `kPitchDeadZoneDeg` という名前はすでに意図が明確。改名不要。MAのゲインと同様にROSパラメータ化し、フィールドでの調整を可能にする。

---

### MF — マージしない。コミットメッセージに記録する

```
fix(pendulum): apply MA-ME; exclude MF

MF (MJPEG FOURCC for 30fps): tested but degraded detection.
Root cause: 30fps MJPEG + CPU YOLO inference causes frame queue
build-up and stale detections. Will be revisited after Jetson
migration with TensorRT inference pipeline.
```
