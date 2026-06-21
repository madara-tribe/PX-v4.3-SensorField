# MB: dt正規化 修正仕様書

**ブランチ**: Pattern-B-test2
**作成日**: 2026-06-11
**修正ID**: MB

---

## 0. 本書の位置づけ

本書は「tracking不発原因分析レポート（MB修正仕様統合版）」の原因5に対応する、PD制御の dt 正規化（MB修正）の完全仕様である。統合レポートでは要約のみ扱い、コード変更の全詳細は本書に集約する。

---

## 1. 問題の概要

### 現状の挙動

カメラは要求30fpsに対し実測 **約3〜5fps**（dt ≈ 0.20〜0.40s）で動作している。`axis_pd_controller.hpp` の `updateFromErrorRad()` 内の微分項は以下のように計算されていると推定される。

```cpp
double derivative = (err_deg - prev_err_deg) / dt;   // 単位: deg/s
double output = Kp * err_deg + Kd * derivative;
```

### 何が問題か

微分項が `/ dt` で割られているため、**Kd の実効値が dt に反比例**する。フレームレートが低いほど（dtが大きいほど）微分制動が弱くなる。

| 状況 | dt | 微分実効係数 (= 1/dt) | 設計比 |
|---|---|---|---|
| 設計時想定（30fps） | 0.033s | 30.0 | 基準 |
| 実測平均（約4fps） | 0.28s | 3.6 | 約 1/8 |
| Gapフレーム | 5.5s | 0.18 | 約 1/167 |

実測環境では設計時の **1/8 以下** の微分感度しか発揮されていない。微分制動が効かないため、比例項だけで動く状態に近くなり、**振子発振（servo角が ±20° 以上振れ続ける現象）が継続**する。これがT1（人間フレームアウト）の間接原因となっている。

---

## 2. 修正方針

微分項に `dt_nominal`（設計FPSの周期 = 1/30s）を掛けることで、Kd の実効値をフレームレートに依存させない。

```
変更前: derivative = d_err / dt
変更後: derivative = d_err / dt * dt_nominal
```

これにより微分項は「1秒あたりの変化量」ではなく「設計1フレームあたりの変化量」基準になり、fps が変動しても Kd の効き方が一定に保たれる。dt が極端に大きい Gap フレームでも微分項が暴れない。

### dt_nominal の値

launch パラメータ `active_fps`（デフォルト30.0）に合わせる。

```
dt_nominal = 1.0 / active_fps = 1.0 / 30.0 ≈ 0.0333 [s]
```

ハードコードせず `active_fps_` から算出することで、将来 fps 設定を変更しても整合が保たれる。

---

## 3. 変更ファイル一覧

| ファイル | 箇所 | 変更種別 | 内容 |
|---|---|---|---|
| `axis_pd_controller.hpp` | メンバ変数定義部 | 追加 | `double dt_nominal = 1.0 / 30.0;` |
| `axis_pd_controller.hpp` | `updateFromErrorRad()` 微分計算行 | 変更 | `d_err / dt` → `d_err / dt * dt_nominal` |
| `inference_11.cpp` | yaw_axis_ 設定ブロック | 追加 | `yaw_axis_.dt_nominal = 1.0 / active_fps_;` |
| `inference_11.cpp` | pitch_axis_ 設定ブロック | 追加 | `pitch_axis_.dt_nominal = 1.0 / active_fps_;` |

> `axis_pd_controller.hpp` は未アップロードのため、実ファイルを確認のうえ微分計算行を特定して適用すること。`inference_11.h` および他のノードは変更不要。

---

## 4. コード変更詳細

### 4-1. axis_pd_controller.hpp — メンバ変数追加

`Kd` の直後に `dt_nominal` を追加する。

```cpp
// 変更前
double Kp = 0.3;
double Kd = 0.2;
double max_step_deg = 3.0;
double center_deg = 90.0;
double min_deg = 0.0;
double max_deg = 180.0;
double prev_err_deg = 0.0;
```

```cpp
// 変更後
double Kp = 0.3;
double Kd = 0.2;
double dt_nominal = 1.0 / 30.0;  // 追加: dt正規化の基準周期 [s]。inference側で上書き可
double max_step_deg = 3.0;
double center_deg = 90.0;
double min_deg = 0.0;
double max_deg = 180.0;
double prev_err_deg = 0.0;
```

### 4-2. axis_pd_controller.hpp — updateFromErrorRad() 微分項変更

```cpp
// 変更前（推定）
double updateFromErrorRad(double err_rad, double dt) {
  const double err_deg = err_rad * (180.0 / M_PI);

  double derivative = 0.0;
  if (dt > 0.0) {
    derivative = (err_deg - prev_err_deg) / dt;        // ← dt依存
  }

  double output = Kp * err_deg + Kd * derivative;
  output = std::clamp(output, -max_step_deg, max_step_deg);
  prev_err_deg = err_deg;

  return std::clamp(center_deg + output, min_deg, max_deg);
}
```

```cpp
// 変更後
double updateFromErrorRad(double err_rad, double dt) {
  const double err_deg = err_rad * (180.0 / M_PI);

  double derivative = 0.0;
  if (dt > 0.0) {
    // dt正規化: 微分項を設計FPS基準に固定し、fps変動でKd実効値が変わらないようにする
    derivative = (err_deg - prev_err_deg) / dt * dt_nominal;
  }
  // dt == 0.0（first_detect_frame_）のときは derivative = 0.0 のまま

  double output = Kp * err_deg + Kd * derivative;
  output = std::clamp(output, -max_step_deg, max_step_deg);
  prev_err_deg = err_deg;

  return std::clamp(center_deg + output, min_deg, max_deg);
}
```

> `first_detect_frame_` による初回フレームの `effective_dt = 0.0` 処理は `inference_11.cpp` 側で行われており、`dt == 0.0` のとき微分項が0になる分岐はそのまま維持される。

### 4-3. inference_11.cpp — dt_nominal の設定

コンストラクタの axis controller 設定ブロックで、各軸に `dt_nominal` を設定する。

```cpp
// 変更前
  yaw_axis_.Kp = kp_yaw_;
  yaw_axis_.Kd = kd_yaw_;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg = x_center_deg_;
  yaw_axis_.min_deg = x_min_;
  yaw_axis_.max_deg = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp = kp_pitch_;
  pitch_axis_.Kd = kd_pitch_;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg = y_center_deg_;
  pitch_axis_.min_deg = y_min_;
  pitch_axis_.max_deg = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);
```

```cpp
// 変更後
  yaw_axis_.Kp = kp_yaw_;
  yaw_axis_.Kd = kd_yaw_;
  yaw_axis_.dt_nominal = 1.0 / active_fps_;   // 追加: dt正規化の基準周期
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg = x_center_deg_;
  yaw_axis_.min_deg = x_min_;
  yaw_axis_.max_deg = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp = kp_pitch_;
  pitch_axis_.Kd = kd_pitch_;
  pitch_axis_.dt_nominal = 1.0 / active_fps_; // 追加: dt正規化の基準周期
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg = y_center_deg_;
  pitch_axis_.min_deg = y_min_;
  pitch_axis_.max_deg = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);
```

> `active_fps_` はコンストラクタ内に `const double active_fps_ = declare_parameter<double>("active_fps", 30.0);` として既に存在するため、追加の宣言は不要。

---

## 5. 適用後のゲイン再チューニング指針

dt正規化により微分項のスケールが変わるため、**Kd の再チューニングが必要**。

| 指標 | 変更前（dt=0.28s） | 変更後（dt_nominal=0.033s） |
|---|---|---|
| 微分項の係数 | Kd / dt = 0.2 / 0.28 = 0.71 | Kd × dt_nominal / dt = 0.2 × 0.033/0.28 = 0.024 |
| 比例項の係数 | Kp = 0.3 | Kp = 0.3（変化なし） |

正規化後は微分項が現状の約 1/30 に低下する。発振は減るが追従が遅くなる可能性があるため、Kd を段階的に上げて最適点を探す。

### 推奨チューニング手順

1. まず `Kd = 0.2` のまま正規化を適用し、発振と追従を観察する
2. 追従が遅い／オーバーシュートが残る場合は `Kd` を段階的に増加（目安 1.0〜2.0）
3. `Kp` は 0.3 を維持し、安定後に微調整
4. カメラ解像度を1280×720に変更してfpsが改善すると dt が短くなるため、**fps改善後に再チューニングする**のが望ましい

> Kp は err_deg に直接掛かるため dt に依存しない。今回の正規化対象は Kd（微分項）のみで、Kp の変更は不要。

---

## 6. 検証方法

1. 適用後、`save_frames:=true` でDETECT中のフレームを保存し、bbox_center と img_center の距離（dist）の時系列を確認する
2. 修正前ログで見られた「dist が 10px まで収束→次フレームで 300px に発散」という符号反転の頻度が低下していれば効果あり
3. `yaw_err_deg` の符号反転回数を修正前後で比較する
4. MuJoCo（Phase 2）が利用可能なら、実機前にシミュレーションでゲイン候補を絞ると反復が速い

---

## 7. 注意事項

- `axis_pd_controller.hpp` は本タスクで未アップロードのため、実装が本書の推定と異なる場合は **微分計算を行っている該当行のみ** に `* dt_nominal` を適用すること
- 本修正は微分項のスケール変更であり、`max_step_deg` によるクランプや dead zone 判定（`inference_11.cpp` 側）には影響しない
- 比例項（Kp）は変更しない
