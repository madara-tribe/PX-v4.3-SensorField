# MB修正仕様: dt正規化（PD制御ゲインのフレームレート非依存化）

**対象コード**: Pattern-B-test1 + MG fix  
**作成日**: 2026-06-10  
**修正ID**: MB

---

## 1. 問題の背景

### 現状

カメラは要求30fpsに対し実測 **約3〜5fps**（dt ≈ 0.20〜0.40s）で動作している。  
`axis_pd_controller.hpp` の微分項は以下の式で計算されていると推定される：

```cpp
// 現状 (推定)
double derivative = d_err / dt;   // 単位: deg/s
double output = Kp * err_deg + Kd * derivative;
```

### 問題

Kd の**実効値がdtに反比例**する。

| 状況 | dt | Kd実効 (= Kd/dt) | 設計比 |
|---|---|---|---|
| 設計時想定 (30fps) | 0.033s | 6.0 | 基準 |
| 実測平均 (約4fps) | 0.28s | **0.71** | 約1/8 |
| Gapフレーム | 5.5s | **0.036** | 約1/167 |

→ 実測では設計時の **1/8以下** の微分感度しか発揮されていない。  
Kd が実効的に小さいため**微分制動が効かず振子発振が継続**する。

---

## 2. 修正方針（dt正規化）

微分項に `dt_nominal`（= 設計FPSの周期）を掛けることで、  
Kd の実効値をフレームレートに依存しなくする。

```
変更前: derivative = d_err / dt
変更後: derivative = d_err / dt * dt_nominal
```

これにより：
- dt が大きくなっても（fps低下）微分項が過度に小さくならない
- dt が小さくなっても（fps向上）微分項が過度に大きくならない
- Kd の意味が「deg/s 感度」から「1フレームあたりの変化量感度」に変わる

### dt_nominal の値

`active_fps_ = 30.0`（launchパラメータデフォルト）に合わせて：

```
dt_nominal = 1.0 / 30.0 = 0.03333s
```

---

## 3. 修正仕様

### 変更ファイル一覧

| ファイル | 変更種別 | 概要 |
|---|---|---|
| `axis_pd_controller.hpp` | **変更（主）** | dt正規化をupdateFromErrorRad()に追加 + dt_nominal_メンバ追加 |
| `inference_11.cpp` | 変更（小） | dt_nominal_ の設定を追加（コンストラクタ） |
| `inference_11.h` | 変更なし | — |
| その他 | 変更なし | — |

---

### `axis_pd_controller.hpp` の変更

**変更1: `dt_nominal_` メンバ変数を追加**

`Kd` メンバ変数の直後に追加する（正確な行番号はファイル確認後に特定）。

```cpp
// 変更前
double Kp = 0.3;
double Kd = 0.2;
double max_step_deg = 3.0;
double center_deg = 90.0;
double min_deg = 0.0;
double max_deg = 180.0;
double prev_err_deg = 0.0;

// 変更後
double Kp = 0.3;
double Kd = 0.2;
double dt_nominal = 1.0 / 30.0;  // 追加: 設計FPS周期 [s]。setDtNominal()で上書き可能
double max_step_deg = 3.0;
double center_deg = 90.0;
double min_deg = 0.0;
double max_deg = 180.0;
double prev_err_deg = 0.0;
```

**変更2: `updateFromErrorRad()` の微分項にdt正規化を追加**

```cpp
// 変更前（推定）
double updateFromErrorRad(double err_rad, double dt) {
  const double RAD2DEG = 180.0 / M_PI;
  const double err_deg = err_rad * RAD2DEG;

  double derivative = 0.0;
  if (dt > 0.0) {
    derivative = (err_deg - prev_err_deg) / dt;
  }

  double output = Kp * err_deg + Kd * derivative;
  output = std::clamp(output, -max_step_deg, max_step_deg);
  prev_err_deg = err_deg;

  return std::clamp(center_deg + output, min_deg, max_deg);
}

// 変更後（dt正規化を追加）
double updateFromErrorRad(double err_rad, double dt) {
  const double RAD2DEG = 180.0 / M_PI;
  const double err_deg = err_rad * RAD2DEG;

  double derivative = 0.0;
  if (dt > 0.0) {
    // dt正規化: 微分項をdt_nominalスケールに固定する
    // dt_nominal = 設計FPS(30fps)の周期 = 1/30s
    // 効果: fpsが変動しても Kd の実効感度が一定に保たれる
    derivative = (err_deg - prev_err_deg) / dt * dt_nominal;
  }
  // dtが0の場合（first_detect_frame_）は微分=0のまま

  double output = Kp * err_deg + Kd * derivative;
  output = std::clamp(output, -max_step_deg, max_step_deg);
  prev_err_deg = err_deg;

  return std::clamp(center_deg + output, min_deg, max_deg);
}
```

---

### `inference_11.cpp` の変更

コンストラクタの axis controller 設定ブロック（`yaw_axis_.validate(...)` の直前）に  
`dt_nominal` の設定を追加する。

```cpp
// 変更前（コンストラクタ内 axis controller 設定部分）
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

// 変更後
  yaw_axis_.Kp = kp_yaw_;
  yaw_axis_.Kd = kd_yaw_;
  yaw_axis_.dt_nominal = 1.0 / active_fps_;  // 追加: dt正規化の基準周期
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg = x_center_deg_;
  yaw_axis_.min_deg = x_min_;
  yaw_axis_.max_deg = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp = kp_pitch_;
  pitch_axis_.Kd = kd_pitch_;
  pitch_axis_.dt_nominal = 1.0 / active_fps_;  // 追加: dt正規化の基準周期
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg = y_center_deg_;
  pitch_axis_.min_deg = y_min_;
  pitch_axis_.max_deg = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);
```

> `active_fps_` はコンストラクタ内ローカル変数（`const double active_fps_ = declare_parameter<double>("active_fps", 30.0);`）として既に存在するため、そのまま参照可能。

---

## 4. 変更サマリー表

| ファイル | 箇所 | 変更種別 | 内容 |
|---|---|---|---|
| `axis_pd_controller.hpp` | メンバ変数定義部 | 追加 | `double dt_nominal = 1.0 / 30.0;` |
| `axis_pd_controller.hpp` | `updateFromErrorRad()` 微分計算行 | 変更 | `d_err / dt` → `d_err / dt * dt_nominal` |
| `inference_11.cpp` | yaw_axis_ 設定ブロック | 追加 | `yaw_axis_.dt_nominal = 1.0 / active_fps_;` |
| `inference_11.cpp` | pitch_axis_ 設定ブロック | 追加 | `pitch_axis_.dt_nominal = 1.0 / active_fps_;` |

---

## 5. 適用後のゲイン再チューニング指針

### 正規化後の実効値変化

dt正規化により微分項のスケールが変わるため、**Kd の再チューニングが必要**。

| 指標 | 変更前 | 変更後（dt=0.28s, dt_nominal=0.033s） |
|---|---|---|
| 微分実効係数 | Kd / dt = 0.2 / 0.28 = **0.71** | Kd * dt_nominal / dt = 0.2 * 0.033/0.28 = **0.024** |
| 比例実効係数 | Kp = **0.3** | Kp = **0.3**（変化なし） |

微分項が現状の **約1/30** に低下する。発振が減る代わりに追従が遅くなる可能性がある。

### 推奨チューニング手順

1. まず `Kd = 0.2` のまま正規化を適用して動作確認
2. 追従が遅い・発散しない場合は `Kd` を段階的に増加
3. 目安: 現状で発振が問題なければ `Kd = 1.0〜2.0` 程度まで増加可能
4. `Kp` は `0.3` を維持しつつ、安定後に微調整

> 注意: カメラfps問題（実測3〜5fps）が解消されれば dt が短くなり、  
> 同じ Kd でも微分効果が上がる。カメラ解像度変更（1280×720）後に再チューニング推奨。

---

## 6. 注意事項

- `axis_pd_controller.hpp` はアップロードされていないため、**実際の実装を確認してから適用**すること
- `updateFromErrorRad()` の内部実装が上記推定と異なる場合は、対応する微分計算行のみを変更する
- `first_detect_frame_` による `effective_dt = 0.0` の処理は `inference_11.cpp` 側で行われており、`dt=0.0` の場合は `derivative = 0.0` となるため、この分岐は維持される
