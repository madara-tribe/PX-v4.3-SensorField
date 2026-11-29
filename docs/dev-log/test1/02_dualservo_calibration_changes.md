# PX System — dual_calibrate.py 対応 変更記録

**作成日**: 2026-06-05〜06-09（推定）  
**対象ブランチ**: Pattern-B-test1  
**サブタイトル**: Servo初期位置・可動Range統一

---

## 1. 変更目的

dual_calibrate.py によるサーボキャリブレーション結果をPXシステムに反映させるため、以下の変更を行った。

主な変更点は (1) Y軸初期位置を60°→90°に統一、(2) X軸可動域を180°→350°に拡張、(3) 検出ターゲットをclockからpersonに変更、(4) pulse幅の型整合。

---

## 2. 変更サマリー

| No. | 変更ファイル | 変更箇所 | 目的 |
|---|---|---|---|
| Change 1 | `px2/src/inference.cpp` | `x_max_`（declare_parameter "xmax"） | calibration結果: X軸可動域を実測に合わせて拡張 |
| Change 2 | `px2/src/inference.cpp` | `y_center_deg_`（declare_parameter "y_center_deg"） | dual_calibrate.py center値 (90°) に合わせて修正 |
| Change 3 | `px2/src/yolo_inference.cpp` | TARGET（検出クラス名） | テスト用クラスからpersonに変更。本番運用に合わせる |
| Change 4 | `px3/src/px3_servo_node.cpp` | `y_center_deg_`（declare_parameter "y_center_deg"） | px3側のY軸初期位置をdual_calibrate.py center値 (90°) に統一 |
| Change 5 | `px3/src/px3_servo_node.cpp` | x/y_pulse_min/max の型 | double→整数リテラルに統一。servo_attach() の uint16_t 引数と型を整合させる |
| Change 6 | `px3_launch/launch/px3_system_launch.py` | y_center_deg（DeclareLaunchArgument default_value） | launch default値をChange 2/4と同期させる |

---

## 3. 変更詳細 (Before / After)

### Change 1: `px2/src/inference.cpp` — `x_max_`

目的: calibration結果: X軸可動域を実測に合わせて拡張

| Before | `x_max_ = declare_parameter<double>("xmax", 180.0);` |
|---|---|
| After | `x_max_ = declare_parameter<double>("xmax", 350.0);` |

### Change 2: `px2/src/inference.cpp` — `y_center_deg_`

目的: dual_calibrate.py center値 (90°) に合わせて修正

| Before | `y_center_deg_ = declare_parameter<double>("y_center_deg", 60.0);` |
|---|---|
| After | `y_center_deg_ = declare_parameter<double>("y_center_deg", 90.0);` |

### Change 3: `px2/src/yolo_inference.cpp` — TARGET（検出クラス名）

目的: テスト用クラスからpersonに変更。本番運用に合わせる

| Before | `std::string TARGET = "clock";` |
|---|---|
| After | `std::string TARGET = "person";` |

### Change 4: `px3/src/px3_servo_node.cpp` — `y_center_deg_`

目的: px3側のY軸初期位置をdual_calibrate.py center値 (90°) に統一

| Before | `y_center_deg_ = declare_parameter<double>("y_center_deg", 60.0);` |
|---|---|
| After | `y_center_deg_ = declare_parameter<double>("y_center_deg", 90.0);` |

### Change 5: `px3/src/px3_servo_node.cpp` — x/y_pulse_min/max の型

目的: double→整数リテラルに統一。servo_attach() の uint16_t 引数と型を整合させる

| Before | `const double x_plus_min = 544.0; const double x_plus_max = 2400.0; const double y_plus_min = 544.0; const double y_plus_max = 2400.0;` |
|---|---|
| After | `const double x_plus_min = 544; const double x_plus_max = 2400; const double y_plus_min = 544; const double y_plus_max = 2400;` |

### Change 6: `px3_launch/launch/px3_system_launch.py` — y_center_deg

目的: launch default値をChange 2/4と同期させる

| Before | `arg_y_center_deg = DeclareLaunchArgument("y_center_deg", default_value="60.0")` |
|---|---|
| After | `arg_y_center_deg = DeclareLaunchArgument("y_center_deg", default_value="90.0")` |

---

## 4. 変更ファイル一覧

- `px2/src/inference.cpp`
- `px2/src/yolo_inference.cpp`
- `px3/src/px3_servo_node.cpp`
- `px3_launch/launch/px3_system_launch.py`

---

## 5. 統合時の注記

Change 2（`inference.cpp` の `y_center_deg_` デフォルト値 60°→90°修正）は、後続の `docA_tracking_failure_analysis.md`（Pattern-B-test2, 2026-06-11, 修正4-2）において**再度60°への退行が確認され、再修正されている**。これは別ファイル（`inference_11.h`、Pattern-B-test2時点でのファイル名）での退行であり、本レポート（Change 2, Pattern-B-test1）と矛盾するものではなく、test1→test2間のリファクタリング過程で値が再度ずれたことを示す記録として両方を保持する。
