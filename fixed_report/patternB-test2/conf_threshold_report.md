# 信頼度しきい値導入レポート（改善案1）

**ブランチ**: Pattern-B-test2
**作成日**: 2026-06-25
**目的**: YOLO誤検出によるDETECTモード滞留（WATCH復帰不能）の解消

---

## 0. 背景

診断ログ解析により、tracking不発の真因は「YOLOの誤検出（false positive）を追い続け、`no_det_frames_` がリセットされ続けて `lost_max_frames_` に到達せず、DETECTモードから抜けられなくなる」ことと確定した。

現状の検出採用条件は面積（`kMinBoxArea`）のみで、信頼度（accuracy）の足切りが無かった。本修正で**信頼度しきい値を導入**し、低信頼度の誤検出を破棄する。

---

## 1. 設計

- 検出の発生源である **`postprocess` で弾く**（誤検出が `findBiggestBBox` にも `drawBoundingBox` にも渡らない）
- しきい値は **launchパラメータ `conf_threshold`（デフォルト 0.25）** で調整可能
- データフロー: `launch param → inference.cpp で declare → YoloDetect コンストラクタに渡す → メンバ conf_threshold_ 保持 → postprocess で accuracy >= conf_threshold_ のみ採用`
- しきい値チューニング用に、**採用した検出の accuracy をログ出力**

---

## 2. 変更ファイル

| ファイル | 変更内容 |
|---|---|
| `yolo_inference.h` | `YoloDetect` コンストラクタに `conf_threshold` 引数、メンバ `conf_threshold_` 追加 |
| `yolo_inference.cpp` | コンストラクタでしきい値保持、`postprocess` でフィルタ + accuracyログ |
| `inference.cpp` | `conf_threshold` パラメータ宣言、`YoloDetect` 生成時に渡す |
| `px3_system_launch.py` | `conf_threshold` パラメータ追加（3箇所） |

---

## 3. 変更詳細

### yolo_inference.h

```cpp
// 変更後
class YoloDetect {
public:
  // conf_threshold: 検出採用の信頼度しきい値。これ未満のaccuracyの検出は破棄する。
  YoloDetect(const std::string& modelPath, float conf_threshold = 0.25f);
  // ...
private:
  // ...
  float conf_threshold_ = 0.25f; // 検出採用の信頼度しきい値
  // ...
};
```

### yolo_inference.cpp — コンストラクタ

```cpp
// 変更後
YoloDetect::YoloDetect(const std::string& modelPath, float conf_threshold)
    : conf_threshold_(conf_threshold) {
  // ... 以下変更なし
}
```

### yolo_inference.cpp — postprocess（フィルタ + ログ）

```cpp
// 変更後（kTargetClass一致ブロックの先頭に追加）
if (kCocoClassNames.at(classPrediction) == kTargetClass) {
  // 信頼度しきい値未満の検出は誤検出として破棄する。
  if (accuracy < conf_threshold_) {
    continue;
  }
  // ... 座標変換 ...

  // 採用した検出のaccuracyを出力する（しきい値チューニング用）。
  std::cout << "[yolo] accepted detection accuracy=" << accuracy
            << " (threshold=" << conf_threshold_ << ")" << std::endl;

  Result result(...);
  resultVector.push_back(result);
}
```

### inference.cpp

```cpp
// パラメータ宣言（save_frames_ の直後）
const double conf_threshold = declare_parameter<double>("conf_threshold", 0.25);

// YoloDetect生成時に渡す
yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH),
                                     static_cast<float>(conf_threshold));
```

### px3_system_launch.py（3箇所）

```python
# 1. DeclareLaunchArgument
arg_conf = DeclareLaunchArgument("conf_threshold", default_value="0.25")

# 2. px2_node parameters
"conf_threshold": ParameterValue(
    LaunchConfiguration("conf_threshold"), value_type=float
),

# 3. LaunchDescription リスト
arg_conf,
```

---

## 4. 期待される効果

- 人物が居ないとき、背景の低信頼度な誤検出（accuracy < 0.25）は破棄される
- 検出が無くなれば `no_det_frames_` が正常に増加し、`lost_max_frames_`(=15) に到達してWATCHに復帰できる
- WATCHに戻れば、PIR再入場で正常にwakeup→DETECTのサイクルが回る

---

## 5. しきい値チューニング手順

1. デフォルト `conf_threshold=0.25` で動作確認
2. それでも誤検出を拾う場合、`[yolo] accepted detection accuracy=...` ログで**誤検出時のaccuracy値**を確認
3. 誤検出のaccuracyがしきい値を上回っているなら、launchで引き上げる:
   ```
   ros2 launch ... conf_threshold:=0.5
   ```
4. 逆に本物のtargetを取りこぼす場合は下げる
5. 適正値が定まったらlaunchのデフォルトを更新

---

## 6. 検証のお願い

本環境ではビルド検証不可（Python構文チェックのみOK）。実機で以下を確認されたい。

- 人物退出後、誤検出が破棄され `no_det_frames_` が増加 → 約3秒（5fps×15）でWATCH復帰すること
- `[yolo] accepted detection accuracy=...` ログで採用検出のaccuracyが見えること
- WATCH復帰後、再入場でtrackingが正常に再開すること
- 本物のtargetを取りこぼしていないこと（しきい値が高すぎないか）

> 前回の診断ログ（`on_pir_change` / `report_type` / `SET_PIN_MODE`）は切り分け済みのため、本修正には含めていない（src3の診断ログは残置）。誤検出が解消し再現しなくなったことを確認後、診断ログの削除/DEBUG降格を別途検討されたい。

動作確認後、しきい値の最終調整やDETECTタイムアウト（改善案2）の要否を相談させてほしい。
