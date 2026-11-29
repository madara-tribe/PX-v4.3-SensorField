# Point1 修正 検証レポート（Pattern-B版）

## 1. 概要
- **検証対象**: PX System Pattern-B（Day, YOLOv7-Tiny）, `OnnxInferenceNode`(px2)のPoint1関連修正
  - 修正①: accumulator/dead-zone不整合バグの解消
  - 修正②: dead zone幅 / max_step_degの再チューニング
  - 修正③: publishState()のACK待ちブロッキング解消（非同期化）
  - 修正④: 不要になったACK待ち機構(dead code)の削除
- **目的**: Pattern-C（Night, YOLO11）で有効性を確認したPoint1修正を移植したPattern-Bで、実機挙動を検証し記録する（開発ログ）
- **対象コード**: `SeamlessTrack/src/px2/include/inference.h`, `SeamlessTrack/src/px2/src/inference.cpp`, `SeamlessTrack/src/px2/include/control/axis_pd_controller.hpp`
- 修正箇所の詳細なBefore/Afterは `px_pattern_b_point1_code_fixes_before_after.md` を参照
- Pattern-Cの検証結果は `px_point1_verification_report.md` を参照

---

## 2. 経緯（時系列）

1. Pattern-Cで確認済みの修正①②③④を、`px_pattern_b_point1_fixes_before_after.md`（移植計画）に基づきPattern-Bへ移植
   - dead zone: 1.5→2.0deg
   - max_step_deg（C++デフォルト）: 3.0→1.2（`px3_system_launch.py`側のデフォルト3.0は据え置き。理由は3節参照）
   - ACK待ち機構一式を完全削除（Pattern-Cのように一度追加してから消す回り道はせず、最初から最終形で適用）
   - `test_sim_hil_param_contract.py` / `control_params.yaml`（Pattern-B独自ファイル、source: `run.sh`）を同期
2. Pattern-B独自のCI（`px-parameter-contract.yml` / `check_px_parameter_contract.py`）でFAIL
   - `DEFAULT_VALUE_MISMATCH`: `px2.max_step_deg` launch側default=3.0 ≠ C++側default=1.2
   - `px3_system_launch.py`側をあえて変更しない方針のため、`--allow-default-override px2.max_step_deg` をワークフローに追加して解消（`px2.device_path`と同じ仕組み）
3. 実機検証（**kp_yaw=0.3 / kd_yaw=0.2、Pattern-Bのデフォルト値のまま**、Pattern-Cのようなゲインチューニングは未実施）
   - `max_step_deg`を1.2 / 3.0 / 5.0 / 8.0で振って挙動を確認（4節）

---

## 3. 検証結果

### 3.1 基本動作
kp_yaw=0.3 / kd_yaw=0.2（デフォルト値のまま、チューニングなし）で、修正①②③④適用後、`max_step_deg`が1.2および3.0の場合はtargetが静止した際にservoも静止することを確認した。

### 3.2 max_step_degの挙動特性

| max_step_deg | 静止後のservo挙動 | 検出への影響 |
|---|---|---|
| 1.2 | 静止（hunting無し） | 問題なし |
| 3.0 | 静止（hunting無し） | 問題なし |
| 5.0 | target周りを小さくうろつく | 問題なし（検出自体は安定） |
| 8.0 | target周りをうろつく（5.0より振り幅大） | 問題なし（検出自体は安定） |

Pattern-C（YOLO11、kp_yaw=0.4/kd_yaw=0.5）の傾向（1.2/3.0で静止、5.0で一時的振動→収束、8.0で収束せず）と大まかな傾向は似ているが、**Pattern-Bの方がより低いmax_step_degから、かつより持続的にうろつく**という違いが見られた。

### 3.3 現時点のスタンス
Pattern-Cと同様、**今回は事実の記録に留め、max_step_degの推奨値の結論は保留**する。1.2〜3.0では静止、5.0以上でhuntingが出るという傾向は確認できたが、実運用の最終値は別途判断する。

### 3.4 Pattern-Cとの比較・考察（仮説、要検証）
観測結果として「YOLOv7-Tinyの方がYOLO11より軽量・高速なため、target静止時にservoがうろつく現象がより出やすい」との所見を得た。これを裏付けうる技術的な理由として、`axis_pd_controller.hpp`のD項の実装が挙げられる:

```cpp
const double d_term = (dt > 0.0) ? Kd * (err_deg - prev_err_deg) / dt : 0.0;
```

推論が軽く高速なモデルほど1フレームあたりの`dt`（ループ周期）が小さくなる。D項は`dt`で除算されるため、**同じ大きさの誤差変化でも`dt`が小さいほどD項の値が大きく出やすい**。これがmax_step_degのクランプに引っかかりやすくなり、hunting(往復振動)を誘発しやすくなっている可能性がある。

ただし、以下の理由でこれは**仮説であり確定ではない**:
- Pattern-B(kp_yaw=0.3/kd_yaw=0.2)とPattern-C(kp_yaw=0.4/kd_yaw=0.5)はゲイン設定自体が異なっており、モデルの軽さだけを分離した比較にはなっていない
- 実際の`dt`（ループ周期）をPattern-B/Cそれぞれで直接計測して比較したわけではない

要検証項目として5節に記載する。

---

## 4. CI / 契約テストの状態
- Pattern-B独自の2種類のCIチェックがある:
  1. `test_sim_hil_param_contract.py`（sim-hil契約、dead_zone_deg等） — 移植時にyaml同期して解消
  2. `check_px_parameter_contract.py`（launch⇔C++ paramのcontract、`px-parameter-contract.yml`から実行） — `max_step_deg`のデフォルト値相違を`--allow-default-override px2.max_step_deg`で許可して解消
- 今後、C++側の`declare_parameter`デフォルト値を変更する際は、上記2種類のCIどちらに引っかかるか（あるいは両方か）を意識する必要がある

---

## 5. Open items
- max_step_degの安定限界の特定（Pattern-B/Cとも1.2〜8.0の間の詳細な追加検証）
- 3.4節の「モデル軽量化とhuntingの出やすさ」仮説の検証: 同一ゲイン(例: kp_yaw=0.3/kd_yaw=0.2)でPattern-Cも再検証し、モデル差のみに要因を分離する
- 実際のループ周期(`dt`)をPattern-B/Cそれぞれで計測・比較する
- kp_yaw/kd_yawのPattern-B側チューニング（Pattern-Cの0.4/0.5に相当する調整が必要か）
- Point1④: 高頻度Trackerレイヤーの追加は未着手（Pattern-B/C共通）
- Point3: Jetson Nano/Orin換装は未着手（Pattern-B/C共通）

---

## 6. 付録: 修正箇所まとめ

| # | 対象ファイル | 変更内容 | 詳細 |
|---|---|---|---|
| ① | `inference.h` / `inference.cpp` / `axis_pd_controller.hpp` | accumulator/dead-zone不整合修正（`errorDeg()`/`commit()`分離） | → `px_pattern_b_point1_code_fixes_before_after.md` 修正① |
| ② | `inference.h` / `inference.cpp` | dead zone 1.5→2.0deg、max_step_deg(C++デフォルト) 3.0→1.2 | → 同ドキュメント 修正② |
| ③ | `inference.cpp` | `publishState()`のACK待ち非同期化、QoS `KeepLast(1)`化 | → 同ドキュメント 修正③ |
| ④ | `inference.h` / `inference.cpp` | ACK待ち機構一式(dead code)の削除 | → 同ドキュメント 修正④ |
| — | `test_sim_hil_param_contract.py` / `control_params.yaml` | sim-hil契約テストのマッピング・yaml同期（dead_zone_deg, ack_timeout_ms） | → 同ドキュメント 修正④ 内 |
| — | `.github/workflows/px-parameter-contract.yml` | `--allow-default-override px2.max_step_deg` を追加 | → 同ドキュメント 修正⑤ |
