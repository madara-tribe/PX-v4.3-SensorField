# tracking不発原因分析レポート（修正テスト結果反映版）

**ブランチ**: Pattern-B-test2
**作成日**: 2026-06-11

---

## 0. 本レポートの位置づけ

本レポートは PX System (Pattern-B) における「人間がカメラに映ってもサーボが動かず tracking が開始されない」事象（T5）の原因分析と、システム全体で修正すべき項目をまとめたものである。各修正項目には**実機テストの結果**を追記した。

- PD制御の dt 正規化（原因5 / MB修正）は、最新の `axis_pd_controller.hpp` に既に dt 正規化に近い処理が実装済みであったため、**本修正は不要と判明した**（詳細は修正4-5参照）。
- Multi-PIR 構成の検討は本レポート末尾の **付録A** に収録する。

---

## 1. T1〜T5 タイムライン

実機ログ（log.txt, 2026-06-09）の最終セッション付近で観測された事象を時系列で示す。

| 時点 | 事象 | ログ上の対応 |
|---|---|---|
| **T1** | 人間フレームアウト（直前まで S14 DETECT で tracking 正常） | S14 DETECT開始 T+1220.93s、5.92秒間 YOLO検出後 WATCH復帰 |
| **T2** | サーボ停止を確認 | px2: enter WATCH mode (T+1226.86s) / px3: pir_detected_ reset=false（MG fix発火） |
| **T3** | 5秒ほど経過 | T+1231.86s 付近 |
| **T4** | 人間が PIR 検知範囲 + カメラフレーム内に侵入 | ログに PIR detected の記録なし |
| **T5** | tracking 開始されず、Ctrl+Z でシステム停止 | DETECT 遷移ログなし |

### 重要な前提コンテキスト

S14 は WATCH 復帰からわずか **0.45秒後** に PIR 検知が来て DETECT を開始していた。これは PIR が HIGH 保持中のまま短周期で WATCH/DETECT を繰り返していたことを示しており、T2〜T4 での PIR 状態を読み解く鍵となる。

---

## 2. 各原因の否定/ありうる判定

T5（再 wakeup 不発）に対する各原因の関与を判定した。

| 原因 | T5への直接関与 | 判定 | 理由要約 |
|---|---|---|---|
| 1 カメラ5fps→検出失敗 | 補助的 | ありうる | T4でDETECT未到達のため主因ではないが複合的に関与 |
| 2 PIR HIGH保持エッジ消失 | **有力** | **ありうる** | T2〜T4間でPIRがLOW→HIGH遷移しなかった可能性 |
| 3 lost_max_frames小さすぎ | T1原因 | T1確定・T5否定 | T5のPIR不発とは別層の問題 |
| 4 wakeup受信遅延 | なし | 否定できる | PIR自体未検知のため遅延問題に到達せず |
| 5 MB未適用・振子発振 | T1間接 | T5は否定 | DETECTに入っていないため直接無関係 |
| 6 y_center_deg退行バグ | なし | 否定できる | launchパラメータで上書き済み確認 |
| 7 transient_local誤発火 | 起動時リスク | T5は否定 | T2時点のMG fixは正常動作 |
| 8 on_angle 0度スキップ | なし | 否定できる | DETECT未到達のため呼ばれない |

**T5 の最有力原因**: 原因2（PIR が T2〜T3 で LOW に戻り、T4 の再入場で HIGH→HIGH の変化なしと判定されエッジ消失）、または PIR センサー自体の不感帯。

---

## 3. 原因1〜8 総合まとめ

### 原因1: カメラ5fps未達 → YOLO検出失敗
T5への関与は補助的。カメラが要求30fpsに対し実測5fpsで動作しており（ログで毎回確認）、5fpsでは `lost_max_frames_=15` フレームに約3秒で到達する。T1の直接原因のひとつ。T4〜T5ではDETECT未到達のため直接関与なし。

### 原因2: PIR HIGH保持中のエッジ消失（MG fix残存問題）
T5への関与は最有力。SB612BはHIGH保持時間が数秒〜十数秒あり、その間に人が出入りしてもエッジが発生しない。MG fixでWATCH復帰時に `pir_detected_=false` をリセットするが、T2〜T3の間にPIRがLOWに戻り、T4の再入場でHIGH→HIGH（変化なし）になった場合は `on_pir_change` がスキップされ `/pir/state` がpublishされない。ログにT4以降のPIR detectedが記録されていないことから、このパターンが最も疑わしい。

### 原因3: lost_max_frames_=15 小さすぎ → 一時ロストでDETECT終了
T5への関与はT1の原因。5fpsで15フレーム=約3秒。振動中や人が視野端に移動した際に連続15フレーム検出失敗でWATCHに落ちる。T1の直接原因として確定。T5の再wakeup不発とは別層の問題。

### 原因4: wakeup受信遅延 + WATCHポーリング100ms間隔
T5への関与は否定できる。T4〜T5ではPIR自体が反応していないため、wakeup遅延の問題は到達していない。将来PIR問題が解消された際に別セッションで問題になり得る。

### 原因5: MB未適用（dt正規化なし）→ 振子発振
当初はT1の間接原因として、低fps環境でのdt正規化欠如による振子発振を疑っていた。しかし最新の `axis_pd_controller.hpp` には既にdt正規化に近い処理が実装済みであり、当初の分析は古いコードを前提とした誤認であった。実機でdt正規化を追加テストしたところサーボが遅すぎて追従できず、本対策は不要と判明した（修正4-5参照）。なお振子発振は修正4-4で解消されている。

### 原因6: inference_11.h y_center_deg_ デフォルト値の退行（60°）
T5への関与は否定できる。launchパラメータで90°に上書きされるため実行時は正常。ただし以前修正済みの値が60°に退行しており、パラメータ渡し失敗時や直接実行時にpitch軸が30°ずれた状態で起動するリスクがある。コードとして修正必須。

### 原因7: transient_local retained値によるMG fix起動直後誤発火
T5への関与は否定できる（T2のMG fixは正常動作）。`px_wakeup_sub_` 接続時にwatch_nodeの起動時publish(false)のretained値を受信し、初期化直後に `pir_detected_.store(false)` が呼ばれる（ログ T+4.74s で確認済み）。Telemetrixのレポートタイミング次第では起動直後の初回PIR検知を消失させるリスクがある。

### 原因8: on_angle() 0度条件によるサーボコマンド無音ドロップ
T5への関与は否定できる（DETECT未到達のため）。DETECTモード中にPD計算結果が0.0fになった場合に `servo_write` がスキップされ、ACKは常に返るためpx2側は異常を検知できない。

---

## 4. システム上修正すべき項目（コード修正）

T5 の直接解決とは別に、システムの堅牢性のために修正すべきコード上の項目を示す。優先度順に原因2・6・7・8を扱う。原因5（MB）は当初検討したが不要と判明したため修正4-5で経緯のみ記載する。各修正には実機テストの結果を併記する。

---

### 修正4-1: 原因2 — PIR HIGH保持中のエッジ消失

**なぜ推奨か**: T5 の最有力原因。MG fix だけでは PIR の HIGH 保持状態をリカバリできず、WATCH 復帰後に人が再入場してもエッジが消失して wakeup が飛ばないケースが残る。WATCH 復帰時に PIR reporting を再トリガーすることで、現在 HIGH の場合に直後の DIGITAL_REPORT を受信し直し、エッジ消失を解消する。

**対象ファイル**: `px3_servo_node.h` / `px3_servo_node.cpp`

#### (a) `TelemetrixSerial` に再トリガー用メソッドを追加

**px3_servo_node.h**（`set_pir_pin` 宣言の直後、~71行付近）

```cpp
// 変更前
void set_pir_pin(uint8_t pin, PirCallback cb);

void shutdown();
```

```cpp
// 変更後
void set_pir_pin(uint8_t pin, PirCallback cb);
// PIR reporting を再トリガーする（WATCH復帰時のHIGH保持状態リカバリ用）
void retrigger_pir_reporting(const uint8_t cmd[5]);

void shutdown();
```

**px3_servo_node.cpp**（`set_pir_pin()` 実装の直後、~90行付近）

```cpp
// 変更後（新規追加）
void TelemetrixSerial::retrigger_pir_reporting(const uint8_t cmd[5]) {
  std::lock_guard<std::mutex> lk(write_mtx_);
  ::write(fd_, cmd, 5);
}
```

#### (b) `on_watch_resumed()` で再トリガーを呼ぶ（原因7の init_ok_ ガードも兼用）

**px3_servo_node.cpp**（~278行付近）

```cpp
// 変更前
void Px3ServoNode::on_watch_resumed(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!msg->data) {
    pir_detected_.store(false);
    RCLCPP_INFO(get_logger(), "px3: WATCH resumed → pir_detected_ reset to false");
  }
}
```

```cpp
// 変更後
void Px3ServoNode::on_watch_resumed(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!msg->data && init_ok_) {  // init_ok_ チェックは原因7対応も兼ねる
    pir_detected_.store(false);
    // PIR reporting を再トリガー: SB612Bが現在HIGHなら直後にDIGITAL_REPORTが届く
    // これによりHIGH保持中の再入場でエッジが消失する問題を解消する
    if (board_) {
      uint8_t cmd[5] = {4, CMD_SET_PIN_MODE,
                        static_cast<uint8_t>(PIR_PIN),
                        PIN_MODE_INPUT, REPORTING_ENABLED};
      board_->retrigger_pir_reporting(cmd);
    }
    RCLCPP_INFO(get_logger(), "px3: WATCH resumed → pir_detected_ reset + PIR re-triggered");
  }
}
```

**テスト結果**: px system の通常動作に悪影響は見られなかった。PIR HIGH 保持という特殊条件でのみ効く修正のため通常動作で目立った変化は出ないが、実害がないことが確認できたため修正を維持する。

---

### 修正4-2: 原因6 — y_center_deg_ デフォルト値の退行（60° → 90°）

**なぜ推奨か**: 以前 90° に修正済みの値が 60° に退行している。launch パラメータで上書きされるため通常実行では隠蔽されるが、パラメータ渡しが失敗した場合や直接実行した場合に pitch 軸が 30° ずれた状態で PD コントローラーが初期化され、誤動作する。

**対象ファイル**: `inference_11.h`（97行目）

```cpp
// 変更前 (97行目)
double y_center_deg_ = 60.0;
```

```cpp
// 変更後 (97行目)
double y_center_deg_ = 90.0;
```

**テスト結果**: 明確な変化は観測されなかった。これは想定通りである。`y_center_deg_` は launch パラメータで 90° に上書きされるため、通常実行では退行値（60°）が使われず実害が表面化しない。本修正はパラメータ渡し失敗時・直接実行時の予防であり、実害がないことが確認できたため修正を維持する。

---

### 修正4-3: 原因7 — transient_local retained値によるMG fix起動直後誤発火

**なぜ推奨か**: 起動時に `px_wakeup_sub_` が接続した瞬間、watch_node の起動時 publish(false) の retained 値を受信し、初期化完了前に `pir_detected_.store(false)` が呼ばれる。起動直後に PIR が HIGH 保持中だった場合、このリセット後に read_loop が HIGH REPORT を再送しないと初回 PIR 検知が消失するリスクがある。`init_ok_` フラグで初期化完了前のリセットを抑制する。

**対象ファイル**: `px3_servo_node.h` / `px3_servo_node.cpp`

#### (a) `init_ok_` メンバ変数を追加

**px3_servo_node.h**（`pir_detected_` の直前、~131行付近）

```cpp
// 変更前
  // PIR ステート（デバウンス用）
  std::atomic<bool> pir_detected_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px_wakeup_sub_;
```

```cpp
// 変更後
  bool init_ok_{false};  // 初期化完了フラグ（起動直後の誤リセット抑制用）
  // PIR ステート（デバウンス用）
  std::atomic<bool> pir_detected_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px_wakeup_sub_;
```

#### (b) 初期化完了時に `init_ok_` をセット

**px3_servo_node.cpp**（コンストラクタ内 `init_ok = true;` の直後、~242行付近）

```cpp
// 変更前
    init_ok = true;
    RCLCPP_INFO(get_logger(), "px3: serial OK (servo + PIR)");
```

```cpp
// 変更後
    init_ok = true;
    init_ok_ = true;  // メンバフラグもセット（on_watch_resumedのガード用）
    RCLCPP_INFO(get_logger(), "px3: serial OK (servo + PIR)");
```

> 注: `on_watch_resumed()` 側の `init_ok_` ガードは修正4-1(b)に含まれる。

**テスト結果**: px system の通常動作に悪影響は見られなかった。起動直後の transient_local 誤発火という特殊条件でのみ効く修正のため通常動作で目立った変化は出ないが、実害がないことが確認できたため修正を維持する。

---

### 修正4-4: 原因8 — on_angle() の0度条件によるサーボコマンドスキップ

**なぜ推奨か**: DETECT モード中、PD 計算結果が 0.0f になった場合に `servo_write` がスキップされる。ACK は常に返るため px2 側はサーボが動いたか区別できず、制御ループだけが回り続ける。0° はサーボ可動範囲の端だが、0=未設定という暗黙の意図が不明確で、無音ドロップは制御の信頼性を損なう。

**対象ファイル**: `px3_servo_node.cpp`（~251, 254行）

```cpp
// 変更前
void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
  if (board_) {
    if (msg->x_angle != 0.0f) {
      board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), static_cast<int>(msg->x_angle));
    }
    if (msg->y_angle != 0.0f) {
      board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), static_cast<int>(msg->y_angle));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(SERVO_ARRIVAL_WAIT_MS));
  }
  std_msgs::msg::Bool ack;
  ack.data = true;
  ack_pub_->publish(ack);
}
```

```cpp
// 変更後
void Px3ServoNode::on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg) {
  if (board_) {
    board_->servo_write(static_cast<uint8_t>(SERVO_X_PIN), static_cast<int>(msg->x_angle));
    board_->servo_write(static_cast<uint8_t>(SERVO_Y_PIN), static_cast<int>(msg->y_angle));
    std::this_thread::sleep_for(std::chrono::milliseconds(SERVO_ARRIVAL_WAIT_MS));
  }
  std_msgs::msg::Bool ack;
  ack.data = true;
  ack_pub_->publish(ack);
}
```

> より厳密には `AbsResult` に `valid` フラグを追加し「0=未設定」を明示する設計が望ましいが、本修正では最小変更として0度条件の削除に留める。

**テスト結果**: 明確な改善が確認された。修正前は「ターゲットが静止していてもサーボが止まらず揺れ続ける（過去の pendulum 現象）」が発生していたが、本修正によりこの現象が解消した。サーボがターゲット静止時に正しく停止するようになった。

---

### 修正4-5: 原因5 — MB（dt正規化）【本修正は不要と判明】

**当初の想定**: T1（人間フレームアウト）の間接原因として、低 fps 環境で dt 正規化がないことによる振子発振を疑い、`axis_pd_controller.hpp` の微分項に `dt_nominal` を掛ける修正を検討していた。

**テスト結果 → 修正不要**: 最新の `axis_pd_controller.hpp` には**既に dt 正規化に近い処理が実装済み**であった（当初の分析は古いコードを前提とした誤認であった）。実際に dt 正規化を追加してテストしたところ、**サーボの動きが遅すぎてターゲットに追従できず、実用にならなかった**。したがって本修正（修正4-5）は今回**適用しない**。

**修正コードは記載しない（適用不要のため）。**

> 補足: 振子発振そのものは修正4-4（on_angle 0度条件削除）によって解消されており、dt 正規化による追加対策は不要であった。

---

## 5. その他の推奨対応（優先度: 低 / launchパラメータ調整）

以下はコード修正ではなく launch 引数・HW 設定の調整で対応できる項目。優先度は 4 章のコード修正より下がるが、根本問題の緩和に有効。

### 推奨5-1: 原因1 — カメラ解像度を1280×720に変更

カメラが要求30fpsに対し実測5fpsで動作している。解像度を720pに下げることで30fps確保を狙う。キャリブレーションファイルが1280×720ベースのためスケール変換も不要になる。

```
ros2 launch ... active_width:=1280 active_height:=720
```

### 推奨5-2: 原因3 — lost_max_frames_ を30〜45に増加

5fps環境では `lost_max_frames_=15` が約3秒で到達してしまう。fps問題が解消するまでの暫定措置として増加させ、一時的な検出ロストでDETECTが終了しないようにする。

```
ros2 launch ... lost_max_frames:=30
```

### 推奨5-3: PIRセンサーの保持時間調整（HW）

SB612Bの保持時間ポテンショメータを最小（数秒）に設定することで、原因2のHIGH保持問題を物理的に軽減できる。コスト0、ドライバーのみで対応可能。

---

## 6. 修正サマリー表

| 区分 | 対象 | ファイル | 行（概算） | 変更種別 | テスト結果 |
|---|---|---|---|---|---|
| コード修正 | 原因2 | px3_servo_node.h | ~71 | 追加（retrigger宣言） | 通常動作に悪影響なし・維持 |
| コード修正 | 原因2 | px3_servo_node.cpp | ~90 | 追加（retrigger実装） | 通常動作に悪影響なし・維持 |
| コード修正 | 原因2 | px3_servo_node.cpp | ~278 | 変更（on_watch_resumed） | 通常動作に悪影響なし・維持 |
| コード修正 | 原因6 | inference_11.h | 97 | 変更（60→90） | 明確な変化なし（想定通り）・維持 |
| コード修正 | 原因7 | px3_servo_node.h | ~131 | 追加（init_ok_） | 通常動作に悪影響なし・維持 |
| コード修正 | 原因7 | px3_servo_node.cpp | ~242 | 追加（init_ok_=true） | 通常動作に悪影響なし・維持 |
| コード修正 | 原因8 | px3_servo_node.cpp | ~251,254 | 削除（0.0f条件） | **pendulum現象が解消・改善** |
| 適用なし | 原因5 | axis_pd_controller.hpp | — | **不要と判明（適用せず）** | サーボ遅すぎて追従不可・不採用 |
| パラメータ | 原因1 | launch引数 | — | active 1280×720 | — |
| パラメータ | 原因3 | launch引数 | — | lost_max_frames=30 | — |
| HW | PIR保持時間 | — | — | ポテンショ調整 | — |

---

# 付録A: Multi-PIR構成レビュー

> 本付録は修正仕様ではなく、将来構成の検討資料である。

**案**: PIRを複数台設置し、反応した方向にカメラを向けてtrackingを開始する。

### 実装コスト・修正コスト

コード変更規模は中〜大。現在のシステムはPIR 1台の `pir_detected_` をシングルアトミック変数で管理しているため、複数化には以下が必要。

| 変更箇所 | 内容 | 規模 |
|---|---|---|
| TelemetrixSerial | 複数ピン管理・複数コールバック対応 | 中 |
| Px3ServoNode | PIRごとのピン→角度マッピングテーブル追加 | 中 |
| /pir/state トピック設計 | Bool から {pin_id, angle_hint} カスタムメッセージに変更 | 中 |
| WatchNode | 角度ヒント付きwakeup publish対応 | 小 |
| OnnxInferenceNode | DETECT開始時にヒント角度へサーボを移動するロジック追加 | 小 |
| custom_msgs | 新メッセージ型定義 | 小 |
| Arduinoピン | 複数デジタル入力ピン設定 | 小 |

開発期間見積もり: 1〜2週間（設計・実装・テスト込み）。

### Performance評価

| 指標 | 現状（PIR 1台） | Multi-PIR | 評価 |
|---|---|---|---|
| wakeup検知率 | PIR検知エリア外は0% | カバーエリア広大 | 大幅改善 |
| tracking開始速度 | 約150-400ms | 同等（+50ms程度） | 同等以上 |
| 初期フレーム検出率 | DETECT開始時に人がフレーム外の場合あり | ヒント角度でサーボを向けるため向上 | 改善 |
| 原因2への耐性 | PIR保持状態に依存 | 複数PIRのORで補完 | 改善 |
| 誤検知リスク | 1台分 | 複数台分（個別管理で許容） | 若干増加 |
| システム複雑度 | 低 | 中 | 増加 |

最大の効果: 「DETECT→WATCH→即再入場でservo不動」問題は、複数PIRのうちどれかが変化（HIGH→LOW→HIGH）すれば検知されるため、原因2の根本的回避策になる。

### HW追加購入・費用

> SB612Bは秋月電子で現在「入荷未定」。代替品としてSB412A（販売コード109002, 約500円）が使用可能。

| アイテム | 型番 | 価格 | URL |
|---|---|---|---|
| PIRセンサー（SB612B代替） | SB412A | 約500円/個 | https://akizukidenshi.com/catalog/g/g109002/ |
| PIRセンサー（高感度12m） | EKMC1603111 | 約520〜630円/個 | https://akizukidenshi.com/catalog/g/g109751/ |
| ジャンパーワイヤ オス-オス | — | 約200〜350円 | https://akizukidenshi.com/catalog/g/g105159/ |
| ジャンパーワイヤ オス-メス | — | 約150円 | https://akizukidenshi.com/catalog/g/g108932/ |
| フレネルレンズ（オプション） | S9001 | 40円/個 | https://akizukidenshi.com/catalog/g/g109003/ |

ArduinoデジタルピンはD2使用中、D3〜D12を追加使用可能（追加費用なし）。slip ring（6ch Φ22mm）は選定済みで配線余裕あり。総追加費用見積もり: 1,000〜3,000円。

### 総合評価

| 観点 | 評価 | コメント |
|---|---|---|
| 実装コスト | 中（1〜2週間） | カスタムメッセージ追加が必要だが変更範囲は限定的 |
| 修正コスト | 中 | PIRシングル前提の設計を複数化するリファクタリングが必要 |
| Performance | 大幅改善 | 原因2の根本回避・初回検出率向上・カバーエリア拡大 |
| HW費用 | 低コスト | 1,000〜3,000円、Arduinoピン・slip ring容量内 |
| 推奨度 | ★★★★ | 費用対効果が高い。カメラfps・MB修正を先行してから移行を推奨 |

**推奨実装順序**: ①カメラ解像度1280×720化（即日）→ ②原因6・8修正（即日）→ ③原因2・7修正（1〜2日）→ ④Multi-PIR構成（安定後1〜2週間）。（原因5のMB dt正規化は不要と判明したため順序から除外）
