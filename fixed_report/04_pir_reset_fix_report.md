# PIR リセット修正レポート

**作成日**: 2026-06-09  
**対象ブランチ**: Pattern-B-test1  
**修正ID**: MG（PIR edge detection fix）

> **統合時の注記**: 元ファイル名は `test2-fix_pir_reset_report.md` だったが、本文ヘッダーの記載（Pattern-B-test1）が正しいブランチであることをユーザーに確認済み。ファイル名の"test2"はリネーム時の誤表記であり、本ファイルは test1 期の成果物として整理する。

---

## 1. 概要

### 問題

DETECT モードが `lost_max_frames_` によって強制終了し WATCH モードへ復帰した直後に、人間が再度カメラ範囲に入っても **サーボが反応しない** 現象が発生した。

### 根本原因

`Px3ServoNode::on_pir_change()` は PIR の **状態変化（エッジ）** のみ `/pir/state` を publish する設計になっている。

```cpp
// px3_servo_node.cpp
void Px3ServoNode::on_pir_change(uint8_t /*pin*/, uint8_t value) {
  const bool new_state = (value != 0);
  const bool old_state = pir_detected_.exchange(new_state);
  if (new_state == old_state)
    return; // 変化なし → 無視
  ...
}
```

DETECT 継続中に人間がカメラ視野外に出た場合でも、PIR センサー（SB612B）の保持時間特性により **PIR 出力が HIGH のまま維持される** ことがある。この状態で `lost_max_frames_` に達して WATCH 復帰すると、`pir_detected_` は `true` のまま残存する。その後、人間が再入場しても PIR は HIGH→HIGH（変化なし）となり `on_pir_change` がスキップされ、`/pir/state` が publish されない。結果として `watch_node` が wakeup を発火できず、サーボが動かない。

### 発生シーケンス（問題あり）

```
DETECT モード中（PIR = HIGH, pir_detected_ = true）
      │
      │ lost_max_frames_ 到達（人がフレームアウト）
      ▼
WATCH 復帰
  px2: /px_wakeup = false publish
  pir_detected_ = true のまま ← リセットされない
      │
      │ 人間が再入場
      ▼
PIR = HIGH → HIGH（変化なし）
  on_pir_change: new_state == old_state → スキップ
  /pir/state publish されない
  watch_node: wakeup 発火せず
  サーボ不動 ← 問題
```

### 修正後のシーケンス

```
DETECT モード中（PIR = HIGH, pir_detected_ = true）
      │
      │ lost_max_frames_ 到達
      ▼
WATCH 復帰
  px2: /px_wakeup = false publish
      │
      ▼ px3 が /px_wakeup=false を受信
  on_watch_resumed(): pir_detected_.store(false) ← リセット
      │
      │ 人間が再入場
      ▼
PIR = HIGH（false → true のエッジ）
  on_pir_change: 変化あり → /pir/state=true publish
  watch_node: wakeup 発火
  サーボ追従 ← 正常
```

---

## 2. 変更ファイル一覧

| ファイル | 変更種別 | 変更数 |
|---|---|---|
| `px3_servo_node.h` | 追加 ×2 | 2行 |
| `px3_servo_node.cpp` | 追加 ×2ブロック | 計10行 |
| `inference.cpp` | **変更なし** | — |
| `inference.h` | **変更なし** | — |
| `watch_node.cpp` | **変更なし** | — |
| `watch_node.h` | **変更なし** | — |
| `px3_system_launch.py` | **変更なし** | — |

---

## 3. 変更詳細

### 3.1 `px3_servo_node.h`

#### 変更箇所 1 — `on_watch_resumed()` メソッド宣言を追加

**位置**: `private` メソッド宣言ブロック、`on_pir_change` の直後（118行目に追加）

```cpp
// 変更前
private:
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg);
  void on_pir_change(uint8_t pin, uint8_t value);
```

```cpp
// 変更後
private:
  void on_angle(const custom_msgs::msg::AbsResult::SharedPtr msg);
  void on_pir_change(uint8_t pin, uint8_t value);
  // px2 が WATCH に復帰したとき /px_wakeup=false を受信し pir_detected_ をリセット
  void on_watch_resumed(const std_msgs::msg::Bool::SharedPtr msg);
```

#### 変更箇所 2 — `px_wakeup_sub_` メンバ変数を追加

**位置**: `private` メンバ変数ブロック、`pir_detected_` の直後（133行目に追加）

```cpp
// 変更前
  // PIR ステート（デバウンス用）
  std::atomic<bool> pir_detected_{false};
};
```

```cpp
// 変更後
  // PIR ステート（デバウンス用）
  std::atomic<bool> pir_detected_{false};
  // /px_wakeup=false 受信用 subscriber
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px_wakeup_sub_;
};
```

---

### 3.2 `px3_servo_node.cpp`

#### 変更箇所 3 — コンストラクタ末尾に `/px_wakeup` subscriber 登録を追加

**位置**: `/inference` subscriber 登録の直後、コンストラクタ閉じ括弧の直前（324行目に追加）

```cpp
// 変更前
  // /inference subscriber
  sub_ = create_subscription<custom_msgs::msg::AbsResult>(
      "inference", 10, std::bind(&Px3ServoNode::on_angle, this, std::placeholders::_1));
}
```

```cpp
// 変更後
  // /inference subscriber
  sub_ = create_subscription<custom_msgs::msg::AbsResult>(
      "inference", 10, std::bind(&Px3ServoNode::on_angle, this, std::placeholders::_1));

  // /px_wakeup=false 受信 → pir_detected_ リセット
  // px2 が WATCH 復帰時に false を publish するタイミングで呼ばれる
  // QoS は watch_node / px2 と同一の transient_local を使用
  auto wakeup_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  px_wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px_wakeup", wakeup_qos,
      std::bind(&Px3ServoNode::on_watch_resumed, this, std::placeholders::_1));
}
```

#### 変更箇所 4 — `on_watch_resumed()` メソッド実装を追加

**位置**: `on_pir_change()` の直後、`} // namespace px3_embedded` の直前（368行目に追加）

```cpp
// 変更後
// px2 が WATCH モードに復帰したとき /px_wakeup=false を受信する。
// pir_detected_ を false にリセットして次の PIR エッジ検知を確実に発火させる。
// 【背景】DETECT 中に lost_max_frames_ で強制 WATCH 復帰した場合、
//         PIR が HIGH 保持のまま pir_detected_=true が残存し、
//         次の再入場で HIGH→HIGH（変化なし）となり on_pir_change がスキップされる問題を解消。
void Px3ServoNode::on_watch_resumed(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!msg->data) {
    pir_detected_.store(false);
    RCLCPP_INFO(get_logger(), "px3: WATCH resumed → pir_detected_ reset to false");
  }
}

} // namespace px3_embedded
```

---

## 4. 変更箇所サマリー表

| ファイル | 行（変更後） | 変更種別 | 内容 |
|---|---|---|---|
| `px3_servo_node.h` | 118 | 追加 | `on_watch_resumed()` メソッド宣言 |
| `px3_servo_node.h` | 133 | 追加 | `px_wakeup_sub_` メンバ変数宣言 |
| `px3_servo_node.cpp` | 324–329 | 追加 | `/px_wakeup` subscriber 登録（コンストラクタ末尾） |
| `px3_servo_node.cpp` | 369–378 | 追加 | `on_watch_resumed()` メソッド実装 |

---

## 5. 設計上の注意点

- `/px_wakeup` の QoS は既存の `watch_node` / `px2` と同一の `transient_local / reliable / KeepLast(1)` を使用する。これにより px3 が後から起動した場合でも最新の状態を受信できる。
- `on_watch_resumed()` は ROS executor スレッドから呼ばれる。`pir_detected_` は `std::atomic<bool>` のため排他制御は不要。
- `on_pir_change()` は read_loop スレッドから呼ばれる。`pir_detected_.store(false)` はアトミック操作のためスレッド競合は発生しない。最悪ケースとして `on_watch_resumed` のリセットと `on_pir_change` の書き込みが同時に発生しても、次の PIR エッジで正しく発火するため実害はない。
- `inference.cpp` の `enterWatchMode()` はすでに `publishWakeup(false)` を呼んでいるため、**px2 側への変更は不要**。

---

## 6. 期待される修正後の動作

| シナリオ | 修正前 | 修正後 |
|---|---|---|
| DETECT中に `lost_max_frames_` 到達→WATCH復帰→即再入場 | サーボ不動（PIRエッジなし） | 正常追従（pir_detected_リセット済み） |
| DETECT中に人が完全に立ち去りPIR LOW後→再入場 | 正常（もともとエッジあり） | 変わらず正常 |
| 通常のWATCH待機中→初回入場 | 正常 | 変わらず正常 |

---

## 7. 後続作業への接続（統合時の注記）

本修正（MG fix）で導入した `on_watch_resumed()` は、後続の `docA_tracking_failure_analysis.md`（Pattern-B-test2, 2026-06-11, 修正4-1）にて、**PIR reporting の再トリガー機能（`retrigger_pir_reporting()`）を追加する形で拡張されている**。MG fixは「リセットのみ」、修正4-1は「リセット＋能動的な再トリガー」という関係であり、本修正が土台となっている。
