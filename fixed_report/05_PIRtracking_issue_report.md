# Pattern-B: PIR再tracking問題 調査レポート

- **ブランチ**: Pattern-B-test2
- **日付**: 2026-06-26
- **対象**: PIRセンサーによるWATCH→DETECT_TRACK再遷移の失敗事象
- **結論**: ハードウェア（PIRモジュール）特性に起因する既知の制約として受容し、Pattern-Bの調査はここで終了。Night/Pattern-Cへ移行する。

---

## 1. 今回発生したIssue

DETECT_TRACKモード中にtargetがカメラのフレームから一度退出し、**短時間（観測上おおよそ2〜7秒程度）で再侵入した場合に、trackingが再開されない**現象が発生した。

### 再現パターン（15回試行による検証結果）

| 条件 | 結果 |
|---|---|
| target退出 → **短時間**（〜数秒）で再侵入 | **trackingが再開されない** |
| target退出 → **10〜20秒程度**経過後に再侵入 | trackingが正常に再開される |

ROSログ上では、`enter WATCH mode` → `SET_PIN_MODE sent for pin=2` → `WATCH resumed → pir_detected_ reset + PIR re-triggered` までは正常に実行されるが、その後の短時間再侵入時には px3側の `on_pir_change` が発火せず、`/px_wakeup=true` がpx2に送られないため、px2はWATCHモードに留まり続け、YOLO推論（DETECT_TRACK処理）が一切実行されない状態が継続する。

---

## 2. 判明した原因

### 2.1 切り分けの経緯

複数の仮説を順に切り分けた。

| 候補 | 検証方法 | 結果 |
|---|---|---|
| ① PIR出力がHIGHのまま固着している（センサー異常） | Telemetrixを介さず、Arduino単体でdigitalRead(D2)を100ms間隔でポーリングし生値をログ化 | **否定**。複数回、明確なFALL（HIGH→LOW）遷移を確認。HIGH保持時間は概ね3.8〜4.7秒で安定 |
| ② Telemetrixのシリアル転送不具合（SET_PIN_MODE再送が機能していない） | システムログ上で `SET_PIN_MODE` 再送直後の `report_type=2` 受信タイミングを確認 | **否定**。再送に対し正常にレポートが返ってきており、シリアル通信路自体は機能している |
| ③ **PIRモジュールのブロックタイム（再トリガー禁止期間）** | 生値ログでのFALL→RISE間隔を計測 | **最有力かつ確定**。FALL→RISEの間隔が **5.0秒 / 12.4秒 / 13.2秒** と大きくばらつき、いずれも「短時間再侵入が失敗し、10〜20秒空けると成功する」という15回試行の観測結果と整合した |

### 2.2 結論

現在使用しているPIRモジュール（test用のlow-endモデル）は、一度動体を検知してHIGH→LOWへ出力が落ちた後も、**内部回路上のロックアウト期間（再アーム待機時間）により、すぐには次の動体を検知できない**という特性を持つ。このロックアウト期間は数秒〜十数秒の範囲でばらつき、コード（px2 / px3 / watch_node）側のロジックには不具合がない。

すなわち、これはソフトウェアの実装上の欠陥ではなく、**使用しているPIRハードウェアの物理的な検知特性に起因する制約**である。

---

## 3. 今後のApproach

### 3.1 今回の対応方針

Pattern-Bにおいては、以下の理由からこの制約を**既知の許容事項として受容**し、追加の修正は行わずに調査を終了する。

- 現在のPIRはtest用のlow-endモデルであり、多少の検知性能の低下は許容範囲とする
- Night検知（Pattern-C）への移行が優先度の高い目標であり、Pattern-Bの完成度をこれ以上引き上げることよりも、Pattern-C起動テストへリソースを割く方が合理的
- 運用上は「target退出後、短いinterval（数秒程度）で再侵入するケースではtrackingが再開されないことがある」という制約を認識した上で使用する

### 3.2 将来的に再検討する場合の選択肢（参考・未実施）

Pattern-B、あるいは将来のPattern-D等でこの制約の改善が必要になった場合に検討しうる選択肢を記録として残す。

1. **PIRモジュール側のハードウェア調整**
   Delay Timeトリマーを最短に設定する、またはL/Hジャンパを repeatable trigger（H）モードに変更することで、退出直後の再検知性能を改善できる可能性がある。

2. **PIRモジュールの上位グレードへの変更**
   ブロックタイムが短い、または調整可能な範囲が広いPIRモジュールへの置き換え。

3. **システム設計側での緩和（grace period方式）**
   DETECT_TRACKからWATCHへ遷移した直後の一定時間（例: 10秒程度）は、PIRに依存せずYOLO推論を継続するgrace periodを設け、短時間の再侵入をカメラ側で直接拾う設計に変更する。この場合、`inference.cpp`の状態遷移にWATCHとDETECT_TRACKの中間状態を追加する実装が必要になる。

これらはいずれも本レポート作成時点では未実施であり、Pattern-Cの進捗状況や運用上の必要性に応じて、別途検討課題として扱う。

---

## 4. 付録：関連ログ抜粋

### 失敗時（短時間再侵入）
```
[px2-1] px2: enter WATCH mode
[px2-1] [px3/serial] SET_PIN_MODE sent for pin=2
[px2-1] px3: WATCH resumed → pir_detected_ reset + PIR re-triggered
[watch_node-2] watch_node: /px_wakeup=false received from px2 → state reset, PIR monitoring resumed
[px2-1] [px3/serial] report_type=2 len=3
[px2-1] px3: on_pir_change value=1 (old=0 new=1, edge=YES)   ← 約15.3秒後に発火
[watch_node-2] watch_node: PIR detected → /px_wakeup = true
```

### PIR生値診断ログ（抜粋・FALL→RISE間隔）
```
81100,0,FALL,0
86100,1,RISE,0     -> LOW継続 約5.0秒
90700,0,FALL,0
103100,1,RISE,0    -> LOW継続 約12.4秒
106900,0,FALL,0
120100,1,RISE,0    -> LOW継続 約13.2秒
```
