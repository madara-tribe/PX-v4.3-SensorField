# PX System — Pattern-B レポート統合 README

**統合実施日**: 2026-06-26

---

## フォルダ構成

```
pattern_b_consolidated/
├── test1/   Pattern-B-test1（2026-05-26 〜 2026-06-09）
│   ├── 01_pendulum_fix_report.md
│   ├── 02_dualservo_calibration_changes.md
│   ├── 03_modifications_summary_merged.md
│   └── 04_pir_reset_fix_report.md
└── test2/   Pattern-B-test2（2026-06-11 〜 2026-06-26）
    ├── 01_docA_tracking_failure_analysis.md
    ├── 02_cleanup_report_lowrisk.md
    ├── 03_refactor_report_high_risk.md
    ├── 04_conf_threshold_report.md
    └── 05_PIRtracking_issue_report.md
```

---

## 統合内容サマリー

### Pattern-B-test1

| ファイル | 元ファイル | 処理内容 |
|---|---|---|
| `01_pendulum_fix_report.md` | `px_pendulum_fix_report_ja.md` | ヘッダー形式統一のみ。内容は変更なし |
| `02_dualservo_calibration_changes.md` | `dualservo_calibration_changes.docx` | docx→md化。日付未記載のため「2026-06-05〜06-09（推定）」とユーザー確認のうえ記載 |
| `03_modifications_summary_merged.md` | `px_modifications_report_pattern_b.md`（正本）+ `pattern_b_modifications.md`（重複のため吸収）+ `thirds_target_removal_report_v2.docx`（全文統合） | 3点を1ファイルに統合。thirds_target削除の詳細をセクション3として全文挿入 |
| `04_pir_reset_fix_report.md` | `test2-fix_pir_reset_report.md` | ファイル名の"test2"表記を解消（本文ヘッダー記載通りtest1として整理）。注記を追加 |

### Pattern-B-test2

5ファイルとも内容に重複がなく、各々が独立した作業ステージの記録（段階的レビュープロセスの一部）であるため、**統合せずファイル名の連番のみ整理**。内容・ヘッダーは元のまま。

---

## 対象外（本統合に含めなかったもの）

| ファイル | 理由 |
|---|---|
| `px_modifications_report.md` | ヘッダーに明記の通り **Pattern-A** のレポート（2026-05-26）。Pattern-Bのブランチが存在する前の記録であり、本統合の対象外として現状のまま保管 |
| `colcon_build_ci_report.md` | ユーザー指示により本統合の対象外 |

---

## 統合過程で判明した経緯（参考）

- `02_dualservo_calibration_changes.md`（test1, Change 2）で修正した `y_center_deg_` のデフォルト値（60°→90°）が、`test2/01_docA_tracking_failure_analysis.md`（修正4-2）で**再び60°に退行**していたことが確認されている。test1→test2間のリファクタリング過程で値が再度ずれたものであり、矛盾ではなく移行記録として両方を保持する。
- `04_pir_reset_fix_report.md`（test1, MG fix）で追加した `on_watch_resumed()` によるリセット処理は、`test2/01_docA_tracking_failure_analysis.md`（修正4-1）で**`retrigger_pir_reporting()` による能動的な再トリガー機能**へと拡張されている。
