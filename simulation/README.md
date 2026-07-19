# simulation/ — Pattern-B MuJoCo Simulation (CI integration)

このディレクトリは `px-mujoco-main` リポジトリの資産を移植したものです。
Pattern-B の制御ロジック（PD制御・状態遷移）を実機を使わずに検証するための
MuJoCoシミュレーションを、`sim-hil.yaml` CIワークフローから呼び出せる形に
配置しています。

## 元リポジトリからの変更点

`scripts/v3/run_level3_tracking_tests.py` と `scripts/v4/run_level4_fsm_tests.py`
の `__main__` ブロックに、テスト失敗時の exit code 制御を追加しました。

```python
if __name__ == "__main__":
    import sys

    _results = main()
    _failed = [r for r in _results if not r.passed]
    if _failed:
        print(f"\n{len(_failed)}/{len(_results)} test(s) FAILED -> exit 1", file=sys.stderr)
        sys.exit(1)
    sys.exit(0)
```

元のスクリプトは PASS/FAIL を `print` するのみで、プロセスの終了コードは
常に `0` でした。これでは CI 上でテストが落ちてもジョブが失敗と判定されず、
自動チェックとして機能しないため、この2ファイルのみ修正しています。

`scripts/v3/run_level1_static.py` と `run_level2_sweep.py` は
CIパイプラインには含めていません。これらはtest1〜5（Level3/4の各テスト）の
前提となる「actuator/jointがそもそも物理的に成立するか」を確認するための
スクリプトであり、コミットの度に自動チェックする対象ではないためです。
必要に応じて `simulation/scripts/v3/` 配下から手動で実行してください。

## ローカルでの実行方法

```bash
cd simulation
pip install -r requirements.txt

# CIのゲート対象（CIと同じ判定基準）
python scripts/v3/run_level3_tracking_tests.py
python scripts/v4/run_level4_fsm_tests.py

# 前提確認用（CI対象外、必要に応じて手動実行）
python scripts/v3/run_level1_static.py
python scripts/v3/run_level2_sweep.py
```

## 検証区分・既知の制約について

`reports/01_behavior_source_reference.md` に、実機23挙動のうち
どれをMuJoCoで検証しどれを実機で検証するかの区分（🔵/🟠）がまとめられて
います。`reports/04_future_problem_prediction.md` には、単位不一致・
量子化丸め方向・定常偏差など、実装時に踏んだ／踏みうる落とし穴が
記録されています。シミュレーションの拡張やCI閾値の見直しを行う際は
まずこの2本を参照してください。
