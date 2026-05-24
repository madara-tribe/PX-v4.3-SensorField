# PX Code Quality CI 導入ファイル

## 1. 今回の導入範囲

現在の repository 構造に合わせ、初回導入では以下を blocking check とします。

| Workflow | Blocking check | 対象 |
|---|---|---|
| `cpp-ci.yaml` | `clang-format --dry-run --Werror` | `SeamlessTrack/src` 配下の `.cpp`, `.h`, `.hpp` 等 |
| `python-lint.yaml` | `ruff format --check`, `ruff check`, checker unit test | `calibration`, `ci_checks`, `SeamlessTrack/src/px3_launch` |

ROS2 の `colcon build/test` は、ONNX Runtime・OpenCV・serial 関連依存関係の CI 環境を確認した後に追加する Phase 2 としています。`optional/cpp-ros2-build-test.yaml.template` をその雛形として含めています。

## 2. 配置するファイル

| 配置先 | 操作 |
|---|---|
| `.github/workflows/cpp-ci.yaml` | 既存 file を置換 |
| `.github/workflows/python-lint.yaml` | 既存 file を置換 |
| `.clang-format` | repository root に新規追加 |
| `pyproject_ruff_merge_snippet.toml` | 参照用。内容を既存 `pyproject.toml` にマージ |

`pyproject.toml` の現在内容はこの生成時点で未提示のため、上書き用の完成 file ではなくマージ用 snippet を作成しています。

## 3. Workflow が担当する File

### C++ format check

- `SeamlessTrack/src/px2/src/*.cpp`
- `SeamlessTrack/src/px2/include/**/*.h`
- `SeamlessTrack/src/px2/include/**/*.hpp`
- `SeamlessTrack/src/px3/src/*.cpp`
- `SeamlessTrack/src/px3/include/**/*.h`

### Python quality check

- `calibration/**/*.py`
- `ci_checks/**/*.py`
- `SeamlessTrack/src/px3_launch/**/*.py`

## 4. 適用 command

Repository root で実行してください。

```bash
cp .github/workflows/cpp-ci.yaml <repository>/.github/workflows/cpp-ci.yaml
cp .github/workflows/python-lint.yaml <repository>/.github/workflows/python-lint.yaml
cp .clang-format <repository>/.clang-format
```

その後、`pyproject_ruff_merge_snippet.toml` の設定を既存 `pyproject.toml` の既存 table と重複しないようにマージします。

## 5. Local check command

```bash
# C++ format: 差分を確認
clang-format --dry-run --Werror $(git ls-files SeamlessTrack/src | grep -E '\.(c|cc|cpp|cxx|h|hh|hpp|hxx)$')

# C++ format: 自動修正する場合
clang-format -i $(git ls-files SeamlessTrack/src | grep -E '\.(c|cc|cpp|cxx|h|hh|hpp|hxx)$')

# Python format 自動修正
uv run ruff format calibration ci_checks SeamlessTrack/src/px3_launch

# Python lint 自動修正可能分
uv run ruff check --fix calibration ci_checks SeamlessTrack/src/px3_launch

# Checker unit test
uv run python -m unittest discover -s ci_checks/tests -p "test_*.py" -v
```

## 6. Branch 条件

作成した workflow は、現在使用している `day/pattern-A` を merge 先とする PR でも起動するように設定しています。

- `main`
- `stable`
- `eval/stable`
- `day/pattern-A`

## 7. 既存 Parameter Contract Workflow

`px-parameter-contract.yml` は別目的の semantic check であり、本ファイル群では置換しません。そのまま維持してください。
