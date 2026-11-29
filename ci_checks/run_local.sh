#!/bin/bash
# Local CI checks. Run from anywhere: ./ci_checks/run_local.sh
# Note: the "auto-correct" step rewrites files with clang-format -i and ruff --fix.
set -e
cd "$(dirname "$0")/.."

## c++ format check
clang-format --dry-run --Werror \
  $(git ls-files SeamlessTrack/src | grep -E '\.(c|cc|cpp|cxx|h|hh|hpp|hxx)$')

## auto-correct c++ format
clang-format -i \
  $(git ls-files SeamlessTrack/src | grep -E '\.(c|cc|cpp|cxx|h|hh|hpp|hxx)$')

## python format /lint/unit test 
uv sync --frozen

uv run ruff format calibration ci_checks SeamlessTrack/src/px3_launch

uv run ruff check --fix calibration ci_checks SeamlessTrack/src/px3_launch

uv run python -m unittest discover \
  -s ci_checks/tests \
  -p "test_*.py" \
  -v


## after modification do CI check by hand
uv run ruff format --check calibration ci_checks SeamlessTrack/src/px3_launch
uv run ruff check calibration ci_checks SeamlessTrack/src/px3_launch
