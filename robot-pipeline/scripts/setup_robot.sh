#!/bin/bash
# 机器档案一键生成 / 更新：逐个插设备并把稳定标识写入机器差异档案。
#
# 用法:
#   bash scripts/setup_robot.sh
#   bash scripts/setup_robot.sh --list
#   bash scripts/setup_robot.sh --machine pc16 --dry-run
#
# 只写 <根>/config/robot/<machine>.yml；不会复制或覆盖整份机型配置。

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

PYTHON_CMD=()
for candidate in "$ROOT_DIR/.venv/bin/python" python3; do
    if command -v "$candidate" >/dev/null && "$candidate" -c "import yaml" 2>/dev/null; then
        PYTHON_CMD=("$candidate")
        break
    fi
done
if [ ${#PYTHON_CMD[@]} -eq 0 ] && command -v uv >/dev/null && uv run python -c "import yaml" 2>/dev/null; then
    PYTHON_CMD=(uv run python)
fi
if [ ${#PYTHON_CMD[@]} -eq 0 ]; then
    echo "ERROR: 找不到带 PyYAML 的 Python；请先在 robot-pipeline 下执行 uv sync" >&2
    exit 2
fi

echo "==> 根目录：${MOTRIX_ROBOT_PIPELINE_DIR:-$PWD/motrix-robot-pipeline}（只更新 config/robot/）"
PYTHONPATH="$ROOT_DIR/src" "${PYTHON_CMD[@]}" -m config.setup "$@"
