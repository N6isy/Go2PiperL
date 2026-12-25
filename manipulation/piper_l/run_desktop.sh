#!/usr/bin/env bash
set -euo pipefail
# ---- 本机已有环境；需要换电脑时集中修改这里，不要重复安装 ----
SYSTEM_PYTHON="/usr/bin/python3"
SDK_PYTHON="/home/liuzeqi/.venvs/piper-l-readonly/bin/python"
SDK_SITE="/home/liuzeqi/.venvs/piper-l-readonly/lib/python3.10/site-packages"
VISION_PYTHON="/home/liuzeqi/miniconda3/envs/isaaclab/bin/python"
# ---- 内部路径 ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
exec "$SYSTEM_PYTHON" tools/run_desktop_task.py \
  --sdk-python "$SDK_PYTHON" --sdk-site "$SDK_SITE" \
  --vision-python "$VISION_PYTHON" "$@"
